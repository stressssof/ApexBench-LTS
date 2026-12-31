#include "apexbench/track_io.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <utility>

#include <nlohmann/json.hpp>

#include "apexbench/io.hpp"

namespace apexbench {

    namespace {

        using OrderedJson = nlohmann::ordered_json;

        constexpr double kDegToRad = std::numbers::pi / 180.0;
        constexpr double kRadToDeg = 180.0 / std::numbers::pi;
        constexpr double kZeroRadiusEps = 1e-12;
        constexpr double kClosedEpsM = 1e-4;
        
    }

    std::string segment_type_to_string(SegmentType type) {
        if (type == SegmentType::LeftCorner) {
            return "left_corner";
        }
        if (type == SegmentType::RightCorner) {
            return "right_corner";
        }
        return "straight";
    }

    void validate_track_config(const TrackConfig& track, const std::string& context) {
        if (track.schema_version != "1.0") {
            throw std::runtime_error(context + ": schema_version no soportada: " + track.schema_version);
        }
        if (track.name.empty()) {
            throw std::runtime_error(context + ": name no puede estar vacio");
        }
        if (!std::isfinite(track.air_density_kgpm3) || track.air_density_kgpm3 <= 0.0) {
            throw std::runtime_error(context + ": air_density_kgpm3 debe ser finito y mayor que 0");
        }
        if (track.segments.empty()) {
            throw std::runtime_error(context + ": segments no puede estar vacio");
        }

        for (std::size_t i = 0; i < track.segments.size(); ++i) {
            const TrackSegment& seg = track.segments[i];
            const std::string seg_ctx = context + " [segments[" + std::to_string(i) + "]]";
            if (seg.name.empty()) {
                throw std::runtime_error(seg_ctx + ": name no puede estar vacio");
            }
            if (!std::isfinite(seg.length_m) || seg.length_m <= 0.0) {
                throw std::runtime_error(seg_ctx + ": length_m debe ser finito y mayor que 0");
            }
            if (!std::isfinite(seg.radius_m)) {
                throw std::runtime_error(seg_ctx + ": radius_m debe ser finito");
            }
            if (!std::isfinite(seg.grip_scale) || seg.grip_scale <= 0.0) {
                throw std::runtime_error(seg_ctx + ": grip_scale debe ser finito y mayor que 0");
            }
            if (!std::isfinite(seg.banking_deg) || std::abs(seg.banking_deg) > 45.0) {
                throw std::runtime_error(seg_ctx + ": banking_deg debe ser finito y estar en [-45, 45] grados");
            }
            if (!std::isfinite(seg.grade_deg) || std::abs(seg.grade_deg) > 30.0) {
                throw std::runtime_error(seg_ctx + ": grade_deg debe ser finito y estar en [-30, 30] grados");
            }
            if (seg.type == SegmentType::Straight && std::abs(seg.radius_m) > kZeroRadiusEps) {
                throw std::runtime_error(seg_ctx + ": un segmento straight debe tener radius_m igual a 0");
            }
            if (seg.type != SegmentType::Straight && seg.radius_m <= 0.0) {
                throw std::runtime_error(seg_ctx + ": una curva debe tener radius_m mayor que 0");
            }
        }
    }

    void save_track_json(
        const std::filesystem::path& path,
        const TrackConfig& track
    ) {
        validate_track_config(track, path.string());
        if (!path.parent_path().empty()) {
            std::filesystem::create_directories(path.parent_path());
        }

        OrderedJson segments_json = OrderedJson::array();
        for (const TrackSegment& seg : track.segments) {
            const double radius_out = (seg.type == SegmentType::Straight) ? 0.0 : seg.radius_m;
            OrderedJson seg_obj = {
                {"name", seg.name},
                {"type", segment_type_to_string(seg.type)},
                {"length_m", seg.length_m},
                {"radius_m", radius_out},
                {"grip_scale", seg.grip_scale}
            };
            if (std::abs(seg.banking_deg) > 1e-12) {
                seg_obj["banking_deg"] = seg.banking_deg;
            }
            if (std::abs(seg.grade_deg) > 1e-12) {
                seg_obj["grade_deg"] = seg.grade_deg;
            }
            segments_json.push_back(std::move(seg_obj));
        }

        OrderedJson root = {
            {"schema_version", track.schema_version},
            {"name", track.name},
            {"closed_loop", track.closed_loop},
            {"air_density_kgpm3", track.air_density_kgpm3},
            {"segments", segments_json}
        };

        std::ofstream out(path);
        if (!out.is_open()) {
            throw std::runtime_error("No se pudo guardar el archivo de pista: " + path.string());
        }
        out << root.dump(2) << '\n';
        out.flush();
        if (!out.good()) {
            throw std::runtime_error("Error al escribir el archivo de pista: " + path.string());
        }
    }

    TrackSegment make_arc_segment(
        const std::string& name,
        SegmentType type,
        double radius_m,
        double angle_deg,
        double grip_scale,
        double banking_deg,
        double grade_deg
    ) {
        if (type == SegmentType::Straight) {
            throw std::runtime_error("make_arc_segment solo aplica a left_corner o right_corner");
        }
        if (!std::isfinite(radius_m) || radius_m <= 0.0) {
            throw std::runtime_error("radius_m debe ser finito y mayor que 0");
        }
        if (!std::isfinite(angle_deg) || angle_deg <= 0.0) {
            throw std::runtime_error("angle_deg debe ser finito y mayor que 0");
        }
        if (!std::isfinite(grip_scale) || grip_scale <= 0.0) {
            throw std::runtime_error("grip_scale debe ser finito y mayor que 0");
        }
        if (!std::isfinite(banking_deg) || std::abs(banking_deg) > 45.0) {
            throw std::runtime_error("banking_deg debe ser finito y estar en [-45, 45] grados");
        }

        TrackSegment seg{};
        seg.name = name;
        seg.type = type;
        seg.radius_m = radius_m;
        seg.length_m = radius_m * angle_deg * kDegToRad;
        seg.grip_scale = grip_scale;
        seg.banking_deg = banking_deg;
        seg.grade_deg = grade_deg;
        return seg;
    }

    TrackStats compute_track_stats(const TrackConfig& track, double preview_ds_m) {
        TrackStats st{};
        if (track.segments.empty()) {
            return st;
        }

        double min_r = std::numeric_limits<double>::infinity();
        double min_g = std::numeric_limits<double>::infinity();
        double max_g = 0.0;
        double net_heading_rad = 0.0;

        for (const TrackSegment& seg : track.segments) {
            if (!std::isfinite(seg.length_m) || seg.length_m <= 0.0) {
                continue;
            }
            st.total_length_m += seg.length_m;
            if (std::isfinite(seg.grip_scale) && seg.grip_scale > 0.0) {
                min_g = std::min(min_g, seg.grip_scale);
                max_g = std::max(max_g, seg.grip_scale);
            }

            if (seg.type == SegmentType::Straight) {
                st.straight_length_m += seg.length_m;
            } else if (std::isfinite(seg.radius_m) && seg.radius_m > 0.0) {
                min_r = std::min(min_r, seg.radius_m);
                const double dtheta = seg.length_m / seg.radius_m;
                if (seg.type == SegmentType::LeftCorner) {
                    st.left_corner_length_m += seg.length_m;
                    net_heading_rad += dtheta;
                } else {
                    st.right_corner_length_m += seg.length_m;
                    net_heading_rad -= dtheta;
                }
            }
        }

        st.min_radius_m = std::isfinite(min_r) ? min_r : 0.0;
        st.min_grip_scale = std::isfinite(min_g) ? min_g : 0.0;
        st.max_grip_scale = max_g;
        st.net_heading_deg = net_heading_rad * kRadToDeg;

        try {
            validate_track_config(track, "preview");
            const TrackGeometry geom = discretize_track(track, preview_ds_m);
            st.end_x_m = geom.end_x_m;
            st.end_y_m = geom.end_y_m;
            st.end_heading_deg = geom.end_heading_rad * kRadToDeg;
            st.closure_error_m = geom.closure_error_m;
        } catch (const std::exception&) {

        }
        return st;
    }

    ClosingStraightResult append_closing_straight(
        TrackConfig& track,
        const std::string& name,
        double grip_scale,
        double heading_tol_deg,
        double lateral_tol_m
    ) {
        ClosingStraightResult out{};
        if (track.segments.empty()) {
            out.reason = "Add at least one segment before closing the loop.";
            return out;
        }
        if (!std::isfinite(grip_scale) || grip_scale <= 0.0) {
            out.reason = "grip_scale must be greater than 0.";
            return out;
        }
        if (!std::isfinite(heading_tol_deg) || heading_tol_deg <= 0.0) {
            out.reason = "heading_tol_deg must be greater than 0.";
            return out;
        }
        if (!std::isfinite(lateral_tol_m) || lateral_tol_m < 0.0) {
            out.reason = "lateral_tol_m must be >= 0.";
            return out;
        }

        validate_track_config(track, "close_track");
        const TrackGeometry geom = discretize_track(track, 1.0);
        const double dist = geom.closure_error_m;
        if (dist <= kClosedEpsM) {
            out.reason = "Track loop is already closed.";
            return out;
        }

        const double heading_err_rad = std::remainder(geom.end_heading_rad, 2.0 * std::numbers::pi);
        const double heading_err_deg = heading_err_rad * kRadToDeg;
        if (std::abs(heading_err_deg) > heading_tol_deg) {
            std::ostringstream oss;
            oss << std::fixed << std::setprecision(2)
                << "End heading is " << heading_err_deg
                << " deg off 0 deg; adjust corner angles before closing with a straight.";
            out.reason = oss.str();
            return out;
        }

        const double ux = -geom.end_x_m / dist;
        const double uy = -geom.end_y_m / dist;
        const double hx = std::cos(geom.end_heading_rad);
        const double hy = std::sin(geom.end_heading_rad);
        const double dot = hx * ux + hy * uy;
        const double cross = std::abs(hx * uy - hy * ux) * dist;

        if (dot <= 0.0) {
            std::ostringstream oss;
            oss << std::fixed << std::setprecision(2)
                << "End point (" << geom.end_x_m << ", " << geom.end_y_m
                << ") m overshoots origin along current heading; shorten the previous straight.";
            out.reason = oss.str();
            return out;
        }

        if (cross > lateral_tol_m) {
            std::ostringstream oss;
            oss << std::fixed << std::setprecision(2)
                << "Lateral offset to origin is " << cross
                << " m; adjust vertical segments before closing with a straight.";
            out.reason = oss.str();
            return out;
        }

        const double straight_len = -geom.end_x_m * hx - geom.end_y_m * hy;
        if (straight_len <= kClosedEpsM) {
            out.reason = "Computed closing straight length is effectively zero.";
            return out;
        }

        TrackSegment seg{};
        seg.name = name.empty() ? "Closing Straight" : name;
        seg.type = SegmentType::Straight;
        seg.length_m = straight_len;
        seg.radius_m = 0.0;
        seg.grip_scale = grip_scale;
        track.segments.push_back(std::move(seg));

        out.ok = true;
        out.length_m = straight_len;
        out.reason = "Closing straight appended.";
        return out;
    }
}

