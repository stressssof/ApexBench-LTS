#include "apexbench/sector_analysis.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>

#include "apexbench/track_io.hpp"


namespace apexbench {

    namespace {

        constexpr double kMonotonicEps = 1e-9;
        constexpr double kBoundaryTolM = 1e-3;

        double interpolate_linear(
            std::span<const double> s_m,
            std::span<const double> values,
            double s_query
        ) {
            if (s_query <= s_m.front()) {
                return values.front();
            }
            if (s_query >= s_m.back()) {
                return values.back();
            }
            const auto it = std::lower_bound(s_m.begin(), s_m.end(), s_query);
            const std::size_t hi = static_cast<std::size_t>(it - s_m.begin());
            if (hi == 0) {
                return values.front();
            }
            const std::size_t lo = hi - 1;
            const double ds = s_m[hi] - s_m[lo];
            if (ds <= 1e-12) {
                return values[hi];
            }
            const double t = (s_query - s_m[lo]) / ds;
            return values[lo] + (values[hi] - values[lo]) * t;
        }

        void validate_trace_view(const SectorTraceView& trace) {
            const std::size_t n = trace.s_m.size();
            if (n < 2) {
                throw std::runtime_error("Sector analysis: se requieren al menos 2 muestras de telemetria");
            }
            if (trace.time_s.size() != n || trace.v_kph.size() != n) {
                throw std::runtime_error("Sector analysis: s_m, time_s y v_kph deben tener el mismo tamano");
            }
            const bool has_glong = !trace.g_long.empty();
            const bool has_glat = !trace.g_lat.empty();
            if (has_glong && trace.g_long.size() != n) {
                throw std::runtime_error("Sector analysis: g_long no coincide en tamano con s_m");
            }
            if (has_glat && trace.g_lat.size() != n) {
                throw std::runtime_error("Sector analysis: g_lat no coincide en tamano con s_m");
            }

            for (std::size_t i = 0; i < n; ++i) {
                if (!std::isfinite(trace.s_m[i]) || !std::isfinite(trace.time_s[i]) || !std::isfinite(trace.v_kph[i])) {
                    throw std::runtime_error("Sector analysis: se encontro NaN/Inf en s_m, time_s o v_kph");
                }
                if (has_glong && !std::isfinite(trace.g_long[i])) {
                    throw std::runtime_error("Sector analysis: se encontro NaN/Inf en g_long");
                }
                if (has_glat && !std::isfinite(trace.g_lat[i])) {
                    throw std::runtime_error("Sector analysis: se encontro NaN/Inf en g_lat");
                }
                if (i > 0) {
                    if (trace.s_m[i] < trace.s_m[i - 1] - kMonotonicEps) {
                        throw std::runtime_error("Sector analysis: s_m debe ser monotono no decreciente");
                    }
                    if (trace.time_s[i] < trace.time_s[i - 1] - kMonotonicEps) {
                        throw std::runtime_error("Sector analysis: time_s debe ser monotono no decreciente");
                    }
                }
            }

            if (trace.s_m.back() - trace.s_m.front() <= 1e-6) {
                throw std::runtime_error("Sector analysis: la distancia recorrida debe ser mayor que 0");
            }
        }

        void validate_sector_definitions(const std::vector<SectorDefinition>& sectors) {
            if (sectors.empty()) {
                throw std::runtime_error("Sector analysis: no hay sectores definidos");
            }
            for (std::size_t i = 0; i < sectors.size(); ++i) {
                const SectorDefinition& d = sectors[i];
                if (!std::isfinite(d.s_start_m) || !std::isfinite(d.s_end_m) || !std::isfinite(d.length_m) || d.length_m <= 0.0 || d.s_end_m <= d.s_start_m) {
                    throw std::runtime_error(
                        "Sector analysis: sector invalido en indice " + std::to_string(i)
                    );
                }

                if (i > 0 && d.s_start_m < sectors[i - 1].s_end_m - kBoundaryTolM) {
                    throw std::runtime_error(
                        "Sector analysis: sectores solapados o desordenados en indice " + std::to_string(i)
                    );
                }
            }
        }

        std::string csv_escape(std::string_view sv) {
            bool needs_quotes = false;
            for (const char ch : sv) {
                if (ch == ',' || ch == '"' || ch == '\n' || ch == '\r') {
                    needs_quotes = true;
                    break;
                }
            }

            if (!needs_quotes) {
                return std::string(sv);
            }
            std::string out;
            out.reserve(sv.size() + 2);
            out.push_back('"');
            for (const char ch : sv) {
                if (ch == '"') {
                    out.push_back('"');
                }
                out.push_back(ch);
            }
            out.push_back('"');
            return out;
        }
    }

    std::vector<SectorDefinition> build_sector_definitions(const TrackConfig& track) {
        validate_track_config(track, "sector_analysis");

        std::vector<SectorDefinition> out;
        out.reserve(track.segments.size());
        double s_cursor = 0.0;
        for (std::size_t i = 0; i < track.segments.size(); ++i) {
            const TrackSegment& seg = track.segments[i];
            SectorDefinition d{};
            d.index = i;
            d.name = seg.name;
            d.type = seg.type;
            d.s_start_m = s_cursor;
            d.s_end_m = s_cursor + seg.length_m;
            d.length_m = seg.length_m;
            d.radius_m = (seg.type == SegmentType::Straight) ? 0.0 : seg.radius_m;
            d.grip_scale = seg.grip_scale;
            out.push_back(std::move(d));
            s_cursor += seg.length_m;
        }
        return out;
    }

    SectorAnalysisResult analyze_sectors(
        const std::vector<SectorDefinition>& sectors,
        const SectorTraceView& trace,
        const std::string& track_name,
        double length_tol_m
    ) {
        validate_sector_definitions(sectors);
        validate_trace_view(trace);
        if (!std::isfinite(length_tol_m) || length_tol_m < 0.0) {
            throw std::runtime_error("Sector analysis: length_tol_m debe ser finito y >= 0");
        }

        const double s_min_bound = trace.s_m.front();
        const double s_max_bound = trace.s_m.back();
        if (std::abs(s_min_bound - sectors.front().s_start_m) > length_tol_m || std::abs(s_max_bound - sectors.back().s_end_m) > length_tol_m) {
            std::ostringstream oss;
            oss << std::fixed << std::setprecision(2)
                << "Sector analysis: longitud de telemetria [" << s_min_bound << ", " << s_max_bound
                << "] m no coincide con sectores [" << sectors.front().s_start_m << ", "
                << sectors.back().s_end_m << "] m (tol " << length_tol_m << " m)";
            throw std::runtime_error(oss.str());
        }

        const double t0 = interpolate_linear(
            trace.s_m,
            trace.time_s,
            std::clamp(sectors.front().s_start_m, s_min_bound, s_max_bound)
        );
        const bool has_glong = !trace.g_long.empty();
        const bool has_glat = !trace.g_lat.empty();

        SectorAnalysisResult result{};
        result.track_name = track_name;
        result.total_length_m = sectors.back().s_end_m - sectors.front().s_start_m;
        result.sectors.reserve(sectors.size());

        for (const SectorDefinition& def : sectors) {
            const double s0 = std::clamp(def.s_start_m, s_min_bound, s_max_bound);
            const double s1 = std::clamp(def.s_end_m, s_min_bound, s_max_bound);
            if (s1 < s0) {
                throw std::runtime_error("Sector analysis: rango de sector invertido tras ajuste");
            }

            SectorMetrics m{};
            m.index = def.index;
            m.name = def.name;
            m.type = def.type;
            m.s_start_m = def.s_start_m;
            m.s_end_m = def.s_end_m;
            m.length_m = def.length_m;
            m.radius_m = def.radius_m;
            m.grip_scale = def.grip_scale;

            m.t_start_s = interpolate_linear(trace.s_m, trace.time_s, s0);
            m.t_end_s = interpolate_linear(trace.s_m, trace.time_s, s1);
            m.sector_time_s = std::max(0.0, m.t_end_s - m.t_start_s);
            m.cum_time_s = std::max(0.0, m.t_end_s - t0);

            m.entry_v_kph = interpolate_linear(trace.s_m, trace.v_kph, s0);
            m.exit_v_kph = interpolate_linear(trace.s_m, trace.v_kph, s1);

            m.min_v_kph = m.entry_v_kph;
            m.min_v_s_m = s0;
            m.max_v_kph = m.entry_v_kph;
            m.max_v_s_m = s0;
            if (m.exit_v_kph < m.min_v_kph) {
                m.min_v_kph = m.exit_v_kph;
                m.min_v_s_m = s1;
            }
            if (m.exit_v_kph > m.max_v_kph) {
                m.max_v_kph = m.exit_v_kph;
                m.max_v_s_m = s1;
            }

            if (has_glat) {
                const double gl0 = interpolate_linear(trace.s_m, trace.g_lat, s0);
                const double gl1 = interpolate_linear(trace.s_m, trace.g_lat, s1);
                m.peak_abs_g_lat = std::max(std::abs(gl0), std::abs(gl1));
            }
            if (has_glong) {
                const double gx0 = interpolate_linear(trace.s_m, trace.g_long, s0);
                const double gx1 = interpolate_linear(trace.s_m, trace.g_long, s1);
                m.peak_accel_g = std::max({0.0, gx0, gx1});
                m.peak_brake_g = std::max({0.0, -gx0, -gx1});
            }

            const auto it_begin = std::upper_bound(trace.s_m.begin(), trace.s_m.end(), s0);
            const auto it_end = std::lower_bound(trace.s_m.begin(), trace.s_m.end(), s1);
            const std::size_t idx_begin = static_cast<std::size_t>(it_begin - trace.s_m.begin());
            const std::size_t idx_end = static_cast<std::size_t>(it_end - trace.s_m.begin());

            for (std::size_t i = idx_begin; i < idx_end; ++i) {
                const double v = trace.v_kph[i];
                if (v < m.min_v_kph) {
                    m.min_v_kph = v;
                    m.min_v_s_m = trace.s_m[i];
                }
                if (v > m.max_v_kph) {
                    m.max_v_kph = v;
                    m.max_v_s_m = trace.s_m[i];
                }
                if (has_glat) {
                    m.peak_abs_g_lat = std::max(m.peak_abs_g_lat, std::abs(trace.g_lat[i]));
                }
                if (has_glong) {
                    const double gx = trace.g_long[i];
                    m.peak_accel_g = std::max(m.peak_accel_g, gx);
                    m.peak_brake_g = std::max(m.peak_brake_g, -gx);
                }
            }
            
            const double effective_len = s1 - s0;
            m.avg_v_kph = (m.sector_time_s > 1e-12)
                ? ((effective_len / m.sector_time_s) * 3.6)
                : m.entry_v_kph;
            
            m.has_apex = (def.type != SegmentType::Straight);
            if (m.has_apex) {
                m.apex_v_kph = m.min_v_kph;
                m.apex_s_m = m.min_v_s_m;        
            }

            result.sectors.push_back(std::move(m));
        }

        result.total_time_s = result.sectors.back().cum_time_s;
        return result;
    }

    SectorAnalysisResult analyze_track_sectors(
        const TrackConfig& track,
        const SectorTraceView& trace,
        double length_tol_m
    ) {
        const std::vector<SectorDefinition> defs = build_sector_definitions(track);
        return analyze_sectors(defs, trace, track.name, length_tol_m);
    }

    SectorComparisonResult compare_sector_analyses(
        const SectorAnalysisResult& cand,
        const SectorAnalysisResult& ref,
        const std::string& cand_label,
        const std::string& ref_label
    ) {
        if (cand.sectors.empty() || ref.sectors.empty()) {
            throw std::runtime_error("Sector comparison: ambos analisis deben contener sectores");
        }
        if (cand.sectors.size() != ref.sectors.size()) {
            throw std::runtime_error("Sector comparison: cantidad de sectores distinta entre cand y ref");
        }

        SectorComparisonResult out{};
        out.track_name = cand.track_name.empty() ? ref.track_name : cand.track_name;
        out.cand_label = cand_label;
        out.ref_label = ref_label;
        out.sectors.reserve(cand.sectors.size());

        double best_dt = std::numeric_limits<double>::infinity();
        double worst_dt = -std::numeric_limits<double>::infinity();

        for (std::size_t i = 0; i < cand.sectors.size(); ++i) {
            const SectorMetrics& c = cand.sectors[i];
            const SectorMetrics& r = ref.sectors[i];
            if (std::abs(c.s_start_m - r.s_start_m) > kBoundaryTolM || std::abs(c.s_end_m - r.s_end_m) > kBoundaryTolM) {
                throw std::runtime_error(
                    "Sector comparison: fronteras desalineadas en sector " + std::to_string(i)
                );
            }

            SectorDelta d{};
            d.index = c.index;
            d.name = c.name;
            d.type = c.type;
            d.s_start_m = c.s_start_m;
            d.s_end_m = c.s_end_m;
            d.length_m = c.length_m;
            d.radius_m = c.radius_m;
            d.grip_scale = c.grip_scale;

            d.cand_time_s = c.sector_time_s;
            d.ref_time_s = r.sector_time_s;
            d.delta_time_s = c.sector_time_s - r.sector_time_s;
            d.cum_delta_s = c.cum_time_s - r.cum_time_s;

            d.cand_entry_kph = c.entry_v_kph;
            d.ref_entry_kph = r.entry_v_kph;
            d.delta_entry_kph = c.entry_v_kph - r.entry_v_kph;

            d.has_apex = c.has_apex && r.has_apex;
            if (d.has_apex) {
                d.cand_apex_kph = c.apex_v_kph;
                d.ref_apex_kph = r.apex_v_kph;
                d.delta_apex_kph = c.apex_v_kph - r.apex_v_kph;
                d.cand_apex_s_m = c.apex_s_m;
                d.ref_apex_s_m = r.apex_s_m;
                d.delta_apex_s_m = c.apex_s_m - r.apex_s_m;
            }

            d.cand_exit_kph = c.exit_v_kph;
            d.ref_exit_kph = r.exit_v_kph;
            d.delta_exit_kph = c.exit_v_kph - r.exit_v_kph;

            d.cand_min_kph = c.min_v_kph;
            d.ref_min_kph = r.min_v_kph;
            d.cand_max_kph = c.max_v_kph;
            d.ref_max_kph = r.max_v_kph;
            d.cand_avg_kph = c.avg_v_kph;
            d.ref_avg_kph = r.avg_v_kph;

            d.cand_peak_g_lat = c.peak_abs_g_lat;
            d.ref_peak_g_lat = r.peak_abs_g_lat;
            d.cand_peak_brake_g = c.peak_brake_g;
            d.ref_peak_brake_g = r.peak_brake_g;

            if (d.type == SegmentType::Straight) {
                out.straight_delta_s += d.delta_time_s;
            } else {
                out.corner_delta_s += d.delta_time_s;
            }
            if (d.delta_time_s < best_dt) {
                best_dt = d.delta_time_s;
                out.best_sector_index = i;
            }
            if (d.delta_time_s > worst_dt) {
                worst_dt = d.delta_time_s;
                out.worst_sector_index = i;
            }
            out.sectors.push_back(std::move(d));
        }

        out.total_delta_s = cand.total_time_s - ref.total_time_s;
        return out;
    }

    void export_sector_analysis_csv(
        const std::filesystem::path& path,
        const SectorAnalysisResult& analysis
    ) {
        if (!path.parent_path().empty()) {
            std::filesystem::create_directories(path.parent_path());
        }
        std::ofstream out(path);
        if (!out.is_open()) {
            throw std::runtime_error("No se pudo escribir CSV de sectores: " + path.string());
        }

        out << "sector_num,name,type,s_start_m,s_end_m,length_m,radius_m,grip_scale,"
               "t_start_s,t_end_s,sector_time_s,cum_time_s,"
               "entry_v_kph,apex_v_kph,apex_s_m,exit_v_kph,"
               "min_v_kph,min_v_s_m,max_v_kph,max_v_s_m,avg_v_kph,"
               "peak_abs_g_lat,peak_accel_g,peak_brake_g\n";
        
        out << std::fixed;
        for (const SectorMetrics& s : analysis.sectors) {
            out << (s.index + 1) << ','
                << csv_escape(s.name) << ','
                << segment_type_to_string(s.type) << ','
                << std::setprecision(4) << s.s_start_m << ','
                << s.s_end_m << ','
                << s.length_m << ','
                << std::setprecision(3) << s.radius_m << ','
                << s.grip_scale << ','
                << std::setprecision(6) << s.t_start_s << ','
                << s.t_end_s << ','
                << s.sector_time_s << ','
                << s.cum_time_s << ','
                << std::setprecision(3) << s.entry_v_kph << ',';
            if (s.has_apex) {
                out << s.apex_v_kph << ',' << s.apex_s_m << ',';
            } else {
                out << ",,";
            }
            out << s.exit_v_kph << ','
                << s.min_v_kph << ','
                << s.min_v_s_m << ','
                << s.max_v_kph << ','
                << s.max_v_s_m << ','
                << s.avg_v_kph << ','
                << s.peak_abs_g_lat << ','
                << s.peak_accel_g << ','
                << s.peak_brake_g << '\n';
        }

        out.flush();
        if (!out.good()) {
            throw std::runtime_error("Error al volcar CSV de sectores: " + path.string());
        }
    }

    void export_sector_comparison_csv(
        const std::filesystem::path& path,
        const SectorComparisonResult& comparison
    ) {
        if (!path.parent_path().empty()) {
            std::filesystem::create_directories(path.parent_path());
        }
        std::ofstream out(path);
        if (!out.is_open()) {
            throw std::runtime_error("No se pudo escribir CSV comparativo de sectores: " + path.string());
        }

        out << "sector_num,name,type,s_start_m,s_end_m,length_m,radius_m,grip_scale,"
               "cand_time_s,ref_time_s,delta_time_s,cum_delta_s,"
               "cand_entry_kph,ref_entry_kph,delta_entry_kph,"
               "cand_apex_kph,ref_apex_kph,delta_apex_kph,"
               "cand_apex_s_m,ref_apex_s_m,delta_apex_s_m,"
               "cand_exit_kph,ref_exit_kph,delta_exit_kph,"
               "cand_min_kph,ref_min_kph,cand_max_kph,ref_max_kph,"
               "cand_avg_kph,ref_avg_kph,"
               "cand_peak_g_lat,ref_peak_g_lat,cand_peak_brake_g,ref_peak_brake_g\n";

        out << std::fixed;
        for (const SectorDelta& s : comparison.sectors) {
            out << (s.index + 1) << ','
                << csv_escape(s.name) << ','
                << segment_type_to_string(s.type) << ','
                << std::setprecision(4) << s.s_start_m << ','
                << s.s_end_m << ','
                << s.length_m << ','
                << std::setprecision(3) << s.radius_m << ','
                << s.grip_scale << ','
                << std::setprecision(6) << s.cand_time_s << ','
                << s.ref_time_s << ','
                << s.delta_time_s << ','
                << s.cum_delta_s << ','
                << std::setprecision(3) << s.cand_entry_kph << ','
                << s.ref_entry_kph << ','
                << s.delta_entry_kph << ',';
            if (s.has_apex) {
                out << s.cand_apex_kph << ','
                    << s.ref_apex_kph << ','
                    << s.delta_apex_kph << ','
                    << s.cand_apex_s_m << ','
                    << s.ref_apex_s_m << ','
                    << s.delta_apex_s_m << ',';
            } else {
                out << ",,,,,,";
            }
            out << s.cand_exit_kph << ','
                << s.ref_exit_kph << ','
                << s.delta_exit_kph << ','
                << s.cand_min_kph << ','
                << s.ref_min_kph << ','
                << s.cand_max_kph << ','
                << s.ref_max_kph << ','
                << s.cand_avg_kph << ','
                << s.ref_avg_kph << ','
                << s.cand_peak_g_lat << ','
                << s.ref_peak_g_lat << ','
                << s.cand_peak_brake_g << ','
                << s.ref_peak_brake_g << '\n';
        }

        out.flush();
        if (!out.good()) {
            throw std::runtime_error("Error al volcar CSV comparativo de sectores: " + path.string());
        }
    }
}