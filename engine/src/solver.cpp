#include "apexbench/solver.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <vector>

namespace apexbench {

    namespace {
        constexpr double kMinSpeedForPowerMps = 1e-3;
        constexpr double kCurvatureEps = 1e-12;
        constexpr double kClosureSpeedTolMps = 1e-6;
        constexpr int kMaxClosedLoopPasses = 5;
        constexpr int kApexBisectionIterations = 60;

        struct PhysicsParams {

            double mass_kg = 0.0;
            double weight_N = 0.0;
            double downforce_coeff = 0.0;
            double drag_coeff = 0.0;
            double c_rr = 0.0;
            double mu_lat = 0.0;
            double mu_accel = 0.0;
            double mu_brake = 0.0;
            double wheel_power_W = 0.0;
            double max_speed_mps = 0.0;

        };

        PhysicsParams build_params(const VehicleConfig& v, const TrackConfig& t) {

            const double q_area = 0.5 *t.air_density_kgpm3 * v.frontal_area_m2;
            PhysicsParams p{};
            p.mass_kg = v.mass_kg;
            p.weight_N = v.mass_kg * kGravityMps2;
            p.downforce_coeff = q_area * v.cl;
            p.drag_coeff = q_area * v.cd;
            p.c_rr = v.rolling_resistance_coeff;
            p.mu_lat = v.mu_lat;
            p.mu_accel = v.mu_long_accel;
            p.mu_brake = v.mu_long_brake;
            p.wheel_power_W = v.max_power_W * v.drivetrain_efficiency;
            p.max_speed_mps = v.max_speed_mps;
            return p;

        };

        double downforce_N(const PhysicsParams& p, double v) {
            return p.downforce_coeff * v * v;
        };

        double drag_N(const PhysicsParams& p, double v) {
            return p.drag_coeff * v * v;
        };
        
        double normal_load_N(const PhysicsParams& p, double v) {
            return p.weight_N + downforce_N(p, v);
        };

        double rolling_res_N(const PhysicsParams& p, double v) {
            return p.c_rr * normal_load_N(p, v);
        };

        double engine_force_N(const PhysicsParams& p, double v) {
            if (v <= kMinSpeedForPowerMps) {
                return std::numeric_limits<double>::infinity();
            }
            return p.wheel_power_W / v;
        };

        double lateral_utilization(
            const PhysicsParams& p,
            double v,
            double abs_curvature,
            double grip_scale
        ) {

            const double f_z = normal_load_N(p, v);
            const double f_y_max = grip_scale * p.mu_lat * f_z;
            if (f_y_max <= 0.0) {
                return 1.0;
            }
            const double f_y_req = p.mass_kg * abs_curvature * v * v;
            return f_y_req / f_y_max;
        };

        double tire_accel_limit_N (
            const PhysicsParams& p,
            double v,
            double abs_curvature,
            double grip_scale
        ) {
            const double rho_y = lateral_utilization(p, v, abs_curvature, grip_scale);
            if (rho_y >= 1.0) {
                return 0.0;
            }
            const double f_z = normal_load_N(p, v);
            return grip_scale * p.mu_accel * f_z * std::sqrt(1.0 - rho_y * rho_y);
        };

        double tire_brake_limit_N(
            const PhysicsParams& p,
            double v,
            double abs_curvature,
            double grip_scale
        ) {
            const double rho_y = lateral_utilization(p, v, abs_curvature, grip_scale);
            if (rho_y >= 1.0) {
                return 0.0;
            }
            const double f_z = normal_load_N(p, v);
            return grip_scale * p.mu_brake * f_z * std::sqrt(1.0 - rho_y * rho_y);
        };

        double max_drive_force_N(
            const PhysicsParams& p,
            double v,
            double abs_curvature,
            double grip_scale
        ) {
            return std::min(
                engine_force_N(p, v),
                tire_accel_limit_N(p, v, abs_curvature, grip_scale)
            );
        };

        bool can_sustain_speed (
            const PhysicsParams& p,
            double v,
            double abs_curvature,
            double grip_scale
        ) {
            if (lateral_utilization(p, v, abs_curvature, grip_scale) > 1.0) {
                return false;
            }
            const double f_resist = drag_N(p, v) + rolling_res_N(p, v);
            const double f_drive = max_drive_force_N(p, v, abs_curvature, grip_scale);
            return f_drive >= f_resist;
        };

        double compute_pure_lateral_limit(
            const PhysicsParams& p,
            double abs_curvature,
            double grip_scale
        ) {
            if (abs_curvature <= kCurvatureEps) {
                return p.max_speed_mps;
            }
            const double denom = p.mass_kg * abs_curvature - grip_scale * p.mu_lat *p.downforce_coeff;
            if (denom <= 0.0) {
                return p.max_speed_mps;
            }
            const double v_sq = (grip_scale * p.mu_lat * p.weight_N) / denom;
            return std::min(p.max_speed_mps, std::sqrt(std::max(0.0, v_sq)));
        };

        double compute_apex_speed(
            const PhysicsParams& p,
            double abs_curvature,
            double grip_scale
        ) {
            const double hi_init = compute_pure_lateral_limit(p, abs_curvature, grip_scale);
            if (can_sustain_speed(p, hi_init, abs_curvature, grip_scale)) {
                return hi_init;
            }

            double lo = 0.0;
            double hi = hi_init;
            for (int iter = 0; iter < kApexBisectionIterations; ++iter) {
                const double mid = 0.5 * (lo + hi);
                if (can_sustain_speed(p, mid, abs_curvature, grip_scale)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
                return lo;
            }

        };

        double forward_accel_mps2(
            const PhysicsParams& p,
            double v,
            double abs_curvature,
            double grip_scale
        ) {
            const double f_drive = max_drive_force_N(p, v, abs_curvature, grip_scale);
            const double f_resist = drag_N(p, v) + rolling_res_N(p, v);
            return (f_drive - f_resist) / p.mass_kg;
        };

        double backward_decel_mps2(
            const PhysicsParams& p,
            double v,
            double abs_curvature,
            double grip_scale
        ) {
            const double f_brake = tire_brake_limit_N(p, v, abs_curvature, grip_scale);
            const double f_resist = drag_N(p, v) + rolling_res_N(p, v);
            return (f_brake + f_resist) / p.mass_kg;
        };

        double step_forward_midpoint(
            const PhysicsParams& p,
            const TrackPoint& pt,
            double v_curr,
            double v_cap_curr,
            double v_cap_next

        ) {
            const double abs_k = std::abs(pt.curvature_1pm);
            const double a1 = forward_accel_mps2(p, v_curr, abs_k, pt.grip_scale);
            const double v_pred = std::min(
                v_cap_curr,
                std::sqrt(std::max(0.0, v_curr * v_curr + 2.0 * a1 * pt.ds_m))
            );
            const double v_mid = 0.5 * (v_curr + v_pred);
            const double a_mid = forward_accel_mps2(p, v_mid, abs_k, pt.grip_scale);
            const double v_cand = std::sqrt(std::max(0.0, v_curr * v_curr + 2.0 * a_mid * pt.ds_m));
            return std::min({v_cap_curr, v_cap_next, v_cand});

        };

        double step_backward_midpoint (
            const PhysicsParams& p,
            const TrackPoint& pt,
            double v_exit,
            double v_cap_curr
        ) {
            if (v_exit >= v_cap_curr) {
                return v_cap_curr;
            }
            const double abs_k = std::abs(pt.curvature_1pm);
            const double d1 = backward_decel_mps2(p, v_exit, abs_k, pt.grip_scale);
            const double v_pred = std::min(
                v_cap_curr,
                std::sqrt(v_exit * v_exit + 2.0 * d1 * pt.ds_m)
            );
            const double v_mid = 0.5 * (v_exit + v_pred);
            const double d_mid = backward_decel_mps2(p, v_mid, abs_k, pt.grip_scale);
            const double v_entry = std::sqrt(v_exit * v_exit + 2.0 * d_mid * pt.ds_m);
            return std::min(v_cap_curr, v_entry);
        };

    }

    SimulationResult solve_point_mass_3pass(
        const VehicleConfig& vehicle,
        const TrackConfig& track,
        const TrackGeometry& geometry
    ) {
        const std::size_t n = geometry.points.size();
        if (n < 2) {
            throw std::runtime_error("La pista discretizada requiere al menos 2 puntos para simular.");
        }

        const PhysicsParams p =  build_params(vehicle, track);

        std::vector<double> v_apex(n, 0.0);
        std::size_t start_idx = 0;
        for (std::size_t i = 0; i < n; ++i) {
            const TrackPoint& pt = geometry.points[i];
            v_apex[i] = compute_apex_speed(p, std::abs(pt.curvature_1pm), pt.grip_scale);
            if (v_apex[i] < v_apex[start_idx]) {
             start_idx = i;
            }
        };

        std::vector<double> v_fwd = v_apex;
        if (track.closed_loop) {
            for (int pass = 0; pass < kMaxClosedLoopPasses; ++pass) {
                bool changed = false;
                for (std::size_t step = 0; step < n; ++step) {
                    const std::size_t curr = (start_idx + step) % n;
                    const std::size_t next = (curr + 1) % n;
                    const double v_next = step_forward_midpoint(
                        p,
                        geometry.points[curr],
                        v_fwd[curr],
                        v_apex[curr],
                        v_apex[next]
                    );
                    if (std::abs(v_next - v_fwd[next]) > kClosureSpeedTolMps) {
                        changed = true;
                    }
                    v_fwd[next] = v_next;
                }
                if (!changed) {
                    break;
                }
            }
        } else {
            v_fwd[0] = 0.0;
            for (std::size_t i = 0; i + 1 < n; ++i) {
                v_fwd[i + 1] = step_forward_midpoint(
                    p,
                    geometry.points[i],
                    v_fwd[i],
                    v_apex[i],
                    v_apex[i + 1]
                );
            }
        }

        std::vector<double> v_bwd = v_fwd;
        if (track.closed_loop) {
            for (int pass = 0; pass < kMaxClosedLoopPasses; ++pass) {
                bool changed = false;
                for (std::size_t step = 0; step < n; ++step) {
                    const std::size_t next = (start_idx + n - (step % n)) % n;
                    const std::size_t curr = (next + n - 1) % n;
                    const double v_entry = step_backward_midpoint(
                        p,
                        geometry.points[curr],
                        v_bwd[next],
                        v_fwd[curr]
                    );
                    if (std::abs(v_entry - v_bwd[curr]) > kClosureSpeedTolMps) {
                        changed = true;
                    }
                    v_bwd[curr] = v_entry;
                }
                if (!changed) {
                    break;
                }
            }
        } else {
            for (std::size_t i = n - 1; i > 0; --i) {
                const std::size_t curr = i - 1;
                v_bwd[curr] = step_backward_midpoint(
                    p,
                    geometry.points[curr],
                    v_bwd[i],
                    v_fwd[curr]
                );
            }
        }

        SimulationResult result{};
        result.samples.resize(n);

        double elapsed_time_s = 0.0;
        double total_dist_m = 0.0;
        double accel_dist_m = 0.0;
        double brake_dist_m = 0.0;
        double corner_dist_m = 0.0;
        double top_speed_dist_m = 0.0;

        SimulationSummary summary{};
        summary.min_speed_mps = std::numeric_limits<double>::infinity();
        summary.max_speed_mps = 0.0;

        for (std::size_t i = 0; i < n; ++i) {
            const TrackPoint& pt = geometry.points[i];
            const double v = std::min({v_apex[i], v_fwd[i], v_bwd[i]});
            const double abs_k = std::abs(pt.curvature_1pm);

            double dt_s = 0.0;
            double ax_mps2 = 0.0;
            const bool has_interval = track.closed_loop || (i + 1 < n);
            if (has_interval) {
                const std::size_t next = (i + 1) % n;
                const double v_next = std::min({v_apex[next], v_fwd[next], v_bwd[next]});
                const double v_sum = v + v_next;
                if (v_sum > 1e-9) {
                    dt_s = (2.0 * pt.ds_m) / v_sum;
                }
                if (pt.ds_m > 0.0) {
                    ax_mps2 = (v_next * v_next - v * v) / (2.0 * pt.ds_m);
                }
            } else if (i > 0) {
                ax_mps2 = result.samples[i - 1].ax_mps2;
            }

            const double ay_mps2 = pt.curvature_1pm * v * v;
            const double df_N = downforce_N(p, v);
            const double dr_N = drag_N(p, v);
            const double fz_N = p.weight_N + df_N;
            const double rr_N = p.c_rr * fz_N;
            const double fx_tire_N = p.mass_kg * ax_mps2 + dr_N + rr_N;

            double throttle = 0.0;
            double brake = 0.0;
            std::string phase = "accelerating";

            if (fx_tire_N < -1.0) {
                const double max_brake_N = tire_brake_limit_N(p, v, abs_k, pt.grip_scale);
                brake = (max_brake_N > 1e-6)
                ? std::clamp(-fx_tire_N / max_brake_N, 0.0, 1.0)
                : 1.0;
            phase = "braking";
            } else {
                const double max_accel_N = max_drive_force_N(p, v, abs_k, pt.grip_scale);
                throttle = (max_accel_N > 1e-6)
                    ? std::clamp(fx_tire_N / max_accel_N, 0.0, 1.0)
                    : 0.0;

                if (v >= v_apex[i] - 1e-2 && std::abs(ax_mps2) < 0.05) {
                    phase = (abs_k > kCurvatureEps) ? "corner_limit" : "top_speed";
                } else {
                    phase = "accelerating";
                }
            }

            const double g_long = ax_mps2 / kGravityMps2;
            const double g_lat = ay_mps2 / kGravityMps2;
            const double g_total = std::hypot(g_lat, g_long);

            TelemetrySample sample{};
            sample.index = pt.index;
            sample.segment_index = pt.segment_index;
            sample.s_m = pt.s_m;
            sample.ds_m = pt.ds_m;
            sample.time_s = elapsed_time_s;
            sample.dt_s = dt_s;
            sample.x_m = pt.x_m;
            sample.y_m = pt.y_m;
            sample.heading_rad = pt.heading_rad;
            sample.curvature_1pm = pt.curvature_1pm;
            sample.grip_scale = pt.grip_scale;
            sample.v_apex_mps = v_apex[i];
            sample.v_fwd_mps = v_fwd[i];
            sample.v_bwd_mps = v_bwd[i];
            sample.v_mps = v;
            sample.v_kph = v * 3.6;
            sample.ax_mps2 = ax_mps2;
            sample.ay_mps2 = ay_mps2;
            sample.g_long = g_long;
            sample.g_lat = g_lat;
            sample.g_total = g_total;
            sample.downforce_N = df_N;
            sample.drag_N = dr_N;
            sample.normal_load_N = fz_N;
            sample.fx_tire_N = fx_tire_N;
            sample.throttle = throttle;
            sample.brake = brake;
            sample.phase = phase;
            result.samples[i] = sample;

            summary.max_speed_mps = std::max(summary.max_speed_mps, v);
            summary.min_speed_mps = std::min(summary.min_speed_mps, v);
            summary.peak_lat_g = std::max(summary.peak_lat_g, std::abs(g_lat));
            if (g_long > 0.0) {
                summary.peak_accel_g = std::max(summary.peak_accel_g, g_long);
            } else {
                summary.peak_brake_g = std::max(summary.peak_brake_g, -g_long);
            }

            if (has_interval) {
                elapsed_time_s += dt_s;
                total_dist_m += pt.ds_m;
                if (phase == "braking") {
                    brake_dist_m += pt.ds_m;
                } else if (phase == "corner_limit") {
                    corner_dist_m += pt.ds_m;
                } else if (phase == "top_speed") {
                    top_speed_dist_m += pt.ds_m;
                } else {
                    accel_dist_m += pt.ds_m;
                }
            }

        }

        summary.lap_time_s = elapsed_time_s;
        summary.avg_speed_mps = (elapsed_time_s > 0.0) ? (total_dist_m / elapsed_time_s) : 0.0;
        summary.avg_speed_kph = summary.avg_speed_mps * 3.6;
        summary.max_speed_kph = summary.max_speed_mps * 3.6;
        summary.min_speed_kph = summary.min_speed_mps * 3.6;

        if (total_dist_m > 0.0) {
            summary.accel_fraction = accel_dist_m / total_dist_m;
            summary.braking_fraction = brake_dist_m / total_dist_m;
            summary.corner_limit_fraction = corner_dist_m / total_dist_m;
            summary.top_speed_fraction = top_speed_dist_m / total_dist_m;
        }

        result.summary = summary;
        return result;

    }

}