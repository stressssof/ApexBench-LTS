#include "apexbench/solver.hpp"
#include "apexbench/tire_model.hpp"
#include "apexbench/drivetrain.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <vector>

namespace apexbench {

    namespace {
        constexpr double kMinSpeedForPowerMps = 1e-3;
        constexpr double kCurvatureEps = 1e-12;
        constexpr double kClosureSpeedTolMps = 1e-6;
        constexpr int kMaxClosedLoopPasses = 5;
        constexpr int kApexBisectionIterations = 60;
        constexpr int kAccelBisectionIterations = 40;
        constexpr double kMinMuScale = 0.55;
        constexpr double kMaxMuScale = 1.22;
        constexpr double kRadToDeg = 180.0 / std::numbers::pi;
        constexpr int kMaxAeroIterations = 50;
        constexpr double kAeroRelaxation = 0.5;
        constexpr double kAeroLoadTolN = 0.05;

        struct PhysicsParams {

            double mass_kg = 0.0;
            double weight_N = 0.0;
            double weight_front_N = 0.0;
            double weight_rear_N = 0.0;
            double fz_ref_N = 0.0;
            double wheelbase_m = 0.0;
            double cg_height_m = 0.0;
            double front_weight_dist = 0.0;
            double track_front_m = 0.0;
            double track_rear_m = 0.0;
            double lltd_front = 0.0;
            double brake_bias_front = 0.0;
            double q_area = 0.0;
            double cl = 0.0;
            double cd = 0.0;
            double downforce_coeff = 0.0;
            double drag_coeff = 0.0;
            double aero_balance_front = 0.0;
            double c_rr = 0.0;
            double ride_height_front_static_m = 0.0;
            double ride_height_rear_static_m = 0.0;
            double min_ride_height_m = 0.0;
            double k_heave_front_Npm = 0.0;
            double k_heave_rear_Npm = 0.0;
            double dcl_dh_front_1pm = 0.0;
            double dcl_dh_rear_1pm = 0.0;
            double dcl_dpitch_1pdeg = 0.0;
            double dcd_dh_front_1pm = 0.0;
            double dcd_dh_rear_1pm = 0.0;
            double dcd_dpitch_1pdeg = 0.0;
            double dbal_dh_front_1pm = 0.0;
            double dbal_dh_rear_1pm = 0.0;
            double dbal_dpitch_1pdeg = 0.0;
            double cl_min = 0.0;
            double cl_max = 0.0;
            double cd_min = 0.0;
            double cd_max = 0.0;
            double aero_balance_front_min = 0.0;
            double aero_balance_front_max = 1.0;
            bool has_suspension = false;
            bool has_dynamic_aero = false;

            double mu_lat = 0.0;
            double mu_accel = 0.0;
            double mu_brake = 0.0;
            double load_sesitivity = 0.0;
            double wheel_power_W = 0.0;
            double max_speed_mps = 0.0;

            DriveLayout drive_layout = DriveLayout::Rwd;
            TireModelType tire_model = TireModelType::LinearLoadSensitive;
            PacejkaAxleModel pacejka_front{};
            PacejkaAxleModel pacejka_rear{};
            double max_mu_accel_bound = 0.0;
            double max_mu_brake_bound = 0.0;

            DrivetrainModel drivetrain{};
            double drivetrain_efficiency = 1.0;
            double wheel_radius_m = 0.0;
            DiffType diff_type = DiffType::Locked;
            double diff_torque_bias_ratio = 2.5;
            double diff_preload_Nm = 0.0;
            EnergyMode energy_mode = EnergyMode::Mechanical;
            double motor_efficiency = 0.92;
            double bsfc_g_per_kWh = 280.0;
            double fuel_density_kg_per_L = 0.745;
            double battery_capacity_kWh = 0.0;
            double initial_soc = 1.0;
            double regen_max_power_W = 0.0;
            double regen_efficiency = 0.80;
            double regen_bias_front = -1.0;
            TireThermalConfig tire_thermal{};

        };

        struct AxleUtilization{

            double front = 0.0;
            double rear = 0.0;

        };
    
        PhysicsParams build_params(const VehicleConfig& v, const TrackConfig& t) {

            const double q_area = 0.5 *t.air_density_kgpm3 * v.frontal_area_m2;
            const double weight_N = v.mass_kg * kGravityMps2;

            PhysicsParams p{};
            p.mass_kg = v.mass_kg;
            p.weight_N = weight_N;
            p.weight_front_N = weight_N * v.front_weight_dist;
            p.weight_rear_N = weight_N * (1.0 - v.front_weight_dist);
            p.fz_ref_N = 0.25 * weight_N;
            p.wheelbase_m = v.wheelbase_m;
            p.cg_height_m = v.cg_height_m;
            p.front_weight_dist = v.front_weight_dist;
            p.track_front_m = v.track_front_m;
            p.track_rear_m = v.track_rear_m;
             p.lltd_front = effective_lltd_front(v);
            p.brake_bias_front = v.brake_bias_front;
            p.q_area = q_area;
            p.cl = v.cl;
            p.cd = v.cd;
            p.downforce_coeff = q_area * v.cl;
            p.drag_coeff = q_area * v.cd;
            p.aero_balance_front = v.aero_balance_front;
            p.c_rr = v.rolling_resistance_coeff;
            p.ride_height_front_static_m = v.ride_height_front_static_m;
            p.ride_height_rear_static_m = v.ride_height_rear_static_m;
            p.min_ride_height_m = v.min_ride_height_m;
            p.k_heave_front_Npm = v.heave_stiffness_front_Npm;
            p.k_heave_rear_Npm = v.heave_stiffness_rear_Npm;
            p.dcl_dh_front_1pm = v.dcl_dh_front_1pm;
            p.dcl_dh_rear_1pm = v.dcl_dh_rear_1pm;
            p.dcl_dpitch_1pdeg = v.dcl_dpitch_1pdeg;
            p.dcd_dh_front_1pm = v.dcd_dh_front_1pm;
            p.dcd_dh_rear_1pm = v.dcd_dh_rear_1pm;
            p.dcd_dpitch_1pdeg = v.dcd_dpitch_1pdeg;
            p.dbal_dh_front_1pm = v.dbal_dh_front_1pm;
            p.dbal_dh_rear_1pm = v.dbal_dh_rear_1pm;
            p.dbal_dpitch_1pdeg = v.dbal_dpitch_1pdeg;
            p.cl_min = v.cl_min;
            p.cl_max = v.cl_max;
            p.cd_min = v.cd_min;
            p.cd_max = v.cd_max;
            p.aero_balance_front_min = v.aero_balance_front_min;
            p.aero_balance_front_max = v.aero_balance_front_max;
            p.has_suspension = (v.heave_stiffness_front_Npm > 0.0 || v.heave_stiffness_rear_Npm > 0.0);
            const bool has_aero_sens =
                (std::abs(v.dcl_dh_front_1pm) > 0.0) ||
                (std::abs(v.dcl_dh_rear_1pm) > 0.0) ||
                (std::abs(v.dcl_dpitch_1pdeg) > 0.0) ||
                (std::abs(v.dcd_dh_front_1pm) > 0.0) ||
                (std::abs(v.dcd_dh_rear_1pm) > 0.0) ||
                (std::abs(v.dcd_dpitch_1pdeg) > 0.0) ||
                (std::abs(v.dbal_dh_front_1pm) > 0.0) ||
                (std::abs(v.dbal_dh_rear_1pm) > 0.0) ||
                (std::abs(v.dbal_dpitch_1pdeg) > 0.0);
            p.has_dynamic_aero = p.has_suspension && has_aero_sens;
            p.mu_lat = v.mu_lat;
            p.mu_accel = v.mu_long_accel;
            p.mu_brake = v.mu_long_brake;

            p.load_sesitivity = (v.tire_model == TireModelType::SimpleG) ? 0.0 : v.load_sensitivity;
            p.drivetrain = build_drivetrain_model(v);
            p.drivetrain_efficiency = v.drivetrain_efficiency;
            p.wheel_radius_m = v.wheel_radius_m;
            p.diff_type = v.diff_type;
            p.diff_torque_bias_ratio = v.diff_torque_bias_ratio;
            p.diff_preload_Nm = v.diff_preload_Nm;
            p.energy_mode = v.energy_mode;
            p.motor_efficiency = v.motor_efficiency;
            p.bsfc_g_per_kWh = v.bsfc_g_per_kWh;
            p.fuel_density_kg_per_L = v.fuel_density_kg_per_L;
            p.battery_capacity_kWh = v.battery_capacity_kWh;
            p.initial_soc = v.initial_soc;
            p.regen_max_power_W = v.regen_max_power_W;
            p.regen_efficiency = v.regen_efficiency;
            p.regen_bias_front = v.regen_bias_front;
            p.wheel_power_W = v.max_power_W * v.drivetrain_efficiency;
            p.max_speed_mps = (v.powertrain_mode == PowertrainMode::TorqueCurve)
                ? std::min(v.max_speed_mps, p.drivetrain.redline_speed_mps)
                : v.max_speed_mps;
            p.drive_layout = v.drive_layout;
            p.tire_model = v.tire_model;
            p.max_mu_accel_bound = v.mu_long_accel;
            p.max_mu_brake_bound = v.mu_long_brake;
            if (v.tire_model == TireModelType::PacejkaCombined) {
                p.pacejka_front = build_pacejka_axle_model(v.pacejka_front, p.fz_ref_N);
                p.pacejka_rear = build_pacejka_axle_model(v.pacejka_rear, p.fz_ref_N);
                p.max_mu_accel_bound = std::max({
                    v.mu_long_accel,
                    p.pacejka_front.params.mu_long_accel,
                    p.pacejka_rear.params.mu_long_accel
                });
                p.max_mu_brake_bound = std::max({
                    v.mu_long_brake,
                    p.pacejka_front.params.mu_long_brake,
                    p.pacejka_rear.params.mu_long_brake
                });
            }
            p.tire_thermal = v.tire_thermal;


            return p;

        };

        double downforce_N(const PhysicsParams& p, double v) {
            return p.downforce_coeff * v * v;
        };

        double drag_N(const PhysicsParams& p, double v) {
            return p.drag_coeff * v * v;
        };

        double base_normal_load_N(
            const PhysicsParams& p,
            double v,
            double abs_curvature,
            double banking_rad,
            double grade_rad = 0.0
        ) {
            if (std::abs(banking_rad) <= 1e-12 && std::abs(grade_rad) <= 1e-12) {
                return p.weight_N;
            }
            const double cos_g = std::cos(grade_rad);
            const double cos_b = std::cos(banking_rad);
            const double sin_b = std::sin(banking_rad);
            return p.mass_kg * (kGravityMps2 * cos_g * cos_b + abs_curvature * v * v * sin_b);
        };

        double effective_ay_mps2(
            double curvature_1pm,
            double v,
            double banking_rad,
            double grade_rad = 0.0
        ) {
            if (std::abs(banking_rad) <= 1e-12) {
                return curvature_1pm * v * v;
            }
            const double abs_k = std::abs(curvature_1pm);
            const double cos_g = std::cos(grade_rad);
            const double cos_b = std::cos(banking_rad);
            const double sin_b = std::sin(banking_rad);
            if (abs_k <= kCurvatureEps) {
                return -kGravityMps2 * cos_g * sin_b;
            }
            const double ay_mag = abs_k * v * v * cos_b - kGravityMps2 * cos_g * sin_b;
            return (curvature_1pm >= 0.0) ? ay_mag : -ay_mag;
        };

        double grade_force_N(const PhysicsParams& p, double grade_rad) {
            if (std::abs(grade_rad) <= 1e-12) {
                return 0.0;
            }
            return p.weight_N * std::sin(grade_rad);
        };

        double engine_force_N(const PhysicsParams& p, double v) {
            if (p.drivetrain.mode != PowertrainMode::TorqueCurve && v <= kMinSpeedForPowerMps) {
                return std::numeric_limits<double>::infinity();
            }
            return evaluate_drivetrain(p.drivetrain, v).wheel_force_N;
        };

        double engine_force_in_gear_N(const PhysicsParams& p, double v, int forced_gear) {
            if (forced_gear >= 1 && p.drivetrain.mode == PowertrainMode::TorqueCurve) {
                return drivetrain_force_in_gear_N(
                    p.drivetrain,
                    static_cast<std::size_t>(forced_gear - 1),
                    v
                );
            }
            return engine_force_N(p, v);
        };

        int resolve_eval_gear(const PhysicsParams& p, double v, int forced_gear) {
            if (p.drivetrain.mode != PowertrainMode::TorqueCurve) {
                return 0;
            }
            if (forced_gear >= 1) {
                return forced_gear;
            }
            return evaluate_drivetrain(p.drivetrain, v).gear;
        };

        double effective_mu(const PhysicsParams& p, double base_mu, double fz_N) {
            if (p.tire_model == TireModelType::SimpleG || p.load_sesitivity <= 0.0) {
                return base_mu;
            }
            const double scale = std::clamp(
                1.0 - p.load_sesitivity * (fz_N - p.fz_ref_N),
                kMinMuScale,
                kMaxMuScale
            );
            return base_mu * scale;
        };

        struct RideHeightState {
            double h_front_m = 0.0;
            double h_rear_m = 0.0;
            double dh_front_m = 0.0;
            double dh_rear_m = 0.0;
            double pitch_deg = 0.0;
        };

        struct AeroEff {
            double cl = 0.0;
            double cd = 0.0;
            double balance_front = 0.0;
        };

        RideHeightState evaluate_ride_height (
            const PhysicsParams& p,
            double fz_front_N,
            double fz_rear_N
        ) {
            RideHeightState s{};
            s.h_front_m = p.ride_height_front_static_m;
            s.h_rear_m = p.ride_height_rear_static_m;

            if (p.k_heave_front_Npm > 0.0) {
                const double dz_f = (fz_front_N - p.weight_front_N) / p.k_heave_front_Npm;
                s.h_front_m = std::max(p.min_ride_height_m, p.ride_height_front_static_m - dz_f);
            }
            if (p.k_heave_rear_Npm > 0.0) {
                const double dz_r = (fz_rear_N - p.weight_rear_N) / p.k_heave_rear_Npm;
                s.h_rear_m = std::max(p.min_ride_height_m, p.ride_height_rear_static_m - dz_r);
            }

            s.dh_front_m = s.h_front_m - p.ride_height_front_static_m;
            s.dh_rear_m = s.h_rear_m - p.ride_height_rear_static_m;
            if (p.has_suspension) {
                s.pitch_deg = std::atan2(s.dh_rear_m - s.dh_front_m, p.wheelbase_m) * kRadToDeg;
            }
            return s;
        };

        AeroEff evaluate_aero_eff(const PhysicsParams& p, const RideHeightState& rh) {
            AeroEff eff{};
            const double raw_cl = p.cl + p.dcl_dh_front_1pm * rh.dh_front_m + p.dcl_dh_rear_1pm * rh.dh_rear_m + p.dcl_dpitch_1pdeg * rh.pitch_deg;

            const double raw_cd = p.cd + p.dcd_dh_front_1pm * rh.dh_front_m + p.dcd_dh_rear_1pm * rh.dh_rear_m + p.dcd_dpitch_1pdeg * rh.pitch_deg;

            const double raw_bal = p.aero_balance_front + p.dbal_dh_front_1pm * rh.dh_front_m + p.dbal_dh_rear_1pm * rh.dh_rear_m + p.dbal_dpitch_1pdeg * rh.pitch_deg;

            eff.cl = std::clamp(raw_cl, p.cl_min, p.cl_max);
            eff.cd = std::clamp(raw_cd, p.cd_min, p.cd_max);
            eff.balance_front = std::clamp(raw_bal, p.aero_balance_front_min, p.aero_balance_front_max);
            return eff;
        };

        bool clamp_axle_loads(double& fz_front, double& fz_rear, double fz_total) {
            if (fz_total <= 0.0) {
                fz_front = 0.0;
                fz_rear = 0.0;
                return true;
            }
            if (fz_front < 0.0) {
                fz_front = 0.0;
                fz_rear = std::max(0.0, fz_total);
                return true;
            }
            if (fz_rear < 0.0) {
                fz_rear = 0.0;
                fz_front = std::max(0.0, fz_total);
                return true;
            }
            return false;
        };

        WheelLoads compute_wheel_loads_impl(
            const PhysicsParams& p,
            double v,
            double ax_mps2,
            double ay_mps2,
            double fz_base_N,
            double grade_rad = 0.0
        ) {
            WheelLoads wl{};

            const double base_front_N = fz_base_N * p.front_weight_dist;
            const double base_rear_N = fz_base_N * (1.0 - p.front_weight_dist);
            const double sin_g = (std::abs(grade_rad) <= 1e-12) ? 0.0 : std::sin(grade_rad);
            const double dfz_long = (p.mass_kg * (ax_mps2 + kGravityMps2 * sin_g) * p.cg_height_m) / p.wheelbase_m;
            const double q_dyn = p.q_area * v * v;

            double df_total = downforce_N(p, v);
            double dr_total = drag_N(p, v);
            double cl_eff = p.cl;
            double cd_eff = p.cd;
            double bal_eff = p.aero_balance_front;
            double fz_front = base_front_N + df_total * bal_eff - dfz_long;
            double fz_rear = base_rear_N + df_total * (1.0 - bal_eff) + dfz_long;
            int aero_iters = 1;
            bool aero_converged = true;

            if (p.has_dynamic_aero) {
                clamp_axle_loads(fz_front, fz_rear, fz_base_N + df_total);
                aero_converged = false;
                for (int iter = 1; iter <= kMaxAeroIterations; ++iter) {
                    const RideHeightState rh_iter = evaluate_ride_height(p, fz_front, fz_rear);
                    const AeroEff ae_iter = evaluate_aero_eff(p, rh_iter);
                    const double df_iter = q_dyn * ae_iter.cl;
                    double fz_f_raw = base_front_N + df_iter * ae_iter.balance_front - dfz_long;
                    double fz_r_raw = base_rear_N + df_iter * (1.0 - ae_iter.balance_front) + dfz_long;
                    clamp_axle_loads(fz_f_raw, fz_r_raw, fz_base_N + df_iter);

                    const double err = std::max(std::abs(fz_f_raw - fz_front), std::abs(fz_r_raw - fz_rear));

                    fz_front = (1.0 - kAeroRelaxation) * fz_front + kAeroRelaxation * fz_f_raw;
                    fz_rear = (1.0 - kAeroRelaxation) * fz_rear + kAeroRelaxation * fz_r_raw;
                    aero_iters = iter;
                    if (err <= kAeroLoadTolN) {
                        aero_converged = true;
                        break;
                    }
                }

                const RideHeightState rh_final = evaluate_ride_height(p, fz_front, fz_rear);
                const AeroEff ae_final = evaluate_aero_eff(p, rh_final);
                cl_eff = ae_final.cl;
                cd_eff = ae_final.cd;
                bal_eff = ae_final.balance_front;
                df_total = q_dyn * cl_eff;
                dr_total = q_dyn * cd_eff;
                fz_front = base_front_N + df_total * bal_eff - dfz_long;
                fz_rear = base_rear_N + df_total * (1.0 - bal_eff) + dfz_long;
            }

            if (fz_base_N + df_total <= 0.0) {
                wl.rollover = true;
                wl.wheel_lift = true;
            }
            if (clamp_axle_loads(fz_front, fz_rear, fz_base_N + df_total)) {
                wl.wheel_lift = true;
            }

            const RideHeightState rh_out = evaluate_ride_height(p, fz_front, fz_rear);
            const double m_roll = p.mass_kg * ay_mps2 * p.cg_height_m;
            const double m_abs = std::abs(m_roll);
            const double sign = (m_roll >= 0.0) ? 1.0 : -1.0;

            const double m_max_front = 0.5 * fz_front * p.track_front_m;
            const double m_max_rear = 0.5 * fz_rear * p.track_rear_m;

            double m_front_abs = 0.0;
            double m_rear_abs = 0.0;

            if (m_abs > m_max_front + m_max_rear) {
                wl.rollover = true;
                wl.wheel_lift = true;
                m_front_abs = m_max_front;
                m_rear_abs = m_max_rear;
            } else {
                m_front_abs= p.lltd_front * m_abs;
                m_rear_abs = (1.0 - p.lltd_front) * m_abs;

                if (m_front_abs > m_max_front) {
                    wl.wheel_lift = true;
                    m_rear_abs += (m_front_abs - m_max_front);
                    m_front_abs = m_max_front;
                } else if (m_rear_abs > m_max_rear) {
                    wl.wheel_lift = true;
                    m_front_abs += (m_rear_abs - m_max_rear);
                    m_rear_abs = m_max_rear;
                }
            }

            const double dfz_lat_front = (sign * m_front_abs) / p.track_front_m;
            const double dfz_lat_rear = (sign * m_rear_abs) / p.track_rear_m;

            wl.fz_front_axle_N = fz_front;
            wl.fz_rear_axle_N = fz_rear;
            wl.dfz_long_N = dfz_long;
            wl.dfz_lat_front_N = dfz_lat_front;
            wl.dfz_lat_rear_N = dfz_lat_rear;
            wl.fz_fl_N = std::max(0.0, 0.5 * fz_front - dfz_lat_front);
            wl.fz_fr_N = std::max(0.0, 0.5 * fz_front + dfz_lat_front);
            wl.fz_rl_N = std::max(0.0, 0.5 * fz_rear - dfz_lat_rear);
            wl.fz_rr_N = std::max(0.0, 0.5 * fz_rear + dfz_lat_rear);
            wl.downforce_N = df_total;
            wl.drag_N = dr_total;
            wl.cl_eff = cl_eff;
            wl.cd_eff = cd_eff;
            wl.aero_balance_front_eff = bal_eff;
            wl.ride_height_front_m = rh_out.h_front_m;
            wl.ride_height_rear_m = rh_out.h_rear_m;
            wl.pitch_deg = rh_out.pitch_deg;
            wl.aero_iterations = aero_iters;
            wl.aero_converged = aero_converged;
            return wl;
        };

        struct GripPair {
            double front = 1.0;
            double rear = 1.0;
            double avg() const { return 0.5 * (front + rear); }
        };

        AxleUtilization compute_axle_lateral_utilization(
            const PhysicsParams& p,
            const WheelLoads& wl,
            double ay_mps2,
            const GripPair& grip
        ) {
            AxleUtilization rho{};

            const double fy_cap_front = (p.tire_model == TireModelType::PacejkaCombined)
                ? grip.front * pacejka_axle_peak_fy_N(p.pacejka_front, wl.fz_fl_N, wl.fz_fr_N)
                : grip.front * (
                    effective_mu(p, p.mu_lat, wl.fz_fl_N) * wl.fz_fl_N + effective_mu(p, p.mu_lat, wl.fz_fr_N) * wl.fz_fr_N
                );

            const double fy_cap_rear = (p.tire_model == TireModelType::PacejkaCombined)
                ? grip.rear * pacejka_axle_peak_fy_N(p.pacejka_rear, wl.fz_rl_N, wl.fz_rr_N)
                : grip.rear * (
                    effective_mu(p, p.mu_lat, wl.fz_rl_N) * wl.fz_rl_N + effective_mu(p, p.mu_lat, wl.fz_rr_N) * wl.fz_rr_N
                );

            const double fy_req_total = p.mass_kg * std::abs(ay_mps2);
            const double fy_req_front = fy_req_total * p.front_weight_dist;
            const double fy_req_rear = fy_req_total * (1.0 - p.front_weight_dist);

            if (fy_req_front <= 1e-12) {
                rho.front = 0.0;
            } else if (fy_cap_front <= 1e-12) {
                rho.front = std::numeric_limits<double>::infinity();
            } else {
                rho.front = fy_req_front / fy_cap_front;
            }

            if (fy_req_rear <= 1e-12) {
                rho.rear = 0.0;
            } else if (fy_cap_rear <= 1e-12) {
                rho.rear = std::numeric_limits<double>::infinity();
            } else {
                rho.rear = fy_req_rear / fy_cap_rear;
            }

            return rho;
        };

        double axle_long_cap_N(
            const PhysicsParams& p,
            double mu_base,
            double fz_left_N,
            double fz_right_N,
            double rho_y,
            double grip_scale
        ) {
            if (rho_y >= 1.0) {
                return 0.0;
            }

            const double ellipse = std::sqrt(1.0 - rho_y * rho_y);
            const double raw_cap = grip_scale * (
                effective_mu(p, mu_base, fz_left_N) * fz_left_N + effective_mu(p, mu_base, fz_right_N) * fz_right_N
            );
            return raw_cap * ellipse;
        };

        double pacejka_axle_cap_from_rho_N(
            const PacejkaAxleModel& model,
            double fz_left_N,
            double fz_right_N,
            double rho_y,
            double grip_scale,
            bool is_accel
        ) {
            if (rho_y >= 1.0) {
                return 0.0;
            }
            const double fy_peak = pacejka_axle_peak_fy_N(model, fz_left_N, fz_right_N);
            const double fy_unscaled = rho_y * fy_peak;
            return grip_scale * pacejka_axle_long_cap_N(
                model, fz_left_N, fz_right_N, fy_unscaled, is_accel
            );
        }

        double apply_diff_cap_N(
            const PhysicsParams& p,
            double cap_left_N,
            double cap_right_N
        ) {
            if (p.diff_type == DiffType::Locked) {
                return cap_left_N + cap_right_N;
            }
            const double cap_min = std::min(cap_left_N, cap_right_N);
            const double cap_max = std::max(cap_left_N, cap_right_N);
            if (p.diff_type == DiffType::Open) {
                return 2.0 * cap_min;
            }
            const double f_preload = (p.wheel_radius_m > 0.0)
                ? (p.diff_preload_Nm / p.wheel_radius_m)
                : 0.0;
            const double high_side = std::min(cap_max, p.diff_torque_bias_ratio * cap_min + f_preload);
            return cap_min + high_side;
        };

        double wheel_accel_cap_N(
            const PhysicsParams& p,
            const PacejkaAxleModel& p_model,
            double fz_N,
            double rho_y,
            double grip_scale
        ) {
            if (rho_y >= 1.0 || fz_N <= 0.0) {
                return 0.0;
            }
            if (p.tire_model == TireModelType::PacejkaCombined) {
                return pacejka_axle_cap_from_rho_N(p_model, fz_N, 0.0, rho_y, grip_scale, true);
            }
            const double ellipse = std::sqrt(1.0 - rho_y * rho_y);
            return grip_scale * effective_mu(p, p.mu_accel, fz_N) * fz_N * ellipse;
        }

        double driven_tire_accel_cap_N(
            const PhysicsParams& p,
            const WheelLoads& wl,
            const AxleUtilization& rho,
            const GripPair& grip
        ) {
            const double cap_fl = wheel_accel_cap_N(p, p.pacejka_front, wl.fz_fl_N, rho.front, grip.front);
            const double cap_fr = wheel_accel_cap_N(p, p.pacejka_front, wl.fz_fr_N, rho.front, grip.front);
            const double cap_rl = wheel_accel_cap_N(p, p.pacejka_rear, wl.fz_rl_N, rho.rear, grip.rear);
            const double cap_rr = wheel_accel_cap_N(p, p.pacejka_rear, wl.fz_rr_N, rho.rear, grip.rear);

            const double cap_front = apply_diff_cap_N(p, cap_fl, cap_fr);
            const double cap_rear = apply_diff_cap_N(p, cap_rl, cap_rr);

            if (p.drive_layout == DriveLayout::Rwd) {
                return cap_rear;
            }
            if (p.drive_layout == DriveLayout::Fwd) {
                return cap_front;
            }
            return cap_front + cap_rear;
        }

        struct BrakeCapResult {
            double total_cap_N = 0.0;
            double limit_from_front_N = 0.0;
            double limit_from_rear_N = 0.0;
            double cap_front_axle_N = 0.0;
            double cap_rear_axle_N = 0.0;
            bool front_limited = false;
        };

        BrakeCapResult compute_brake_cap(
            const PhysicsParams& p,
            const WheelLoads& wl,
            const AxleUtilization& rho,
            const GripPair& grip
        ) {
            const bool is_pacejka = (p.tire_model == TireModelType::PacejkaCombined);
            const double cap_front = is_pacejka
                ? pacejka_axle_cap_from_rho_N(p.pacejka_front, wl.fz_fl_N, wl.fz_fr_N, rho.front, grip.front, false)
                : axle_long_cap_N(p, p.mu_brake, wl.fz_fl_N, wl.fz_fr_N, rho.front, grip.front);
            const double cap_rear = is_pacejka
                ? pacejka_axle_cap_from_rho_N(p.pacejka_rear, wl.fz_rl_N, wl.fz_rr_N, rho.rear, grip.rear, false)
                : axle_long_cap_N(p, p.mu_brake, wl.fz_rl_N, wl.fz_rr_N, rho.rear, grip.rear);

            BrakeCapResult out{};
            out.cap_front_axle_N = cap_front;
            out.cap_rear_axle_N = cap_rear;
            out.limit_from_front_N = cap_front / p.brake_bias_front;
            out.limit_from_rear_N = cap_rear / (1.0 - p.brake_bias_front);
            out.total_cap_N = std::min(out.limit_from_front_N, out.limit_from_rear_N);
            out.front_limited = (out.limit_from_front_N <= out.limit_from_rear_N);
            return out;
        }

        double bias_limited_brake_cap_N(
            const PhysicsParams& p,
            const WheelLoads& wl,
            const AxleUtilization& rho,
            const GripPair& grip
        ) {
            return compute_brake_cap(p, wl, rho, grip).total_cap_N;
        };



        double pm_lateral_utilization(
            const PhysicsParams& p,
            double v,
            double abs_curvature,
            double grip_scale,
            double banking_rad,
            double grade_rad
        ) {

            const double f_z = base_normal_load_N(p, v, abs_curvature, banking_rad, grade_rad) + downforce_N(p, v);
            const double f_y_max = grip_scale * p.mu_lat * f_z;
            if (f_y_max <= 1e-12) {
                return std::numeric_limits<double>::infinity();
            }
            const double ay_eff = effective_ay_mps2(abs_curvature, v, banking_rad);
            const double f_y_req = p.mass_kg * std::abs(ay_eff);
            return f_y_req / f_y_max;
        };

        double pm_tire_accel_limit_N (
            const PhysicsParams& p,
            double v,
            double abs_curvature,
            double grip_scale,
            double banking_rad,
            double grade_rad
        ) {
            const double rho_y = pm_lateral_utilization(p, v, abs_curvature, grip_scale, banking_rad, grade_rad);
            if (rho_y >= 1.0) {
                return 0.0;
            }
            const double f_z = std::max(0.0, base_normal_load_N(p, v, abs_curvature, banking_rad) + downforce_N(p, v));
            return grip_scale * p.mu_accel * f_z * std::sqrt(1.0 - rho_y * rho_y);
        };

        double pm_tire_brake_limit_N(
            const PhysicsParams& p,
            double v,
            double abs_curvature,
            double grip_scale,
            double banking_rad,
            double grade_rad
        ) {
            const double rho_y = pm_lateral_utilization(p, v, abs_curvature, grip_scale, banking_rad, grade_rad);
            if (rho_y >= 1.0) {
                return 0.0;
            }
            const double f_z = std::max(0.0, base_normal_load_N(p, v, abs_curvature, banking_rad) + downforce_N(p, v));
            return grip_scale * p.mu_brake * f_z * std::sqrt(1.0 - rho_y * rho_y);
        };

        double pm_max_drive_force_N(
              const PhysicsParams& p,
            double v,
            double abs_curvature,
            double grip_scale,
            double banking_rad,
            double grade_rad,
            int forced_gear = 0
        ) {
            return std::min(
                engine_force_in_gear_N(p, v, forced_gear),
                pm_tire_accel_limit_N(p, v, abs_curvature, grip_scale, banking_rad, grade_rad)
            );
        };

        bool pm_can_sustain_speed (
            const PhysicsParams& p,
            double v,
            double abs_curvature,
            double grip_scale,
            double banking_rad,
            double grade_rad
        ) {
            if (pm_lateral_utilization(p, v, abs_curvature, grip_scale, banking_rad, grade_rad) > 1.0) {
                return false;
            }
            const double f_z = std::max(0.0, base_normal_load_N(p, v, abs_curvature, banking_rad, grade_rad) + downforce_N(p, v));
            const double f_resist = drag_N(p, v) + p.c_rr * f_z + grade_force_N(p, grade_rad);
            const double f_drive = pm_max_drive_force_N(p, v, abs_curvature, grip_scale, banking_rad, grade_rad);
            return f_drive >= f_resist;
        };

        double pm_pure_lateral_limit(
            const PhysicsParams& p,
            double abs_curvature,
            double grip_scale,
            double banking_rad,
            double grade_rad
        ) {
            if (abs_curvature <= kCurvatureEps) {
                return p.max_speed_mps;
            }
            const double mu_eff = grip_scale * p.mu_lat;
            const double cos_g = std::cos(grade_rad);
            if (std::abs(banking_rad) <= 1e-12) {
                const double denom = p.mass_kg * abs_curvature - mu_eff * p.downforce_coeff;
                if (denom <= 0.0) {
                    return p.max_speed_mps;
                }
                const double v_sq = (mu_eff * p.weight_N * cos_g) / denom;
                return std::min(p.max_speed_mps, std::sqrt(std::max(0.0, v_sq)));
            }
            const double cos_b = std::cos(banking_rad);
            const double sin_b = std::sin(banking_rad);
            const double num = p.weight_N * cos_g * (mu_eff * cos_b + sin_b);
            if (num <= 0.0) {
                return 0.0;
            }
            const double denom = p.mass_kg * abs_curvature * (cos_b - mu_eff * sin_b) - mu_eff * p.downforce_coeff;
            if (denom <= 0.0) {
                return p.max_speed_mps;
            }
            const double v_sq = num / denom;
            return std::min(p.max_speed_mps, std::sqrt(std::max(0.0, v_sq)));
        };

       double pm_compute_apex_speed(
            const PhysicsParams& p,
            double abs_curvature,
            double grip_scale,
            double banking_rad,
            double grade_rad
        ) {
            const double hi_init = pm_pure_lateral_limit(p, abs_curvature, grip_scale, banking_rad, grade_rad);
            if (pm_can_sustain_speed(p, hi_init, abs_curvature, grip_scale, banking_rad, grade_rad)) {
                return hi_init;
            }

            double lo = 0.0;
            double hi = hi_init;
            for (int iter = 0; iter < kApexBisectionIterations; ++iter) {
                const double mid = 0.5 * (lo + hi);
                if (pm_can_sustain_speed(p, mid, abs_curvature, grip_scale, banking_rad, grade_rad)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            return lo;
        }

        double pm_forward_accel_mps2(
            const PhysicsParams& p,
            double v,
            double abs_curvature,
            double grip_scale,
            double banking_rad,
            double grade_rad,
            int forced_gear = 0
        ) {
            const int eval_gear = resolve_eval_gear(p, v, forced_gear);
            const double m_eff = effective_mass_kg(p.mass_kg, p.drivetrain, eval_gear, true);
            const double f_z = std::max(0.0, base_normal_load_N(p, v, abs_curvature, banking_rad, grade_rad) + downforce_N(p, v));
            const double f_resist = drag_N(p, v) + p.c_rr * f_z + grade_force_N(p, grade_rad);
            const double f_eng = engine_force_in_gear_N(p, v, forced_gear);
            const double f_tire = pm_tire_accel_limit_N(p, v, abs_curvature, grip_scale, banking_rad, grade_rad);
            const double a_eng = (f_eng - f_resist) / m_eff;
            const double a_tire = (f_tire - f_resist) / p.mass_kg;
            return std::min(a_eng, a_tire);
        };

        double pm_coast_accel_mps2(
            const PhysicsParams& p,
            double v,
            double abs_curvature,
            double grip_scale,
            double banking_rad,
            double grade_rad
        ) {
            (void)grip_scale;
            const double m_eff_coast = effective_mass_kg(p.mass_kg, p.drivetrain, 0, false);
            const double f_z = std::max(0.0, base_normal_load_N(p, v, abs_curvature, banking_rad, grade_rad) + downforce_N(p, v));
            const double f_resist = drag_N(p, v) + p.c_rr * f_z + grade_force_N(p, grade_rad);
            return -f_resist / m_eff_coast;
        };

        double pm_backward_decel_mps2(
            const PhysicsParams& p,
            double v,
            double abs_curvature,
            double grip_scale,
            double banking_rad,
            double grade_rad
        ) {
            const double f_brake = pm_tire_brake_limit_N(p, v, abs_curvature, grip_scale, banking_rad, grade_rad);
            const double f_z = std::max(0.0, base_normal_load_N(p, v, abs_curvature, banking_rad, grade_rad) + downforce_N(p, v));
            const double f_resist = drag_N(p, v) + p.c_rr * f_z + grade_force_N(p, grade_rad);
            return std::max(0.0, (f_brake + f_resist) / p.mass_kg);
        };

        bool lt_can_sustain_speed(
            const PhysicsParams& p,
            double v,
            double abs_curvature,
            const GripPair& grip,
            double banking_rad,
            double grade_rad
        ) {
            const double ay = effective_ay_mps2(abs_curvature, v, banking_rad, grade_rad);
            const double fz_base = base_normal_load_N(p, v, abs_curvature, banking_rad, grade_rad);
            const WheelLoads wl = compute_wheel_loads_impl(p, v, 0.0, ay, fz_base, grade_rad);
            if (wl.rollover) {
                return false;
            }

            const AxleUtilization rho = compute_axle_lateral_utilization(p, wl, ay, grip);
            if (rho.front > 1.0 || rho.rear > 1.0) {
                return false;
            }

            const double f_resist = wl.drag_N + p.c_rr * std::max(0.0, fz_base + wl.downforce_N + grade_force_N(p, grade_rad));
            const double f_drive_tire = driven_tire_accel_cap_N(p, wl, rho, grip);
            const double f_drive = std::min(engine_force_N(p, v), f_drive_tire);
            return f_drive >= f_resist;
        };

        double lt_compute_apex_speed(
            const PhysicsParams& p,
            double abs_curvature,
            const GripPair& grip,
            double banking_rad,
            double grade_rad
        ) {
            if (lt_can_sustain_speed(p, p.max_speed_mps, abs_curvature, grip, banking_rad, grade_rad)) {
                return p.max_speed_mps;
            }

            double lo = 0.0;
            double hi = p.max_speed_mps;
            for (int iter = 0; iter < kApexBisectionIterations; ++iter) {
                const double mid = 0.5 * (lo + hi);
                if (lt_can_sustain_speed(p, mid, abs_curvature, grip, banking_rad, grade_rad)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            return lo;
        };

        bool lt_can_achieve_accel(
            const PhysicsParams& p,
            double v,
            double abs_curvature,
            const GripPair& grip,
            double banking_rad,
            double ax_mps2,
            double grade_rad,
            int forced_gear = 0
        ) {
            const double ay = effective_ay_mps2(abs_curvature, v, banking_rad, grade_rad);
            const double fz_base = base_normal_load_N(p, v, abs_curvature, banking_rad, grade_rad);
            const WheelLoads wl = compute_wheel_loads_impl(p, v, ax_mps2, ay, fz_base, grade_rad);
            if (wl.rollover) {
                return false;
            }

            const AxleUtilization rho = compute_axle_lateral_utilization(p, wl, ay, grip);
            if (rho.front > 1.0 || rho.rear > 1.0) {
                return false;
            }

            const int eval_gear = resolve_eval_gear(p, v, forced_gear);
            const double m_eff = effective_mass_kg(p.mass_kg, p.drivetrain, eval_gear, true);
            const double f_resist = wl.drag_N + p.c_rr * std::max(0.0, fz_base + wl.downforce_N + grade_force_N(p, grade_rad));
            const double f_eng_req = m_eff * ax_mps2 + f_resist;
            if (f_eng_req > engine_force_in_gear_N(p, v, forced_gear)) {
                return false;
            }

            const double f_tire_req = p.mass_kg * ax_mps2 + f_resist;
            const double f_tire_cap = driven_tire_accel_cap_N(p, wl, rho, grip);
            return f_tire_req <= f_tire_cap;
        };

        double lt_forward_accel_mps2(
            const PhysicsParams& p,
            double v,
            double abs_curvature,
            const GripPair& grip,
            double banking_rad,
            double grade_rad,
            int forced_gear = 0
        ) {
            if (!lt_can_achieve_accel(p, v, abs_curvature, grip, banking_rad, 0.0, forced_gear, grade_rad)) {
                return 0.0;
            }

            const int eval_gear = resolve_eval_gear(p, v, forced_gear);
            const double m_eff = effective_mass_kg(p.mass_kg, p.drivetrain, eval_gear, true);
            const double q_dyn = p.q_area * v * v;
            const double fz_base_pos = std::max(0.0, base_normal_load_N(p, v, abs_curvature, banking_rad, grade_rad));
            const double df_min = p.has_dynamic_aero ? (q_dyn * p.cl_min) : downforce_N(p, v);
            const double df_max = p.has_dynamic_aero ? (q_dyn * p.cl_max) : df_min;
            const double dr_min = p.has_dynamic_aero ? (q_dyn * p.cd_min) : drag_N(p, v);
            const double f_resist_min = dr_min + p.c_rr * (fz_base_pos + df_min) + grade_force_N(p, grade_rad);
            const double max_grip = std::max(grip.front, grip.rear);
            const double f_tire_bound = kMaxMuScale * max_grip * p.max_mu_accel_bound * (fz_base_pos + df_max);
            const double f_eng = engine_force_in_gear_N(p, v, forced_gear);
            const double hi_eng = std::max(0.0, (f_eng - f_resist_min) / m_eff);
            const double hi_tire = std::max(0.0, (f_tire_bound - f_resist_min) / p.mass_kg); 
            const double hi_init = std::min(hi_eng, hi_tire);

            if (hi_init <= 0.0) {
                return 0.0;
            }
            if (lt_can_achieve_accel(p, v, abs_curvature, grip, banking_rad, hi_init, forced_gear, grade_rad)) {
                return hi_init;
            }

            double lo = 0.0;
            double hi = hi_init;
            for (int iter = 0; iter < kAccelBisectionIterations; ++iter) {
                const double mid = 0.5 * (lo + hi);
                if (lt_can_achieve_accel(p, v, abs_curvature, grip, banking_rad, mid, forced_gear, grade_rad)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            return lo;
        };

        double lt_coast_accel_mps2(
            const PhysicsParams& p,
            double v,
            double abs_curvature,
            const GripPair& grip,
            double banking_rad,
            double grade_rad
        ) {
            (void)grip;
            const double m_eff_coast = effective_mass_kg(p.mass_kg, p.drivetrain, 0, false);
            const double ay = effective_ay_mps2(abs_curvature, v, banking_rad, grade_rad);
            const double fz_base = base_normal_load_N(p, v, abs_curvature, banking_rad, grade_rad);
            const double f_grade = grade_force_N(p, grade_rad);
            double ax = 0.0;
            for (int iter = 0; iter < 2; ++iter) {
                const WheelLoads wl = compute_wheel_loads_impl(p, v, ax, ay, fz_base, grade_rad);
                const double f_resist = wl.drag_N + p.c_rr * std::max(0.0, fz_base + wl.downforce_N) + f_grade;
                ax = -f_resist / m_eff_coast;
            }
            return ax;
        };

        bool lt_can_achieve_decel(
            const PhysicsParams& p,
            double v,
            double abs_curvature,
            const GripPair& grip,
            double banking_rad,
            double decel_mps2,
            double grade_rad
        ) {
            const double ay = effective_ay_mps2(abs_curvature, v, banking_rad, grade_rad);
            const double fz_base = base_normal_load_N(p, v, abs_curvature, banking_rad, grade_rad);
            const WheelLoads wl = compute_wheel_loads_impl(p, v, -decel_mps2, ay, fz_base, grade_rad);
            if (wl.rollover) {
                return false;
            }

            const AxleUtilization rho = compute_axle_lateral_utilization(p, wl, ay, grip);
            if (rho.front > 1.0 || rho.rear > 1.0) {
                return false;
            }

            const double f_resist = wl.drag_N + p.c_rr * std::max(0.0, fz_base + wl.downforce_N) + grade_force_N(p, grade_rad);
            const double f_brake_req = p.mass_kg * decel_mps2 - f_resist;
            if (f_brake_req <= 0.0) {
                return true;
            }

            const double f_brake_cap = bias_limited_brake_cap_N(p, wl, rho, grip);
            return f_brake_req <= f_brake_cap;
        };

        double lt_backward_decel_mps2(
            const PhysicsParams& p,
            double v,
            double abs_curvature,
            const GripPair& grip,
            double banking_rad,
            double grade_rad
        ) {
            if (!lt_can_achieve_decel(p, v, abs_curvature, grip, banking_rad, 0.0, grade_rad)) {
                return 0.0;
            }

            const double q_dyn = p.q_area * v * v;
            const double fz_base_pos = std::max(0.0, base_normal_load_N(p, v, abs_curvature, banking_rad, grade_rad));
            const double df_max = p.has_dynamic_aero ? (q_dyn * p.cl_max) : downforce_N(p, v);
            const double dr_max = p.has_dynamic_aero ? (q_dyn * p.cd_max) : drag_N(p, v);
            const double fz_max = fz_base_pos + df_max;
            const double f_resist_max = dr_max + p.c_rr * fz_max + grade_force_N(p, grade_rad);
            const double max_grip = std::max(grip.front, grip.rear);
            const double f_brake_bound = kMaxMuScale * max_grip * p.max_mu_brake_bound * fz_max;
            const double hi_init = std::max(0.0, (f_brake_bound + f_resist_max) / p.mass_kg);

            if (lt_can_achieve_decel(p, v, abs_curvature, grip, banking_rad, hi_init, grade_rad)) {
                return hi_init;
            }

            double lo = 0.0;
            double hi = hi_init;
            for (int iter = 0; iter < kAccelBisectionIterations; ++iter) {
                const double mid = 0.5 * (lo + hi);
                if (lt_can_achieve_decel(p, v, abs_curvature, grip, banking_rad, mid, grade_rad)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            return lo;
        };

        template <typename AccelFn>
        double step_forward_midpoint(
            const TrackPoint& pt,
            const GripPair& grip,
            double v_curr,
            double v_cap_curr,
            double v_cap_next,
            const AccelFn& accel_fn,
            int forced_gear = 0

        ) {
            const double abs_k = std::abs(pt.curvature_1pm);
            const double a1 = accel_fn(v_curr, abs_k, grip, pt.banking_rad, pt.grade_rad, forced_gear);
            const double v_pred = std::min(
                v_cap_curr,
                std::sqrt(std::max(0.0, v_curr * v_curr + 2.0 * a1 * pt.ds_m))
            );
            const double v_mid = 0.5 * (v_curr + v_pred);
            const double a_mid = accel_fn(v_mid, abs_k, grip, pt.banking_rad, pt.grade_rad, forced_gear);
            const double v_cand = std::sqrt(std::max(0.0, v_curr * v_curr + 2.0 * a_mid * pt.ds_m));
            return std::min({v_cap_curr, v_cap_next, v_cand});
        };

        template <typename DecelFn>
        double step_backward_midpoint (
            const TrackPoint& pt,
            const GripPair& grip,
            double v_exit,
            double v_cap_curr,
            const DecelFn& decel_fn
        ) {
            if (v_exit >= v_cap_curr) {
                return v_cap_curr;
            }
            const double abs_k = std::abs(pt.curvature_1pm);
            const double d1 = decel_fn(v_exit, abs_k, grip, pt.banking_rad, pt.grade_rad);
            const double v_pred = std::min(
                v_cap_curr,
                std::sqrt(v_exit * v_exit + 2.0 * d1 * pt.ds_m)
            );
            const double v_mid = 0.5 * (v_exit + v_pred);
            const double d_mid = decel_fn(v_mid, abs_k, grip, pt.banking_rad, pt.grade_rad);
            const double v_entry = std::sqrt(v_exit * v_exit + 2.0 * d_mid * pt.ds_m);
            return std::min(v_cap_curr, v_entry);
        };
    }

    SimulationResult run_solver_once(
        const VehicleConfig& vehicle,
        const TrackConfig& track,
        const TrackGeometry& geometry,
        SolverModel model,
        const std::vector<double>& therm_front,
        const std::vector<double>& therm_rear
    ) {
        const std::size_t n = geometry.points.size();
        if (n < 2) {
            throw std::runtime_error("La pista discretizada requiere al menos 2 puntos para simular.");
        }

        const PhysicsParams p =  build_params(vehicle, track);
        const bool use_lt = (model == SolverModel::LoadTransfer);

        auto apex_fn = [&](double abs_k, const GripPair& grip, double banking_rad, double grade_rad) -> double {
            if (use_lt) {
                return lt_compute_apex_speed(p, abs_k, grip, banking_rad, grade_rad);
            }
            return pm_compute_apex_speed(p, abs_k, grip.avg(), banking_rad, grade_rad);
        };
        auto accel_fn = [&](double v, double abs_k, const GripPair& grip, double banking_rad, double grade_rad, int forced_gear) -> double {
            if (use_lt) {
                return lt_forward_accel_mps2(p, v, abs_k, grip, banking_rad, grade_rad, forced_gear);
            }
            return pm_forward_accel_mps2(p, v, abs_k, grip.avg(), banking_rad, grade_rad, forced_gear);
        };
        auto coast_fn = [&](double v, double abs_k, const GripPair& grip, double banking_rad, double grade_rad) -> double {
            if (use_lt) {
                return lt_coast_accel_mps2(p, v, abs_k, grip, banking_rad, grade_rad);
            }
            return pm_coast_accel_mps2(p, v, abs_k, grip.avg(), banking_rad, grade_rad);
        };
        auto decel_fn = [&](double v, double abs_k, const GripPair& grip, double banking_rad, double grade_rad) {
            if (use_lt) {
                return lt_backward_decel_mps2(p, v, abs_k, grip, banking_rad, grade_rad);
            }
            return pm_backward_decel_mps2(p, v, abs_k, grip.avg(), banking_rad, grade_rad);
        };

        auto node_grip = [&](std::size_t idx) -> GripPair {
            const double base = geometry.points[idx].grip_scale;
            return GripPair{base * therm_front[idx], base * therm_rear[idx]};
        };

        std::vector<double> v_apex(n, 0.0);
        std::size_t start_idx = 0;
        for (std::size_t i = 0; i < n; ++i) {
            const TrackPoint& pt = geometry.points[i];
            v_apex[i] = apex_fn(std::abs(pt.curvature_1pm), node_grip(i), pt.banking_rad, pt.grade_rad);
            if (v_apex[i] < v_apex[start_idx]) {
                start_idx = i;
            }
        };

        const bool use_shift_latch = (p.drivetrain.mode == PowertrainMode::TorqueCurve && p.drivetrain.shift_time_s > 0.0);
        std::vector<double> v_fwd = v_apex;
        std::vector<bool> node_shifting(n, false);
        std::vector<bool> node_shift_start(n, false);
        std::vector<double> node_shift_time_s(n, 0.0);
        std::vector<int> node_gear(n, 0);

        auto advance_forward_node = [&](
            std::size_t curr,
            double v_curr,
            double v_cap_curr,
            double v_cap_next,
            int& committed_gear,
            double& upshift_lock_speed_mps,
            double& shift_remaining_s
        ) -> double {
            const TrackPoint& pt = geometry.points[curr];
            const GripPair g_curr = node_grip(curr);
            const double abs_k = std::abs(pt.curvature_1pm);

            if (!use_shift_latch) {
                node_shifting[curr] = false;
                node_shift_start[curr] = false;
                node_shift_time_s[curr] = 0.0;
                node_gear[curr] = 0;
                return step_forward_midpoint(pt, g_curr, v_curr, v_cap_curr, v_cap_next, accel_fn, 0);
            }

            const DrivetrainEval raw_eval = evaluate_drivetrain(p.drivetrain, v_curr);
            if (committed_gear <= 0) {
                committed_gear = raw_eval.gear;
            }

            if (shift_remaining_s <= 0.0) {
                if (raw_eval.gear > committed_gear && v_cap_next > v_curr + 1e-3) {
                    committed_gear = raw_eval.gear;
                    upshift_lock_speed_mps = v_curr;
                    shift_remaining_s = p.drivetrain.shift_time_s;
                    node_shift_start[curr] = true;
                } else if (raw_eval.gear < committed_gear && v_curr < 0.92 * upshift_lock_speed_mps) {
                    committed_gear = raw_eval.gear;
                    upshift_lock_speed_mps = 0.0;
                }
            }

            node_gear[curr] = committed_gear;

            if (shift_remaining_s <= 0.0) {
                node_shifting[curr] = false;
                node_shift_time_s[curr] = 0.0;
                return step_forward_midpoint(pt, g_curr, v_curr, v_cap_curr, v_cap_next, accel_fn, committed_gear);
            }

            const double a1 = coast_fn(v_curr, abs_k, g_curr, pt.banking_rad, pt.grade_rad);
            const double v_pred = std::sqrt(std::max(0.0, v_curr * v_curr + 2.0 * a1 * pt.ds_m));
            const double v_mid = 0.5 * (v_curr + v_pred);
            const double a_mid = coast_fn(v_mid, abs_k, g_curr, pt.banking_rad, pt.grade_rad);
            const double v_coast_end = std::min({
                v_cap_curr,
                v_cap_next,
                std::sqrt(std::max(0.0, v_curr * v_curr + 2.0 * a_mid * pt.ds_m))
            });
            const double v_sum = v_curr + v_coast_end;
            if (v_sum <= 1e-9) {
                shift_remaining_s = 0.0;
                node_shifting[curr] = false;
                node_shift_time_s[curr] = 0.0;
                return v_coast_end;
            }

            const double dt_full = (2.0 * pt.ds_m) / v_sum;
            if (dt_full <= shift_remaining_s) {
                shift_remaining_s -= dt_full;
                node_shifting[curr] = true;
                node_shift_time_s[curr] = dt_full;
                return v_coast_end;
            }

            const double t_cut = shift_remaining_s;
            const double d_cut = std::clamp(
                v_curr * t_cut + 0.5 * a_mid * t_cut * t_cut,
                0.0,
                pt.ds_m
            );
            const double v_after_cut = std::sqrt(std::max(0.0, v_curr * v_curr + 2.0 * a_mid * d_cut));
            shift_remaining_s = 0.0;
            node_shift_time_s[curr] = t_cut;
            node_shifting[curr] = (d_cut >= 0.5 * pt.ds_m);

            TrackPoint sub_pt = pt;
            sub_pt.ds_m = pt.ds_m - d_cut;
            if (sub_pt.ds_m <= 1e-9) {
                return std::min({v_cap_curr, v_cap_next, v_after_cut});
            }
            return step_forward_midpoint(sub_pt, g_curr, v_after_cut, v_cap_curr, v_cap_next, accel_fn, committed_gear);
        };

        if (track.closed_loop) {
            for (int pass = 0; pass < kMaxClosedLoopPasses; ++pass) {
                bool changed = false;
                std::fill(node_shifting.begin(), node_shifting.end(), false);
                std::fill(node_shift_start.begin(), node_shift_start.end(), false);
                std::fill(node_shift_time_s.begin(), node_shift_time_s.end(), 0.0);
                int committed_gear = use_shift_latch ? evaluate_drivetrain(p.drivetrain, v_fwd[start_idx]).gear : 0;
                double upshift_lock_speed_mps = 0.0;
                double shift_remaining_s = 0.0;

                for (std::size_t step = 0; step < n; ++step) {
                    const std::size_t curr = (start_idx + step) % n;
                    const std::size_t next = (curr + 1) % n;
                    const double v_next = advance_forward_node(
                        curr,
                        v_fwd[curr],
                        v_apex[curr],
                        v_apex[next],
                        committed_gear,
                        upshift_lock_speed_mps,
                        shift_remaining_s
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
            int committed_gear = use_shift_latch ? evaluate_drivetrain(p.drivetrain, 0.0).gear : 0;
            double upshift_lock_speed_mps = 0.0;
            double shift_remaining_s = 0.0;
            for (std::size_t i = 0; i + 1 < n; ++i) {
                v_fwd[i + 1] = advance_forward_node(
                    i,
                    v_fwd[i],
                    v_apex[i],
                    v_apex[i + 1],
                    committed_gear,
                    upshift_lock_speed_mps,
                    shift_remaining_s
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
                        geometry.points[curr],
                        node_grip(curr),
                        v_bwd[next],
                        v_fwd[curr],
                        decel_fn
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
                    geometry.points[curr],
                    node_grip(curr),
                    v_bwd[i],
                    v_fwd[curr],
                    decel_fn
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
        double understeer_dist_m = 0.0;
        double oversteer_dist_m = 0.0;
        double top_speed_dist_m = 0.0;
        double cumulative_energy_kWh = 0.0;
        double cumulative_fuel_L = 0.0;
        double cumulative_regen_kWh = 0.0;
        double cumulative_regen_front_kWh = 0.0;
        double cumulative_regen_rear_kWh = 0.0;
        double front_brake_limit_dist_m = 0.0;
        double rear_brake_limit_dist_m = 0.0;
        const bool track_soc = (p.energy_mode == EnergyMode::Electric && p.battery_capacity_kWh > 0.0);
        double current_soc = track_soc ? p.initial_soc : 0.0;
        double min_soc = current_soc;
        


        SimulationSummary summary{};
        summary.solver_model = use_lt ? "load_transfer_3pass" : "point_mass_3pass";
        summary.min_speed_mps = std::numeric_limits<double>::infinity();
        summary.max_speed_mps = 0.0;
        summary.min_wheel_load_N = std::numeric_limits<double>::infinity();
        summary.max_wheel_load_N = 0.0;

        double curr_temp_front_C = p.tire_thermal.enabled ? p.tire_thermal.initial_temp_front_C : p.tire_thermal.ambient_temp_C;
        double curr_temp_rear_C = p.tire_thermal.enabled ? p.tire_thermal.initial_temp_rear_C : p.tire_thermal.ambient_temp_C;
        double peak_temp_front_C = curr_temp_front_C;
        double peak_temp_rear_C = curr_temp_rear_C;
        double temp_front_dist_sum = 0.0;
        double temp_rear_dist_sum = 0.0;



        for (std::size_t i = 0; i < n; ++i) {
            const TrackPoint& pt = geometry.points[i];
            const GripPair g_pair = node_grip(i);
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

            const double ay_mps2 = effective_ay_mps2(pt.curvature_1pm, v, pt.banking_rad, pt.grade_rad);
            const double fz_base = base_normal_load_N(p, v, abs_k, pt.banking_rad, pt.grade_rad);

            WheelLoads wl {};
            AxleUtilization rho {};
            double df_N = 0.0;
            double dr_N = 0.0;
            if (use_lt) {
                wl = compute_wheel_loads_impl(p, v, ax_mps2, ay_mps2, fz_base, pt.grade_rad);
                df_N = wl.downforce_N;
                dr_N = wl.drag_N;
                rho = compute_axle_lateral_utilization(p, wl, ay_mps2, g_pair);
            } else {
                df_N = downforce_N(p, v);
                dr_N = drag_N(p, v);
                const double fz_base_pos = std::max(0.0, fz_base);
                const double fz_front = fz_base_pos * p.front_weight_dist + df_N * p.aero_balance_front;
                const double fz_rear = fz_base_pos * (1.0 - p.front_weight_dist) + df_N * (1.0 - p.aero_balance_front);
                wl.fz_front_axle_N = fz_front;
                wl.fz_rear_axle_N = fz_rear;
                wl.fz_fl_N = 0.5 * fz_front;
                wl.fz_fr_N = 0.5 * fz_front;
                wl.fz_rl_N = 0.5 * fz_rear;
                wl.fz_rr_N = 0.5 * fz_rear;
                wl.downforce_N = df_N;
                wl.drag_N = dr_N;
                wl.cl_eff = p.cl;
                wl.cd_eff = p.cd;
                wl.aero_balance_front_eff = p.aero_balance_front;
                wl.ride_height_front_m = p.ride_height_front_static_m;
                wl.ride_height_rear_m = p.ride_height_rear_static_m;
                wl.pitch_deg = 0.0;
                wl.aero_iterations = 0;
                wl.aero_converged = true;
                const double rho_pm = pm_lateral_utilization(p, v, abs_k, g_pair.avg(), pt.banking_rad, pt.grade_rad);
                rho.front = rho_pm;
                rho.rear = rho_pm;
            }

            const double fz_N = std::max(0.0, fz_base + df_N);
            const double rr_N = p.c_rr * fz_N;
            const double fx_tire_N = p.mass_kg * ax_mps2 + dr_N + rr_N + grade_force_N(p, pt.grade_rad);

            double throttle = 0.0;
            double brake = 0.0;
            std::string phase = "accelerating";

            const bool not_braking_override = (v_bwd[i] >= v_fwd[i] - 1e-6);
            const bool is_shifting = use_shift_latch && not_braking_override && node_shifting[i];
            if (use_shift_latch && not_braking_override) {
                    if (node_shift_start[i]) {
                        ++summary.shift_events;
                    }
                    summary.total_shift_time_s += node_shift_time_s[i];
            }
            BrakeCapResult node_brake_cap{};
            bool has_node_brake_cap = false;

            if (is_shifting) {
                throttle = 0.0;
                brake = 0.0;
                phase = "shifting";
            } else if (fx_tire_N < -1.0) {
                double max_brake_N = 0.0;
                if (use_lt) {
                    node_brake_cap = compute_brake_cap(p, wl, rho, g_pair);
                    has_node_brake_cap = true;
                    max_brake_N = node_brake_cap.total_cap_N;
                } else {
                    max_brake_N = pm_tire_brake_limit_N(p, v, abs_k, g_pair.avg(), pt.banking_rad, pt.grade_rad);
                }
                brake = (max_brake_N > 1e-6)
                    ? std::clamp(-fx_tire_N / max_brake_N, 0.0, 1.0)
                    : 1.0;
                phase = "braking";
            } else {
                const int active_gear = (use_shift_latch && not_braking_override) ? node_gear[i] : 0;
                const double max_accel_N = use_lt
                    ? std::min(engine_force_in_gear_N(p, v, active_gear), driven_tire_accel_cap_N(p, wl, rho, g_pair))
                    : pm_max_drive_force_N(p, v, abs_k, g_pair.avg(), pt.banking_rad, pt.grade_rad, active_gear);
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
            sample.banking_deg = pt.banking_rad * kRadToDeg;    
            sample.grade_deg = pt.grade_rad * kRadToDeg;
            sample.elevation_m = pt.elevation_m;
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
            sample.fz_fl_N = wl.fz_fl_N;
            sample.fz_fr_N = wl.fz_fr_N;
            sample.fz_rl_N = wl.fz_rl_N;
            sample.fz_rr_N = wl.fz_rr_N;
            sample.dfz_long_N = wl.dfz_long_N;
            sample.dfz_lat_front_N = wl.dfz_lat_front_N;
            sample.dfz_lat_rear_N = wl.dfz_lat_rear_N;
            sample.rho_y_front = std::isfinite(rho.front) ? rho.front : 1.0;
            sample.rho_y_rear = std::isfinite(rho.rear) ? rho.rear : 1.0;
            sample.wheel_lift = wl.wheel_lift;
            sample.ride_height_front_m = wl.ride_height_front_m;
            sample.ride_height_rear_m = wl.ride_height_rear_m;
            sample.pitch_deg = wl.pitch_deg;
            sample.cl_eff = wl.cl_eff;
            sample.cd_eff = wl.cd_eff;
            sample.aero_balance_front_eff = wl.aero_balance_front_eff;
            sample.aero_iterations = wl.aero_iterations;
            sample.aero_converged = wl.aero_converged;
            if (use_lt && p.tire_model == TireModelType::PacejkaCombined) {
                double fx_front_N = 0.0;
                double fx_rear_N = 0.0;
                if (fx_tire_N < -1.0) {
                    fx_front_N = fx_tire_N * p.brake_bias_front;
                    fx_rear_N = fx_tire_N * (1.0 - p.brake_bias_front);
                } else if (p.drive_layout == DriveLayout::Rwd) {
                    fx_rear_N = fx_tire_N;
                } else if (p.drive_layout == DriveLayout::Fwd) {
                    fx_front_N = fx_tire_N;
                } else {
                    const double cap_f = pacejka_axle_cap_from_rho_N(
                        p.pacejka_front, wl.fz_fl_N, wl.fz_fr_N, rho.front, g_pair.front, true
                    );
                    const double cap_r = pacejka_axle_cap_from_rho_N(
                        p.pacejka_rear, wl.fz_rl_N, wl.fz_rr_N, rho.rear, g_pair.rear, true
                    );

                    const double cap_sum = cap_f + cap_r;
                    const double front_split = (cap_sum > 1e-6) ? (cap_f / cap_sum) : 0.5;
                    fx_front_N = fx_tire_N * front_split;
                    fx_rear_N = fx_tire_N * (1.0 - front_split);
                }

                const double inv_grip_f = (g_pair.front > 1e-12) ? (1.0 / g_pair.front) : 1.0;
                const double inv_grip_r = (g_pair.rear > 1e-12) ? (1.0 / g_pair.rear) : 1.0;
                const double fy_front_N = p.mass_kg * ay_mps2 * p.front_weight_dist;
                const double fy_rear_N = p.mass_kg * ay_mps2 * (1.0 - p.front_weight_dist);

                const AxleSlipState slip_f = invert_pacejka_axle_slip(
                    p.pacejka_front,
                    wl.fz_fl_N,
                    wl.fz_fr_N,
                    fx_front_N * inv_grip_f,
                    fy_front_N * inv_grip_f
                );

                const AxleSlipState slip_r = invert_pacejka_axle_slip(
                    p.pacejka_rear,
                    wl.fz_rl_N,
                    wl.fz_rr_N,
                    fx_rear_N * inv_grip_r,
                    fy_rear_N * inv_grip_r
                );

                sample.alpha_front_deg = slip_f.alpha_deg;
                sample.alpha_rear_deg = slip_r.alpha_deg;
                sample.kappa_front = slip_f.kappa;
                sample.kappa_rear = slip_r.kappa;
                sample.understeer_angle_deg = std::abs(slip_f.alpha_deg) - std::abs(slip_r.alpha_deg);
                sample.tire_saturated = slip_f.saturated || slip_r.saturated;
            }

            sample.tire_temp_front_C = p.tire_thermal.enabled ? curr_temp_front_C : 0.0;
            sample.tire_temp_rear_C = p.tire_thermal.enabled ? curr_temp_rear_C : 0.0;
            sample.tire_grip_front_mult = therm_front[i];
            sample.tire_grip_rear_mult = therm_rear[i];

            sample.throttle = throttle;
            if (use_shift_latch && not_braking_override && node_gear[i] >= 1) {
                sample.gear = node_gear[i];
                const double g_ratio = p.drivetrain.gear_ratios[static_cast<std::size_t>(node_gear[i] - 1)];
                sample.rpm = std::max(
                    p.drivetrain.idle_rpm,
                    speed_to_rpm(v, g_ratio, p.drivetrain.final_drive, p.drivetrain.wheel_radius_m)
                );
            } else {
                const DrivetrainEval dt_eval = evaluate_drivetrain(p.drivetrain, v);
                sample.rpm = dt_eval.rpm;
                sample.gear = dt_eval.gear;
            }
            const double m_eff_sample = effective_mass_kg(p.mass_kg, p.drivetrain, sample.gear, true);
            const double fx_drive_N = (!is_shifting && fx_tire_N > 0.0)
                ? (fx_tire_N + (m_eff_sample - p.mass_kg) * std::max(0.0, ax_mps2))
                : 0.0;
            sample.power_kW = (fx_drive_N > 0.0)
                ? ((fx_drive_N * v) / p.drivetrain_efficiency) / 1000.0
                : 0.0;

            if (has_interval && fx_drive_N > 0.0 && pt.ds_m > 0.0) {
                const double shaft_kWh = ((fx_drive_N * pt.ds_m) / p.drivetrain_efficiency) / 3.6e6;
                if (p.energy_mode == EnergyMode::Electric) {
                    const double consumed_kWh = shaft_kWh / p.motor_efficiency;
                    cumulative_energy_kWh += consumed_kWh;
                    if (track_soc) {
                        current_soc = std::clamp(
                            current_soc - consumed_kWh / p.battery_capacity_kWh,
                            0.0,
                            1.0
                        );
                        min_soc = std::min(min_soc, current_soc);
                    }
                } else if (p.energy_mode == EnergyMode::Fuel) {
                    cumulative_energy_kWh += shaft_kWh;
                    cumulative_fuel_L += (shaft_kWh * p.bsfc_g_per_kWh) / (1000.0 * p.fuel_density_kg_per_L);
                } else {
                    cumulative_energy_kWh += shaft_kWh;
                }
            } else if (has_interval && p.energy_mode == EnergyMode::Electric && p.regen_max_power_W > 0.0 && !is_shifting && fx_tire_N < -1.0 && pt.ds_m > 0.0 && dt_s > 0.0) {
                double cap_share_f = 0.0;
                double cap_share_r = 0.0;
                bool enable_f = false;
                bool enable_r = false;
                if (p.regen_bias_front >= 0.0) {
                    cap_share_f = p.regen_bias_front;
                    cap_share_r = 1.0 - p.regen_bias_front;
                    enable_f = (cap_share_f > 0.0);
                    enable_r = (cap_share_r > 0.0);
                } else if (p.drive_layout == DriveLayout::Fwd) {
                    cap_share_f = 1.0;
                    enable_f = true;
                } else if (p.drive_layout == DriveLayout::Rwd) {
                    cap_share_r = 1.0;
                    enable_r = true;
                } else {
                    cap_share_f = p.brake_bias_front;
                    cap_share_r = 1.0 - p.brake_bias_front;
                    enable_f = true;
                    enable_r = true;
                }

                double fx_brake_f_N = (-fx_tire_N) * p.brake_bias_front;
                double fx_brake_r_N = (-fx_tire_N) * (1.0 - p.brake_bias_front);
                if (has_node_brake_cap) {
                    fx_brake_f_N = std::min(fx_brake_f_N, node_brake_cap.cap_front_axle_N);
                    fx_brake_r_N = std::min(fx_brake_r_N, node_brake_cap.cap_rear_axle_N);
                }

                const double eff = p.drivetrain_efficiency * p.regen_efficiency;
                const double regen_f_J = enable_f
                    ? std::min(fx_brake_f_N * pt.ds_m * eff, p.regen_max_power_W * cap_share_f * dt_s)
                    : 0.0;
                const double regen_r_J = enable_r
                    ? std::min(fx_brake_r_N * pt.ds_m * eff, p.regen_max_power_W * cap_share_r * dt_s)
                    : 0.0;

                double regen_f_kWh = regen_f_J / 3.6e6;
                double regen_r_kWh = regen_r_J / 3.6e6;
                double regen_kWh = regen_f_kWh + regen_r_kWh;
                if (track_soc) {
                    const double headroom_kWh = std::max(0.0, (1.0 - current_soc) * p.battery_capacity_kWh);
                    if (regen_kWh > headroom_kWh && regen_kWh > 0.0) {
                        const double scale = headroom_kWh / regen_kWh;
                        regen_f_kWh *= scale;
                        regen_r_kWh *= scale;
                        regen_kWh = regen_f_kWh + regen_r_kWh;
                    }
                    current_soc = std::clamp(current_soc + regen_kWh / p.battery_capacity_kWh, 0.0, 1.0);
                }
                cumulative_regen_front_kWh += regen_f_kWh;
                cumulative_regen_rear_kWh += regen_r_kWh;
                cumulative_regen_kWh += regen_kWh;
            }
            sample.energy_kWh = cumulative_energy_kWh;
            sample.brake = brake;
            sample.phase = phase;
            result.samples[i] = sample;

            summary.max_speed_mps = std::max(summary.max_speed_mps, v);
            summary.peak_rpm = std::max(summary.peak_rpm, sample.rpm);
            summary.max_gear_used = std::max(summary.max_gear_used, sample.gear);
            summary.min_speed_mps = std::min(summary.min_speed_mps, v);
            summary.peak_lat_g = std::max(summary.peak_lat_g, std::abs(g_lat));
            if (g_long > 0.0) {
                summary.peak_accel_g = std::max(summary.peak_accel_g, g_long);
            } else {
                summary.peak_brake_g = std::max(summary.peak_brake_g, -g_long);
            }

            const double node_min_fz = std::min({wl.fz_fl_N, wl.fz_fr_N, wl.fz_rl_N, wl.fz_rr_N});
            const double node_max_fz = std::max({wl.fz_fl_N, wl.fz_fr_N, wl.fz_rl_N, wl.fz_rr_N});
            summary.min_wheel_load_N = std::min(summary.min_wheel_load_N, node_min_fz);
            summary.max_wheel_load_N = std::max(summary.max_wheel_load_N, node_max_fz);

            if (wl.wheel_lift) {
                ++summary.wheel_lift_events;
            }
            summary.max_aero_iterations = std::max(summary.max_aero_iterations, wl.aero_iterations);
            if (!wl.aero_converged) {
                ++summary.aero_non_converged_events;
            }
            summary.max_abs_alpha_front_deg = std::max(
                summary.max_abs_alpha_front_deg,
                std::abs(sample.alpha_front_deg)
            );
            summary.max_abs_alpha_rear_deg = std::max(
                summary.max_abs_alpha_rear_deg,
                std::abs(sample.alpha_rear_deg)
            );
            summary.max_abs_kappa = std::max({
                summary.max_abs_kappa,
                std::abs(sample.kappa_front),
                std::abs(sample.kappa_rear)
            });
            if (sample.tire_saturated) {
                ++summary.tire_saturated_events;
            }

            if (has_interval) {
                elapsed_time_s += dt_s;
                if (p.tire_thermal.enabled && dt_s > 0.0) {
                    double fx_front_N = 0.0;
                    double fx_rear_N = 0.0;
                    if (fx_tire_N < -1.0) {
                        fx_front_N = fx_tire_N * p.brake_bias_front;
                        fx_rear_N = fx_tire_N * (1.0 - p.brake_bias_front);
                    } else if (p.drive_layout == DriveLayout::Rwd) {
                        fx_rear_N = fx_tire_N;
                    } else if (p.drive_layout == DriveLayout::Fwd) {
                        fx_front_N = fx_tire_N;
                    } else {
                        const double f_sum = wl.fz_front_axle_N + wl.fz_rear_axle_N;
                        const double f_split = (f_sum > 1e-6) ? (wl.fz_front_axle_N / f_sum) : p.front_weight_dist;
                        fx_front_N = fx_tire_N * f_split;
                        fx_rear_N = fx_tire_N * (1.0 - f_split);
                    }

                    const double fy_front_abs = std::abs(p.mass_kg * ay_mps2 * p.front_weight_dist);
                    const double fy_rear_abs = std::abs(p.mass_kg * ay_mps2 * (1.0 - p.front_weight_dist));

                    const bool is_braking = (fx_tire_N < -1.0);
                    const double mu_x_f = (p.tire_model == TireModelType::PacejkaCombined)
                        ? (is_braking ? p.pacejka_front.params.mu_long_brake : p.pacejka_front.params.mu_long_accel)
                        : (is_braking ? p.mu_brake : p.mu_accel);
                    const double mu_x_r = (p.tire_model == TireModelType::PacejkaCombined)
                        ? (is_braking ? p.pacejka_rear.params.mu_long_brake : p.pacejka_rear.params.mu_long_accel)
                        : (is_braking ? p.mu_brake : p.mu_accel);

                    const double fx_ref_f = std::max(1.0, wl.fz_front_axle_N * mu_x_f * g_pair.front);
                    const double fx_ref_r = std::max(1.0, wl.fz_rear_axle_N * mu_x_r * g_pair.rear);
                    const double rho_x_f = std::clamp(std::abs(fx_front_N) / fx_ref_f, 0.0, 1.0);
                    const double rho_x_r = std::clamp(std::abs(fx_rear_N) / fx_ref_r, 0.0, 1.0);
                    const double rho_y_f = std::clamp(std::isfinite(rho.front) ? rho.front : 1.0, 0.0, 1.0);
                    const double rho_y_r = std::clamp(std::isfinite(rho.rear) ? rho.rear : 1.0, 0.0, 1.0);

                    const double q_front_W = p.tire_thermal.heating_coeff * v * (fy_front_abs * rho_y_f + std::abs(fx_front_N) * rho_x_f);
                    const double q_rear_W = p.tire_thermal.heating_coeff * v * (fy_rear_abs * rho_y_r + std::abs(fx_rear_N) * rho_x_r);

                    curr_temp_front_C = step_axle_temp_C(p.tire_thermal, curr_temp_front_C, q_front_W, v, dt_s);
                    curr_temp_rear_C = step_axle_temp_C(p.tire_thermal, curr_temp_rear_C, q_rear_W, v, dt_s);
                    peak_temp_front_C = std::max(peak_temp_front_C, curr_temp_front_C);
                    peak_temp_rear_C = std::max(peak_temp_rear_C, curr_temp_rear_C);
                    temp_front_dist_sum += sample.tire_temp_front_C * pt.ds_m;
                    temp_rear_dist_sum += sample.tire_temp_rear_C * pt.ds_m;
                }
                total_dist_m += pt.ds_m;
                if (phase == "braking") {
                    brake_dist_m += pt.ds_m;
                    if (has_node_brake_cap) {
                        if (node_brake_cap.front_limited) {
                            front_brake_limit_dist_m += pt.ds_m;
                        } else {
                            rear_brake_limit_dist_m += pt.ds_m;
                        }
                    }
                } else if (phase == "corner_limit") {
                    corner_dist_m += pt.ds_m;
                    if (sample.rho_y_front >= sample.rho_y_rear) {
                        understeer_dist_m += pt.ds_m;
                    } else {
                        oversteer_dist_m += pt.ds_m;
                    }
                } else if (phase == "top_speed") {
                    top_speed_dist_m += pt.ds_m;
                } else if (phase == "shifting") {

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
        summary.total_energy_kWh = cumulative_energy_kWh;
        summary.regen_energy_kWh = cumulative_regen_kWh;
        summary.regen_energy_front_kWh = cumulative_regen_front_kWh;
        summary.regen_energy_rear_kWh = cumulative_regen_rear_kWh;
        summary.net_energy_kWh = cumulative_energy_kWh - cumulative_regen_kWh;
        summary.final_soc = current_soc;
        summary.min_soc = min_soc;
        summary.fuel_used_L = cumulative_fuel_L;

        if (p.tire_thermal.enabled) {
            summary.final_tire_temp_front_C = curr_temp_front_C;
            summary.final_tire_temp_rear_C = curr_temp_rear_C;
            summary.peak_tire_temp_front_C = peak_temp_front_C;
            summary.peak_tire_temp_rear_C = peak_temp_rear_C;
            summary.avg_tire_temp_front_C = (total_dist_m > 0.0) ? (temp_front_dist_sum / total_dist_m) : curr_temp_front_C;
            summary.avg_tire_temp_rear_C = (total_dist_m > 0.0) ? (temp_rear_dist_sum / total_dist_m) : curr_temp_rear_C;
        }

        if (total_dist_m > 0.0) {
            summary.accel_fraction = accel_dist_m / total_dist_m;
            summary.braking_fraction = brake_dist_m / total_dist_m;
            summary.front_brake_limit_fraction = front_brake_limit_dist_m / total_dist_m;
            summary.rear_brake_limit_fraction = rear_brake_limit_dist_m / total_dist_m;
            summary.corner_limit_fraction = corner_dist_m / total_dist_m;
            summary.understeer_limit_fraction = understeer_dist_m / total_dist_m;
            summary.oversteer_limit_fraction = oversteer_dist_m / total_dist_m;
            summary.top_speed_fraction = top_speed_dist_m / total_dist_m;
        }

        result.summary = summary;
        return result;

    }

    SimulationResult run_solver(
        const VehicleConfig& vehicle,
        const TrackConfig& track,
        const TrackGeometry& geometry,
        SolverModel model
    ) {
        const std::size_t n = geometry.points.size();
        const TireThermalConfig& tc = vehicle.tire_thermal;
        if (!tc.enabled || n < 2) {
            const std::vector<double> ones(n, 1.0);
            return run_solver_once(vehicle, track, geometry, model, ones, ones);
        }

        const double f0 = tire_thermal_grip_factor(tc, tc.initial_temp_front_C);
        const double r0 = tire_thermal_grip_factor(tc, tc.initial_temp_rear_C);
        std::vector<double> therm_front(n, f0);
        std::vector<double> therm_rear(n, r0);

        constexpr int kMaxThermalIters = 5;
        constexpr double kThermalRelax = 0.6;
        constexpr double kThermalTol = 1e-3;

        SimulationResult res{};
        for (int iter = 0; iter < kMaxThermalIters; ++iter) {
            res = run_solver_once(vehicle, track, geometry, model, therm_front, therm_rear);
            double max_diff = 0.0;
            for (std::size_t i = 0; i < n; ++i) {
                const double nf = tire_thermal_grip_factor(tc, res.samples[i].tire_temp_front_C);
                const double nr = tire_thermal_grip_factor(tc, res.samples[i].tire_temp_rear_C);
                max_diff = std::max(max_diff, std::abs(nf - therm_front[i]));
                max_diff = std::max(max_diff, std::abs(nr - therm_rear[i]));
                therm_front[i] = (1.0 - kThermalRelax) * therm_front[i] + kThermalRelax * nf;
                therm_rear[i] = (1.0 - kThermalRelax) * therm_rear[i] + kThermalRelax * nr;
            }
            if (max_diff < kThermalTol) {
                break;
            }
        }
        return res;
    }

    WheelLoads compute_wheel_loads(
        const VehicleConfig& vehicle,
        const TrackConfig& track,
        double speed_mps,
        double ax_mps2,
        double ay_mps2,
        double banking_rad,
        double abs_curvature,
        double grade_rad
    ) {
        const PhysicsParams p = build_params(vehicle, track);
        if (std::abs(banking_rad) <= 1e-12 && std::abs(grade_rad) <= 1e-12) {
            return compute_wheel_loads_impl(p, speed_mps, ax_mps2, ay_mps2, p.weight_N, 0.0);
        }
        double ay_eff = ay_mps2;
        if (std::abs(banking_rad) > 1e-12) {
            const double signed_k = (ay_mps2 >= 0.0) ? abs_curvature : -abs_curvature;
            ay_eff = effective_ay_mps2(signed_k, speed_mps, banking_rad, grade_rad);
        }
        const double fz_base = base_normal_load_N(p, speed_mps, abs_curvature, banking_rad, grade_rad);
        return compute_wheel_loads_impl(p, speed_mps, ax_mps2, ay_eff, fz_base, grade_rad);
    }

    SimulationResult solve_point_mass_3pass(
        const VehicleConfig& vehicle,
        const TrackConfig& track,
        const TrackGeometry& geometry
    ) {
        return run_solver(vehicle, track, geometry, SolverModel::PointMass);
    }

    SimulationResult solve_load_transfer_3pass (
        const VehicleConfig& vehicle,
        const TrackConfig& track,
        const TrackGeometry& geometry
    ) {
        return run_solver(vehicle, track, geometry, SolverModel::LoadTransfer);
    }

    SimulationResult solve_lap(
        const VehicleConfig& vehicle,
        const TrackConfig& track,
        const TrackGeometry& geometry,
        SolverModel model
    ) {
        return run_solver(vehicle, track, geometry, model);
    }

    SimulationResult solve_lap_thermal_converged(
        const VehicleConfig& vehicle,
        const TrackConfig& track,
        const TrackGeometry& geometry,
        SolverModel model,
        const ThermalConvergenceOptions& options
    ) {
        if (options.max_laps < 1) {
            throw std::runtime_error("solve_lap_thermal_converged: max_laps debe ser >= 1");
        }
        if (!std::isfinite(options.temp_tol_C) || options.temp_tol_C <= 0.0) {
            throw std::runtime_error("solve_lap_thermal_converged: temp_tol_C debe ser finito y > 0");
        }

        if (!vehicle.tire_thermal.enabled || geometry.points.size() < 2) {
            SimulationResult res = run_solver(vehicle, track, geometry, model);
            res.summary.thermal_lap_iterations = 1;
            res.summary.thermal_converged = true;
            res.summary.thermal_lap_delta_C = 0.0;
            return res;
        }

        if (!track.closed_loop) {
            throw std::runtime_error(
                "solve_lap_thermal_converged: requiere pista cerrada (closed_loop = true)"
            );
        }

        VehicleConfig lap_vehicle = vehicle;
        SimulationResult res{};
        int completed_laps = 0;
        double last_delta_C = 0.0;
        bool converged = false;

        for (int lap = 1; lap <= options.max_laps; ++lap) {
            completed_laps = lap;
            const double start_f = lap_vehicle.tire_thermal.initial_temp_front_C;
            const double start_r = lap_vehicle.tire_thermal.initial_temp_rear_C;

            res = run_solver(lap_vehicle, track, geometry, model);

            const double end_f = res.summary.final_tire_temp_front_C;
            const double end_r = res.summary.final_tire_temp_rear_C;
            last_delta_C = std::max(std::abs(end_f - start_f), std::abs(end_r - start_r));

            if (last_delta_C <= options.temp_tol_C) {
                converged = true;
                break;
            }

            lap_vehicle.tire_thermal.initial_temp_front_C = end_f;
            lap_vehicle.tire_thermal.initial_temp_rear_C = end_r;
        }

        res.summary.thermal_lap_iterations = completed_laps;
        res.summary.thermal_converged = converged;
        res.summary.thermal_lap_delta_C = last_delta_C;
        return res;
    }

}