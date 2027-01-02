#pragma once

#include <cstddef>
#include <string>
#include <vector>

namespace apexbench {

    constexpr double kGravityMps2 = 9.80665;

    enum class SegmentType {

        Straight,
        LeftCorner,
        RightCorner,
    };

    enum class SolverModel {

        PointMass,
        LoadTransfer

    };

    enum class DriveLayout {

        Rwd,
        Fwd,
        Awd
    };

    enum class TireModelType {
        LinearLoadSensitive,
        PacejkaCombined,
        SimpleG
    };

    enum class PowertrainMode {
        ConstantPower,
        TorqueCurve
    };

    enum class DiffType {
        Locked,
        Open,
        Lsd
    };

    enum class EnergyMode {
        Mechanical,
        Electric,
        Fuel
    };

    struct TorquePoint {
        double rpm = 0.0;
        double torque_Nm = 0.0;
    };
    struct PacejkaAxleConfig {
        double mu_lat = 0.0;
        double mu_long_accel = 0.0;
        double mu_long_brake = 0.0;
        double load_sensitivity = 0.0;
        double reference_load_N = 0.0;
        double B_lat = 13.5;
        double C_lat = 1.30;
        double E_lat = -0.50;
        double B_long = 11.0;
        double C_long = 1.65;
        double E_long = -0.20;
    };

    struct TireThermalConfig {
        bool enabled = false;
        double ambient_temp_C = 25.0;
        double initial_temp_front_C = 25.0;
        double initial_temp_rear_C = 25.0;
        double optimal_temp_C = 85.0;
        double temp_window_C = 65.0;
        double min_grip_factor = 0.80;
        double thermal_capacity_J_per_C = 1200.0;
        double cooling_base_W_per_C = 8.0;
        double cooling_speed_W_per_C_mps = 0.6;
        double heating_coeff = 0.055;
    };

    struct VehicleConfig {
        
        std::string schema_version{};
        std::string name{};

        double mass_kg = 0.0;
        double wheelbase_m = 0.0;
        double cg_height_m = 0.0;
        double front_weight_dist = 0.0;
        double track_front_m = 0.0;
        double track_rear_m = 0.0;

        double lltd_front = 0.0;
        double brake_bias_front = 0.0;

        double frontal_area_m2 = 0.0;
        double cl = 0.0;
        double cd = 0.0;
        double aero_balance_front = 0.0;

        double ride_height_front_static_m = 0.0;
        double ride_height_rear_static_m = 0.0;
        double min_ride_height_m = 0.0;
        double heave_stiffness_front_Npm = 0.0;
        double heave_stiffness_rear_Npm = 0.0;
        bool use_roll_stiffness_lltd = false;
        double wheel_rate_front_Npm = 0.0;
        double wheel_rate_rear_Npm = 0.0;
        double arb_roll_stiffness_front_Nmprad = 0.0;
        double arb_roll_stiffness_rear_Nmprad = 0.0;
        double roll_center_front_m = 0.0;
        double roll_center_rear_m = 0.0;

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
        double cl_max = 10.0;
        double cd_min = 0.0;
        double cd_max = 10.0;
        double aero_balance_front_min = 0.0;
        double aero_balance_front_max = 1.0;

        double mu_lat = 0.0;
        double mu_long_accel = 0.0;
        double mu_long_brake = 0.0;
        double load_sensitivity = 0.0;
        TireModelType tire_model = TireModelType::LinearLoadSensitive;
        PacejkaAxleConfig pacejka_front{};
        PacejkaAxleConfig pacejka_rear{};

        TireThermalConfig tire_thermal{};

        double max_power_W = 0.0;
        double drivetrain_efficiency = 0.0;
        double max_speed_mps = 0.0;
        double rolling_resistance_coeff = 0.0;

        DriveLayout drive_layout = DriveLayout::Rwd;

        PowertrainMode powertrain_mode = PowertrainMode::ConstantPower;
        std::vector<TorquePoint> torque_curve{};
        std::vector<double> gear_ratios{};
        double final_drive = 1.0;
        double wheel_radius_m = 0.0;
        double idle_rpm = 0.0;
        double max_rpm = 0.0;
        double shift_rpm = 0.0;
        double shift_time_s = 0.0;
        double engine_inertia_kgm2 = 0.0;
        double wheel_inertia_total_kgm2 = 0.0;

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

    };

    inline double front_roll_stiffness_Nmprad(const VehicleConfig& v) {
        return 0.5 * v.wheel_rate_front_Npm * v.track_front_m * v.track_front_m + v.arb_roll_stiffness_front_Nmprad;
    }
    inline double rear_roll_stiffness_Nmprad(const VehicleConfig& v) {
        return 0.5 * v.wheel_rate_rear_Npm * v.track_rear_m * v.track_rear_m + v.arb_roll_stiffness_rear_Nmprad;
    }
    inline double roll_axis_height_at_cg_m(const VehicleConfig& v) {
        return v.front_weight_dist * v.roll_center_front_m + (1.0 - v.front_weight_dist) * v.roll_center_rear_m;
    }
    inline double effective_lltd_front(const VehicleConfig& v) {
        if (!v.use_roll_stiffness_lltd) {
            return v.lltd_front;
        }
        const double kf = front_roll_stiffness_Nmprad(v);
        const double kr = rear_roll_stiffness_Nmprad(v);
        const double k_total = kf + kr;
        if (k_total <= 0.0 || v.cg_height_m <= 0.0) {
            return v.lltd_front;
        }
        const double k_ratio = kf / k_total;
        const double h_ra = roll_axis_height_at_cg_m(v);
        return (k_ratio * (v.cg_height_m - h_ra) + v.front_weight_dist * v.roll_center_front_m) / v.cg_height_m;
    }

    struct TrackSegment {

        std::string name{};
        SegmentType type = SegmentType::Straight;
        
        double length_m = 0.0;
        double radius_m = 0.0;
        double grip_scale = 1.0;
        double banking_deg = 0.0;
        double grade_deg = 0.0;
    };

    struct TrackConfig {

        std::string schema_version{};
        std::string name{};

        bool closed_loop = false;
        
        double air_density_kgpm3 =1.225;
        
        std::vector<TrackSegment> segments{};

    };

    struct TrackPoint {

        std::size_t index = 0;
        std::size_t segment_index = 0;

        double s_m = 0.0;
        double ds_m = 0.0;
        double curvature_1pm = 0.0;
        double x_m = 0.0;
        double y_m = 0.0;
        double heading_rad = 0.0;
        double grip_scale = 1.0;
        double banking_rad = 0.0;
        double grade_rad = 0.0;
        double elevation_m = 0.0;
    };

    struct TrackGeometry {

        std::vector<TrackPoint> points {};

        double total_length_m = 0.0;
        double end_x_m = 0.0;
        double end_y_m = 0.0;
        double end_heading_rad = 0.0;
        double closure_error_m = 0.0;
        double end_elevation_m = 0.0;
    };

    struct WheelLoads {
        double fz_front_axle_N = 0.0;
        double fz_rear_axle_N = 0.0;
        double fz_fl_N = 0.0;
        double fz_fr_N = 0.0;
        double fz_rl_N = 0.0;
        double fz_rr_N = 0.0;
        double dfz_long_N = 0.0;
        double dfz_lat_front_N = 0.0;
        double dfz_lat_rear_N = 0.0;
        bool wheel_lift = false;
        bool rollover = false;

        double downforce_N = 0.0;
        double drag_N = 0.0;
        double cl_eff = 0.0;
        double cd_eff = 0.0;
        double aero_balance_front_eff = 0.0;
        double ride_height_front_m = 0.0;
        double ride_height_rear_m = 0.0;
        double pitch_deg = 0.0;
        int aero_iterations = 0;
        bool aero_converged = true;
    };

    struct TelemetrySample {

        std::size_t index = 0;
        std::size_t segment_index = 0;

        double s_m = 0.0;
        double ds_m = 0.0;
        double time_s = 0.0;
        double dt_s = 0.0;
        double x_m = 0.0;
        double y_m = 0.0;
        double heading_rad = 0.0;
        double curvature_1pm = 0.0;
        double grip_scale = 1.0;
        double banking_deg = 0.0;
        double grade_deg = 0.0;
        double elevation_m = 0.0;

        double v_apex_mps = 0.0;
        double v_fwd_mps = 0.0;
        double v_bwd_mps = 0.0;
        double v_mps = 0.0;
        double v_kph = 0.0;

        double ax_mps2 = 0.0;
        double ay_mps2 = 0.0;
        double g_long = 0.0;
        double g_lat = 0.0;
        double g_total = 0.0;

        double downforce_N = 0.0;
        double drag_N = 0.0;
        double normal_load_N = 0.0;
        double fx_tire_N = 0.0;

        double fz_fl_N = 0.0;
        double fz_fr_N = 0.0;
        double fz_rl_N = 0.0;
        double fz_rr_N = 0.0;
        double dfz_long_N = 0.0;
        double dfz_lat_front_N = 0.0;
        double dfz_lat_rear_N = 0.0;
        double rho_y_front = 0.0;
        double rho_y_rear = 0.0;
        bool wheel_lift = false;
        double ride_height_front_m = 0.0;
        double ride_height_rear_m = 0.0;
        double pitch_deg = 0.0;
        double cl_eff = 0.0;
        double cd_eff = 0.0;
        double aero_balance_front_eff = 0.0;
        int aero_iterations = 0;
        bool aero_converged = true;
        double alpha_front_deg = 0.0;
        double alpha_rear_deg = 0.0;
        double kappa_front = 0.0;
        double kappa_rear = 0.0;
        double understeer_angle_deg = 0.0;
        bool tire_saturated = false;
        double tire_temp_front_C = 0.0;
        double tire_temp_rear_C = 0.0;
        double tire_grip_front_mult = 1.0;
        double tire_grip_rear_mult = 1.0;

        double rpm = 0.0;
        int gear = 0;
        double power_kW = 0.0;
        double energy_kWh = 0.0;


        double throttle = 0.0;
        double brake = 0.0;
        std::string phase{};

    };
    
    struct SimulationSummary {

        std::string solver_model{};

        double lap_time_s = 0.0;
        double avg_speed_mps = 0.0;
        double avg_speed_kph = 0.0;
        double max_speed_mps = 0.0;
        double max_speed_kph = 0.0;
        double min_speed_mps = 0.0;
        double min_speed_kph = 0.0;
        double peak_lat_g = 0.0;
        double peak_accel_g = 0.0;
        double peak_brake_g = 0.0;
        double min_wheel_load_N = 0.0;
        double max_wheel_load_N = 0.0;
        std::size_t wheel_lift_events = 0;
        int max_aero_iterations = 0;
        std::size_t aero_non_converged_events = 0;
        double max_abs_alpha_front_deg = 0.0;
        double max_abs_alpha_rear_deg = 0.0;
        double max_abs_kappa = 0.0;
        std::size_t tire_saturated_events = 0;
        double accel_fraction = 0.0;
        double braking_fraction = 0.0;
        double corner_limit_fraction = 0.0;
        double understeer_limit_fraction = 0.0;
        double oversteer_limit_fraction = 0.0;
        double top_speed_fraction = 0.0;
        double total_energy_kWh = 0.0;
        double fuel_used_L = 0.0;
        double peak_rpm = 0.0;
        int max_gear_used = 0;
        std::size_t shift_events = 0;
        double total_shift_time_s = 0.0;
        double front_brake_limit_fraction = 0.0;
        double rear_brake_limit_fraction = 0.0;
        double regen_energy_kWh = 0.0;
        double regen_energy_front_kWh = 0.0;
        double regen_energy_rear_kWh = 0.0;
        double net_energy_kWh = 0.0;
        double final_soc = 0.0;
        double min_soc = 0.0;
        double final_tire_temp_front_C = 0.0;
        double final_tire_temp_rear_C = 0.0;
        double peak_tire_temp_front_C = 0.0;
        double peak_tire_temp_rear_C = 0.0;
        double avg_tire_temp_front_C = 0.0;
        double avg_tire_temp_rear_C = 0.0;
        int thermal_lap_iterations = 1;
        bool thermal_converged = true;
        double thermal_lap_delta_C = 0.0;
    };

    struct SimulationResult {
        std::vector<TelemetrySample> samples{};
        SimulationSummary summary{};

    };
}