#pragma once

#include <cstddef>
#include <string>
#include <vector>

namespace apex {

    struct TelemetryData {
        std::vector<double> s_m;
        std::vector<double> time_s;
        std::vector<double> x_m;
        std::vector<double> y_m;
        std::vector<double> v_mps;
        std::vector<double> v_kph;
        std::vector<double> g_lat;
        std::vector<double> g_long;
        std::vector<double> g_total;
        std::vector<double> fz_fl_N;
        std::vector<double> fz_fr_N;
        std::vector<double> fz_rl_N;
        std::vector<double> fz_rr_N;
        std::vector<double> downforce_N;
        std::vector<double> drag_N;
        std::vector<double> alpha_front_deg;
        std::vector<double> alpha_rear_deg;
        std::vector<double> kappa_rear;
        std::vector<std::string> phase;
        std::vector<double> rpm;
        std::vector<double> gear;
        std::vector<double> power_kW;
        std::vector<double> energy_kWh;
        std::vector<double> banking_deg;
        std::vector<double> grade_deg;
        std::vector<double> elevation_m;
        std::vector<double> tire_temp_front_C;
        std::vector<double> tire_temp_rear_C;
        std::vector<double> tire_grip_front_mult;
        std::vector<double> tire_grip_rear_mult;

        std::size_t column_count = 0;
        double total_length_m = 0.0;
        double lap_time_s = 0.0;
        bool has_aero = false;
        bool has_pacejka = false;
        bool has_wheel_loads = false;
        bool has_drivetrain = false;
        bool has_track_profile = false;
        bool has_elevation = false;
        bool has_tire_thermal = false;
        bool tire_thermal_active = false;

        std::size_t size() const { return s_m.size(); }
         bool empty() const { return s_m.empty(); }
    };

    struct RunSummary {
        bool loaded = false;
        std::string vehicle_name;
        std::string track_name;
        double lap_time_s = 0.0;
        double min_speed_kph = 0.0;
        double avg_speed_kph = 0.0;
        double max_speed_kph = 0.0;
        double peak_lat_g = 0.0;
        double peak_accel_g = 0.0;
        double peak_brake_g = 0.0;
        int wheel_lift_events = 0;
        double understeer_limit_fraction = 0.0;
        double oversteer_limit_fraction = 0.0;
        int max_aero_iterations = 0;
        int aero_non_converged_events = 0;
        double max_abs_alpha_front_deg = 0.0;
        double max_abs_alpha_rear_deg = 0.0;
        double max_abs_kappa = 0.0;
        int tire_saturated_events = 0;
        double total_energy_kWh = 0.0;
        double fuel_used_L = 0.0;
        double peak_rpm = 0.0;
        int max_gear_used = 0;
        double final_tire_temp_front_C = 0.0;
        double final_tire_temp_rear_C = 0.0;
        double peak_tire_temp_front_C = 0.0;
        double peak_tire_temp_rear_C = 0.0;
        double avg_tire_temp_front_C = 0.0;
        double avg_tire_temp_rear_C = 0.0;
        bool has_tire_thermal = false;
    };

    struct RunEntry {
        std::string key;
        std::string label;
        std::string telemetry_file;
        std::string summary_file;
        TelemetryData telemetry;
        RunSummary summary;
    };

    struct TireCurvePoint {
        std::string axle;
        std::string mode;
        double fz_N = 0.0;
        double alpha_deg = 0.0;
        double kappa = 0.0;
        double fx_N = 0.0;
        double fy_N = 0.0;
    };

    struct LapComparison {
        std::vector<double> s_m;
        std::vector<double> delta_t_s;
        std::vector<double> ref_v_kph;
        double total_delta_s = 0.0;
        double max_abs_delta_s = 0.0;
        bool valid() const { return s_m.size() >= 2; }
    };

    struct SessionData {
        std::string output_dir;
        std::vector<RunEntry> runs;
        std::vector<TireCurvePoint> tire_curves;
        std::string tire_curves_file;
        std::vector<std::string> errors;
    };

    SessionData load_session_from_dir(const std::string& dir_path);
    double interpolate_at_distance(
        const std::vector<double>& s_m,
        const std::vector<double>& values,
        double target_s
    );

    std::size_t find_nearest_index(const std::vector<double>& s_m, double target_s);
    std::size_t find_nearest_2d(
        const std::vector<double>& xs,
        const std::vector<double>& ys,
        double tx,
        double ty
    );
    LapComparison compare_laps(const TelemetryData& ref, const TelemetryData& cand);
}