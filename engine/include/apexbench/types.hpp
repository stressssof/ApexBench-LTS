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

    struct VehicleConfig {
        
        std::string schema_version{};
        std::string name{};

        double mass_kg = 0.0;
        double wheelbase_m = 0.0;
        double cg_height_m = 0.0;
        double front_weight_dist = 0.0;
        double track_front_m = 0.0;
        double track_rear_m = 0.0;

        double frontal_area_m2 = 0.0;
        double cl = 0.0;
        double cd = 0.0;
        double aero_balance_front = 0.0;

        double mu_lat = 0.0;
        double mu_long_accel = 0.0;
        double mu_long_brake = 0.0;

        double max_power_W = 0.0;
        double drivetrain_efficiency = 0.0;
        double max_speed_mps = 0.0;
        double rolling_resistance_coeff = 0.0;

    };

    struct TrackSegment {

        std::string name{};
        SegmentType type = SegmentType::Straight;
        
        double length_m = 0.0;
        double radius_m = 0.0;
        double grip_scale = 1.0;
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

    };

    struct TrackGeometry {

        std::vector<TrackPoint> points {};

        double total_length_m = 0.0;
        double end_x_m = 0.0;
        double end_y_m = 0.0;
        double end_heading_rad = 0.0;
        double closure_error_m = 0.0;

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

        double throttle = 0.0;
        double brake = 0.0;
        std::string phase{};

    };
    
    struct SimulationSummary {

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
        double accel_fraction = 0.0;
        double braking_fraction = 0.0;
        double corner_limit_fraction = 0.0;
        double top_speed_fraction = 0.0;

    };

    struct SimulationResult {
        std::vector<TelemetrySample> samples{};
        SimulationSummary summary{};

    };
}