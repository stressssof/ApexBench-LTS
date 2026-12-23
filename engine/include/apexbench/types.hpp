#pragma once

#include <cstddef>
#include <string>
#include <vector>

namespace apexbench {

enum class SegmentType {
    Straight,
    Left,
    Right
};

struct PowertrainParams {
    double max_power_w = 0.0;
    double drivetrain_efficiency = 1.0;
    double max_speed_mps = 0.0;
};

struct BrakeParams {
    double max_decel_g = 0.0;
};

struct AeroParams {
    double frontal_area_m2 = 0.0;
    double drag_coeff = 0.0;
    double downforce_coeff = 0.0;
    double air_density_kg_m3 = 1.225;
};

struct TireParams {
    double mu_longitudinal = 1.0;
    double mu_lateral = 1.0;
};

struct VehicleParams {
    std::string schema_version;
    std::string id;
    std::string name;
    double mass_kg = 0.0;
    double weight_distribution_front = 0.5;
    double cg_height_m = 0.0;
    double wheelbase_m = 0.0;
    double track_front_m = 0.0;
    double track_rear_m = 0.0;
    PowertrainParams powertrain;
    BrakeParams brakes;
    AeroParams aero;
    TireParams tires;
};

struct TrackSegment {
    SegmentType type = SegmentType::Straight;
    double length_m = 0.0;
    double radius_m = 0.0;
};

struct Track {
    std::string schema_version;
    std::string id;
    std::string name;
    bool closed_loop = true;
    std::vector<TrackSegment> segments;
};

struct SimulationConfig {
    double step_m = 1.0;
    double gravity_mps2 = 9.81;
};

struct TelemetryPoint {
    double distance_m = 0.0;
    std::size_t segment_index = 0;
    double radius_m = 0.0;
    double curvature_inv_m = 0.0;
    double speed_mps = 0.0;
    double accel_long_mps2 = 0.0;
    double accel_lat_mps2 = 0.0;
    double time_s = 0.0;
};

struct SimulationResult {
    std::string vehicle_id;
    std::string track_id;
    double total_distance_m = 0.0;
    double lap_time_s = 0.0;
    std::vector<TelemetryPoint> samples;
};

} // namespace apexbench