#pragma once

#include <filesystem>

#include "apexbench/types.hpp"

namespace apexbench {

    VehicleConfig load_vehicle_json(const std::filesystem::path& path);
    TrackConfig load_track_json(const std::filesystem::path& path);
    TrackGeometry discretize_track(const TrackConfig& track, double target_ds_m);

    void save_vehicle_json(
        const std::filesystem::path& path,
        const VehicleConfig& vehicle
    );

    void write_track_csv(
        const std::filesystem::path& path,
        const TrackGeometry& geometry
    );

    void write_telemetry_csv(
        const std::filesystem::path& path,
        const SimulationResult& result
    );

    void write_summary_json(
        const std::filesystem::path& path,
        const VehicleConfig& vehicle,
        const TrackConfig& track,
        const TrackGeometry& geometry,
        const SimulationResult& result,
        double target_ds_m
    );

}