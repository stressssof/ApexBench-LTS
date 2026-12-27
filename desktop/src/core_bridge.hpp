#pragma once

#include <filesystem>
#include <string>
#include <vector>

#include "apexbench/types.hpp"
#include "data_loader.hpp"

namespace apex {

    struct LiveRunArtifact {
        bool valid = false;
        apexbench::VehicleConfig vehicle{};
        apexbench::TrackConfig track{};
        apexbench::TrackGeometry geometry{};
        apexbench::SimulationResult result{};
        double target_ds_m = 1.0;
        double elapsed_ms = 0.0;
    };

    std::vector<std::filesystem::path> scan_json_files(
        const std::vector<std::filesystem::path>& dirs
    );

    bool execute_live_simulation(
        const std::filesystem::path& vehicle_path,
        const std::filesystem::path& track_path,
        apexbench::SolverModel model,
        double target_ds_m,
        const std::string& key,
        const std::string& label,
        LiveRunArtifact& out_artifact,
        RunEntry& out_run,
        std::string& out_error
    );


}