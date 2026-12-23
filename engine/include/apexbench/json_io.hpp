#pragma once

#include "apexbench/types.hpp"

#include <filesystem>

namespace apexbench {

VehicleParams load_vehicle_json(const std::filesystem::path& path);
Track load_track_json(const std::filesystem::path& path);

void export_result_csv(
    const SimulationResult& result,
    const std::filesystem::path& path
);

void export_result_json(
    const SimulationResult& result,
    const std::filesystem::path& path
);

} // namespace apexbench