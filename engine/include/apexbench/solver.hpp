#pragma once

#include "apexbench/types.hpp"

#include <vector>

namespace apexbench {

double compute_track_length(const Track& track);

std::vector<TelemetryPoint> discretize_track(
    const Track& track,
    double step_m
);

SimulationResult run_baseline_check(
    const VehicleParams& vehicle,
    const Track& track,
    const SimulationConfig& config
);

} // namespace apexbench