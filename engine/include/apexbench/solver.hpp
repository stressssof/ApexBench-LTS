#pragma once

#include "apexbench/types.hpp"

namespace apexbench {
    SimulationResult solve_point_mass_3pass(
        const  VehicleConfig& vehicle,
        const TrackConfig& track,
        const TrackGeometry& geometry

    );

}