#pragma once

#include "apexbench/types.hpp"

namespace apexbench {

    WheelLoads compute_wheel_loads(

        const  VehicleConfig& vehicle,
        const TrackConfig& track,
        double speed_mps,
        double ax_mps2,
        double ay_mps2,
        double banking_rad = 0.0,
        double abs_curvature = 0.0,
        double grade_rad = 0.0

    );

    SimulationResult solve_point_mass_3pass(

        const  VehicleConfig& vehicle,
        const TrackConfig& track,
        const TrackGeometry& geometry

    );

    SimulationResult solve_load_transfer_3pass(

        const  VehicleConfig& vehicle,
        const TrackConfig& track,
        const TrackGeometry& geometry

    );

    SimulationResult solve_lap(

        const  VehicleConfig& vehicle,
        const TrackConfig& track,
        const TrackGeometry& geometry,
        SolverModel model
    );

    struct ThermalConvergenceOptions {
        int max_laps = 15;
        double temp_tol_C = 0.25;
    };

    SimulationResult solve_lap_thermal_converged(
        const VehicleConfig& vehicle,
        const TrackConfig& track,
        const TrackGeometry& geometry,
        SolverModel model,
        const ThermalConvergenceOptions& options = {}
    );

}