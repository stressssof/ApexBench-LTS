#pragma once

#include <atomic>
#include <cstddef>
#include <filesystem>
#include <string>
#include <vector>

#include "apexbench/sweep.hpp"
#include "apexbench/types.hpp"

namespace apexbench {

    enum class ParetoObjective {
        MinEnergy,
        MinFuel
    };

    struct Sweep2DConfig {
        SweepParameter x_parameter = SweepParameter::LltdFront;
        double x_min = 0.35;
        double x_max = 0.65;
        std::size_t x_steps = 7;

        SweepParameter y_parameter = SweepParameter::AeroBalanceFront;
        double y_min = 0.30;
        double y_max = 0.55;
        std::size_t y_steps = 7;

        SolverModel model = SolverModel::LoadTransfer;
        double target_ds_m = 1.0;
        ParetoObjective pareto_objective = ParetoObjective::MinEnergy;
        std::size_t threads = 0;  
    };

    struct Sweep2DPointResult {
        std::size_t flat_index = 0;
        std::size_t x_index = 0;
        std::size_t y_index = 0;
        double x_value = 0.0;
        double y_value = 0.0;
        bool ok = false;
        bool on_pareto_front = false;
        std::string error{};

        double lap_time_s = 0.0;
        double delta_lap_time_s = 0.0;  // lap_time_s - base_lap_time_s (<= 0 es mas rapido)
        double secondary_obj = 0.0;     // total_energy_kWh o fuel_used_L
        SimulationSummary summary{};
    };

    struct Sweep2DResult {
        SweepParameter x_parameter = SweepParameter::LltdFront;
        std::string x_id{};
        std::string x_label{};
        std::string x_unit{};
        std::size_t x_steps = 0;

        SweepParameter y_parameter = SweepParameter::AeroBalanceFront;
        std::string y_id{};
        std::string y_label{};
        std::string y_unit{};
        std::size_t y_steps = 0;

        std::string vehicle_name{};
        std::string track_name{};
        SolverModel model = SolverModel::LoadTransfer;
        ParetoObjective pareto_objective = ParetoObjective::MinEnergy;

        double base_x_value = 0.0;
        double base_y_value = 0.0;
        double base_lap_time_s = 0.0;
        double base_secondary_obj = 0.0;

        double min_lap_time_s = 0.0;
        double max_lap_time_s = 0.0;
        std::size_t best_index = 0;
        std::size_t worst_index = 0;
        std::size_t valid_count = 0;
        std::size_t threads_used = 1;
        bool cancelled = false;

        std::vector<double> x_values{};             
        std::vector<double> y_values{};
        std::vector<Sweep2DPointResult> points{};
        std::vector<std::size_t> pareto_indices{};
        std::vector<std::string> warnings{};
    };

    Sweep2DResult run_sweep_2d(
        const VehicleConfig& base_vehicle,
        const TrackConfig& track,
        const TrackGeometry& geometry,
        const Sweep2DConfig& config,
        const std::atomic<bool>* cancel_flag = nullptr,
        std::atomic<std::size_t>* completed_count = nullptr
    );

    Sweep2DResult run_sweep_2d(
        const VehicleConfig& base_vehicle,
        const TrackConfig& track,
        const Sweep2DConfig& config,
        const std::atomic<bool>* cancel_flag = nullptr,
        std::atomic<std::size_t>* completed_count = nullptr
    );

    void export_sweep_2d_csv(
        const std::filesystem::path& path,
        const Sweep2DResult& result
    );
}