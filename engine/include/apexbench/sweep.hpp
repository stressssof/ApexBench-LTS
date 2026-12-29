#pragma once

#include <cstddef>
#include <filesystem>
#include <span>
#include <string>
#include <vector>

#include "apexbench/types.hpp"

namespace apexbench {

    enum class SweepParameter {
        LltdFront,
        FrontWeightDist,
        CgHeightM,
        MassKg,
        BrakeBiasFront,
        Cl,
        Cd,
        AeroBalanceFront,
        TireGripScale,
        MuLat,
        MaxPowerKw,
        FinalDrive,
        DiffPreloadNm,
        DiffTorqueBiasRatio,
        RideHeightFrontMm,
        RideHeightRearMm
    };

    struct SweepParameterInfo {
        SweepParameter param = SweepParameter::LltdFront;
        const char* id = "";
        const char* label = "";
        const char* unit = "";
        double min_valid = 0.0;
        double max_valid = 0.0;
        bool inclusive_min = false;
        bool inclusive_max = false;
    };

    struct Sweep1DConfig {
        SweepParameter parameter = SweepParameter::LltdFront;
        double min_value = 0.35;
        double max_value = 0.65;
        std::size_t steps = 7;
        SolverModel model = SolverModel::LoadTransfer;
        double target_ds_m = 1.0;  // Usado solo en la sobrecarga que discretiza la pista.
    };

    struct SweepPointResult {
        std::size_t step_index = 0;
        double value = 0.0;
        bool ok = false;
        std::string error{};

        double lap_time_s = 0.0;
        double delta_lap_time_s = 0.0;  // lap_time_s - base_lap_time_s (<= 0 es mas rapido)
        SimulationSummary summary{};
    };

    struct Sweep1DResult {
        SweepParameter parameter = SweepParameter::LltdFront;
        std::string parameter_id{};
        std::string parameter_label{};
        std::string parameter_unit{};
        std::string vehicle_name{};
        std::string track_name{};
        SolverModel model = SolverModel::LoadTransfer;

        double base_param_value = 0.0;
        double base_lap_time_s = 0.0;
        double min_lap_time_s = 0.0;
        double max_lap_time_s = 0.0;
        std::size_t best_index = 0;
        std::size_t worst_index = 0;
        std::size_t valid_count = 0;

        std::vector<SweepPointResult> points{};
        std::vector<std::string> warnings{};
    };

    std::span<const SweepParameterInfo> all_sweep_parameters();

    const SweepParameterInfo& sweep_parameter_info(SweepParameter param);

    SweepParameter parse_sweep_parameter(const std::string& id);

    double extract_sweep_parameter(const VehicleConfig& vehicle, SweepParameter param);

    void apply_sweep_parameter(VehicleConfig& vehicle, SweepParameter param, double value);

    void suggested_sweep_range(
        const VehicleConfig& base_vehicle,
        SweepParameter param,
        double& out_min,
        double& out_max
    );

    Sweep1DResult run_sweep_1d(
        const VehicleConfig& base_vehicle,
        const TrackConfig& track,
        const TrackGeometry& geometry,
        const Sweep1DConfig& config
    );

    Sweep1DResult run_sweep_1d(
        const VehicleConfig& base_vehicle,
        const TrackConfig& track,
        const Sweep1DConfig& config
    );

    void export_sweep_1d_csv(
        const std::filesystem::path& path,
        const Sweep1DResult& result
    );
}