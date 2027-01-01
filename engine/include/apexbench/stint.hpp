#pragma once

#include <cstddef>
#include <filesystem>
#include <string>
#include <vector>

#include "apexbench/types.hpp"

namespace apexbench {

    struct StintConfig {
        std::size_t laps = 5;
        SolverModel model = SolverModel::LoadTransfer;
        double target_ds_m = 1.0;

        double grip_drop_per_lap = 0.0;
        double grip_drop_per_kWh = 0.0;
        double min_grip_scale = 0.70;

        bool update_fuel_mass = true;
        double initial_fuel_L = 0.0;

        double min_soc_cutoff = 0.0;
    };

    struct StintLapResult {
        std::size_t lap_index = 0;
        double grip_multiplier = 1.0;
        double start_mass_kg = 0.0;
        double lap_time_s = 0.0;
        double delta_to_lap1_s = 0.0;
        double avg_speed_kph = 0.0;
        double peak_lat_g = 0.0;
        double energy_kWh = 0.0;
        double regen_energy_kWh = 0.0;
        double net_energy_kWh = 0.0;
        double fuel_used_L = 0.0;
        double start_soc = 0.0;
        double end_soc = 0.0;
        double min_soc = 0.0;
        double start_tire_temp_front_C = 0.0;
        double end_tire_temp_front_C = 0.0;
        double start_tire_temp_rear_C = 0.0;
        double end_tire_temp_rear_C = 0.0;
        double peak_tire_temp_front_C = 0.0;
        double peak_tire_temp_rear_C = 0.0;
    };

    struct StintResult {
        std::string vehicle_name{};
        std::string track_name{};
        std::vector<StintLapResult> laps{};
        std::size_t completed_laps = 0;
        double total_time_s = 0.0;
        double total_distance_m = 0.0;
        double total_energy_kWh = 0.0;
        double total_regen_kWh = 0.0;
        double total_net_energy_kWh = 0.0;
        double total_fuel_L = 0.0;
        double final_soc = 0.0;
        double min_soc = 0.0;
        double final_grip_multiplier = 1.0;
        double final_mass_kg = 0.0;
        double lap_time_degradation_s = 0.0;
        bool stopped_low_soc = false;
        bool stopped_out_of_fuel = false;
        double final_tire_temp_front_C = 0.0;
        double final_tire_temp_rear_C = 0.0;
        double peak_tire_temp_front_C = 0.0;
        double peak_tire_temp_rear_C = 0.0;
    };

    void validate_stint_config(const StintConfig& cfg);

    StintResult run_stint(
        const VehicleConfig& base_vehicle,
        const TrackConfig& track,
        const StintConfig& cfg
    );

    void export_stint_csv(
        const std::filesystem::path& path,
        const StintResult& result
    );
}