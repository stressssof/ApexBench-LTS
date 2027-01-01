#include "apexbench/stint.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <stdexcept>

#include "apexbench/io.hpp"
#include "apexbench/solver.hpp"




namespace apexbench {

    void validate_stint_config(const StintConfig& cfg) {
        if (cfg.laps == 0) {
            throw std::runtime_error("StintConfig: laps debe ser >= 1");
        }
        if (!std::isfinite(cfg.target_ds_m) || cfg.target_ds_m <= 0.0) {
            throw std::runtime_error("StintConfig: target_ds_m debe ser finito y mayor que 0");
        }
        if (!std::isfinite(cfg.grip_drop_per_lap) || cfg.grip_drop_per_lap < 0.0 || cfg.grip_drop_per_lap >= 0.25) {
            throw std::runtime_error("StintConfig: grip_drop_per_lap debe estar en [0, 0.25)");
        }
        if (!std::isfinite(cfg.grip_drop_per_kWh) || cfg.grip_drop_per_kWh < 0.0) {
            throw std::runtime_error("StintConfig: grip_drop_per_kWh debe ser >= 0");
        }
        if (!std::isfinite(cfg.min_grip_scale) || cfg.min_grip_scale <= 0.0 || cfg.min_grip_scale > 1.0) {
            throw std::runtime_error("StintConfig: min_grip_scale debe estar en (0, 1]");
        }
        if (!std::isfinite(cfg.initial_fuel_L) || cfg.initial_fuel_L < 0.0) {
            throw std::runtime_error("StintConfig: initial_fuel_L debe ser >= 0");
        }
        if (!std::isfinite(cfg.min_soc_cutoff) || cfg.min_soc_cutoff < 0.0 || cfg.min_soc_cutoff >= 1.0) {
            throw std::runtime_error("StintConfig: min_soc_cutoff debe estar en [0, 1)");
        }
    }

    StintResult run_stint(
        const VehicleConfig& base_vehicle,
        const TrackConfig& track,
        const StintConfig& cfg
    ) {
        validate_stint_config(cfg);

        const TrackGeometry base_geom = discretize_track(track, cfg.target_ds_m);
        const bool track_soc = (base_vehicle.energy_mode == EnergyMode::Electric && base_vehicle.battery_capacity_kWh > 0.0);
        const bool is_fuel = (base_vehicle.energy_mode == EnergyMode::Fuel);
        const bool track_thermal = base_vehicle.tire_thermal.enabled;
        const double min_vehicle_mass_kg = 0.5 * base_vehicle.mass_kg;

        StintResult out{};
        out.vehicle_name = base_vehicle.name;
        out.track_name = track.name;
        out.laps.reserve(cfg.laps);

        double current_soc = track_soc ? base_vehicle.initial_soc : 0.0;
        double min_soc_stint = current_soc;
        double burned_fuel_L = 0.0;
        double lap1_time_s = 0.0;
        double current_temp_front_C = track_thermal ? base_vehicle.tire_thermal.initial_temp_front_C : 0.0;
        double current_temp_rear_C = track_thermal ? base_vehicle.tire_thermal.initial_temp_rear_C : 0.0;
        double peak_temp_front_stint_C = current_temp_front_C;
        double peak_temp_rear_stint_C = current_temp_rear_C;

        for (std::size_t lap_idx = 0; lap_idx < cfg.laps; ++lap_idx) {
            if (track_soc && cfg.min_soc_cutoff > 0.0 && current_soc <= cfg.min_soc_cutoff) {
                out.stopped_low_soc = true;
                break;
            }
            if (is_fuel && cfg.initial_fuel_L > 0.0 && burned_fuel_L >= cfg.initial_fuel_L) {
                out.stopped_out_of_fuel = true;
                break;
            }

            const double raw_grip = 1.0 - cfg.grip_drop_per_lap * static_cast<double>(lap_idx) - cfg.grip_drop_per_kWh * out.total_energy_kWh;
            const double grip_mult = std::clamp(raw_grip, cfg.min_grip_scale, 1.0);

            VehicleConfig lap_vehicle = base_vehicle;
            if (track_soc) {
                lap_vehicle.initial_soc = current_soc;
            }
            if (track_thermal) {
                lap_vehicle.tire_thermal.initial_temp_front_C = current_temp_front_C;
                lap_vehicle.tire_thermal.initial_temp_rear_C = current_temp_rear_C;
            }
            if (is_fuel && cfg.update_fuel_mass) {
                const double fuel_mass_burned_kg = burned_fuel_L * base_vehicle.fuel_density_kg_per_L;
                lap_vehicle.mass_kg = std::max(min_vehicle_mass_kg, base_vehicle.mass_kg - fuel_mass_burned_kg);
            }

            TrackGeometry lap_geom = base_geom;
            if (std::abs(grip_mult - 1.0) > 1e-12) {
                for (TrackPoint& pt : lap_geom.points) {
                    pt.grip_scale *= grip_mult;
                }
            }

            const SimulationResult sim = solve_lap(lap_vehicle, track, lap_geom, cfg.model);
            const SimulationSummary& s = sim.summary;

            if (lap_idx == 0) {
                lap1_time_s = s.lap_time_s;
            }

            StintLapResult row{};
            row.lap_index = lap_idx + 1;
            row.grip_multiplier = grip_mult;
            row.start_mass_kg = lap_vehicle.mass_kg;
            row.lap_time_s = s.lap_time_s;
            row.delta_to_lap1_s = s.lap_time_s - lap1_time_s;
            row.avg_speed_kph = s.avg_speed_kph;
            row.peak_lat_g = s.peak_lat_g;
            row.energy_kWh = s.total_energy_kWh;
            row.regen_energy_kWh = s.regen_energy_kWh;
            row.net_energy_kWh = s.net_energy_kWh;
            row.fuel_used_L = s.fuel_used_L;
            row.start_soc = track_soc ? current_soc : 0.0;
            row.end_soc = s.final_soc;
            row.min_soc = s.min_soc;
            row.start_tire_temp_front_C = track_thermal ? current_temp_front_C : 0.0;
            row.end_tire_temp_front_C = track_thermal ? s.final_tire_temp_front_C : 0.0;
            row.start_tire_temp_rear_C = track_thermal ? current_temp_rear_C : 0.0;
            row.end_tire_temp_rear_C = track_thermal ? s.final_tire_temp_rear_C : 0.0;
            row.peak_tire_temp_front_C = track_thermal ? s.peak_tire_temp_front_C : 0.0;
            row.peak_tire_temp_rear_C = track_thermal ? s.peak_tire_temp_rear_C : 0.0;
            out.laps.push_back(row);

            if (track_thermal) {
                current_temp_front_C = s.final_tire_temp_front_C;
                current_temp_rear_C = s.final_tire_temp_rear_C;
                peak_temp_front_stint_C = std::max(peak_temp_front_stint_C, s.peak_tire_temp_front_C);
                peak_temp_rear_stint_C = std::max(peak_temp_rear_stint_C, s.peak_tire_temp_rear_C);
            }

            out.total_time_s += s.lap_time_s;
            out.total_distance_m += base_geom.total_length_m;
            out.total_energy_kWh += s.total_energy_kWh;
            out.total_regen_kWh += s.regen_energy_kWh;
            out.total_net_energy_kWh += s.net_energy_kWh;
            out.total_fuel_L += s.fuel_used_L;
            out.final_grip_multiplier = grip_mult;
            out.final_mass_kg = lap_vehicle.mass_kg;

            burned_fuel_L += s.fuel_used_L;
            if (track_soc) {
                current_soc = s.final_soc;
                min_soc_stint = std::min(min_soc_stint, s.min_soc);
                if (cfg.min_soc_cutoff > 0.0 && current_soc <= cfg.min_soc_cutoff) {
                    out.stopped_low_soc = true;
                    break;
                }
            }
            if (is_fuel && cfg.initial_fuel_L > 0.0 && burned_fuel_L >= cfg.initial_fuel_L) {
                out.stopped_out_of_fuel = true;
                break;
            }
        }

        out.completed_laps = out.laps.size();
        out.final_soc = current_soc;
        out.min_soc = min_soc_stint;
        out.final_tire_temp_front_C = current_temp_front_C;
        out.final_tire_temp_rear_C = current_temp_rear_C;
        out.peak_tire_temp_front_C = peak_temp_front_stint_C;
        out.peak_tire_temp_rear_C = peak_temp_rear_stint_C; 
        if (!out.laps.empty()) {
            out.lap_time_degradation_s = out.laps.back().lap_time_s - out.laps.front().lap_time_s;
        }
        return out;
    }

    void export_stint_csv(
        const std::filesystem::path& path,
        const StintResult& result
    ) {
        if (!path.parent_path().empty()) {
            std::filesystem::create_directories(path.parent_path());
        }
        std::ofstream out(path);
        if (!out.is_open()) {
            throw std::runtime_error("No se pudo crear el CSV de stint: " + path.string());
        }

        out << "lap,grip_multiplier,start_mass_kg,lap_time_s,delta_to_lap1_s,"
            << "avg_speed_kph,peak_lat_g,energy_kWh,regen_energy_kWh,net_energy_kWh,"
            << "fuel_used_L,start_soc,end_soc,min_soc,"
            << "start_tire_temp_front_C,end_tire_temp_front_C,"
            << "start_tire_temp_rear_C,end_tire_temp_rear_C,"
            << "peak_tire_temp_front_C,peak_tire_temp_rear_C\n";
        out << std::fixed << std::setprecision(6);

        for (const StintLapResult& r : result.laps) {
            out << r.lap_index << ','
                << r.grip_multiplier << ','
                << r.start_mass_kg << ','
                << r.lap_time_s << ','
                << r.delta_to_lap1_s << ','
                << r.avg_speed_kph << ','
                << r.peak_lat_g << ','
                << r.energy_kWh << ','
                << r.regen_energy_kWh << ','
                << r.net_energy_kWh << ','
                << r.fuel_used_L << ','
                << r.start_soc << ','
                << r.end_soc << ','
                << r.min_soc << ','
                << r.start_tire_temp_front_C << ','
                << r.end_tire_temp_front_C << ','
                << r.start_tire_temp_rear_C << ','
                << r.end_tire_temp_rear_C << ','
                << r.peak_tire_temp_front_C << ','
                << r.peak_tire_temp_rear_C << '\n';
        }

        out.flush();
        if (!out.good()) {
            throw std::runtime_error("Error al escribir el CSV de stint: " + path.string());
        }
    }
}