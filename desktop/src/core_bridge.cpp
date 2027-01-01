#include "core_bridge.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <exception>
#include <utility>

#include "apexbench/io.hpp"
#include "apexbench/solver.hpp"
#include "file_dialog.hpp"



namespace apex {
    namespace {
        std::string ascii_lower(std::string s) {
            std::transform(s.begin(), s.end(), s.begin(), [](unsigned char ch) {
                return static_cast<char>(std::tolower(ch));
            });
            return s;
        }
    }

    std::vector<std::filesystem::path> scan_json_files(
        const std::vector<std::filesystem::path>& dirs
    ) {
        std::vector<std::filesystem::path> out;
        for (const auto& dir : dirs) {
            std::error_code ec;
            if (!std::filesystem::exists(dir, ec) || !std::filesystem::is_directory(dir, ec)) {
                continue;
            }
            for (const auto& entry : std::filesystem::directory_iterator(dir, ec)) {
                if (!entry.is_regular_file(ec)) {
                    continue;
                }
                const std::string ext = ascii_lower(path_to_utf8(entry.path().extension()));
                if (ext == ".json") {
                    out.push_back(entry.path());
                }
            }
        }

        std::sort(
            out.begin(),
            out.end(),
            [](const std::filesystem::path& a, const std::filesystem::path& b) {
                return path_to_utf8(a.filename()) < path_to_utf8(b.filename());
            }
        );
        return out;
    }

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
    ) {
            out_error.clear();
            if (vehicle_path.empty() || track_path.empty()) {
                out_error = "Select both a vehicle JSON and a track JSON before running.";
                return false;
            }
            if (!std::isfinite(target_ds_m) || target_ds_m <= 0.0) {
                out_error = "Step size (ds) must be greater than 0 m.";
                return false;
            }

            try {
                const auto t0 = std::chrono::steady_clock::now();
                apexbench::VehicleConfig vehicle = apexbench::load_vehicle_json(vehicle_path);
                apexbench::TrackConfig track = apexbench::load_track_json(track_path);
                apexbench::TrackGeometry geometry = apexbench::discretize_track(track, target_ds_m);
                apexbench::SimulationResult result = apexbench::solve_lap(vehicle, track, geometry, model);
                const auto t1 = std::chrono::steady_clock::now();

                if (result.samples.empty()) {
                    out_error = "Solver returned zero telemetry samples.";
                    return false;
                }

                const std::size_t n = result.samples.size();
                TelemetryData tel{};
                tel.s_m.reserve(n);
                tel.time_s.reserve(n);
                tel.x_m.reserve(n);
                tel.y_m.reserve(n);
                tel.v_mps.reserve(n);
                tel.v_kph.reserve(n);
                tel.g_lat.reserve(n);
                tel.g_long.reserve(n);
                tel.g_total.reserve(n);
                tel.fz_fl_N.reserve(n);
                tel.fz_fr_N.reserve(n);
                tel.fz_rl_N.reserve(n);
                tel.fz_rr_N.reserve(n);
                tel.downforce_N.reserve(n);
                tel.drag_N.reserve(n);
                tel.alpha_front_deg.reserve(n);
                tel.alpha_rear_deg.reserve(n);
                tel.kappa_rear.reserve(n);
                tel.phase.reserve(n);
                tel.rpm.reserve(n);
                tel.gear.reserve(n);
                tel.power_kW.reserve(n);
                tel.energy_kWh.reserve(n);
                tel.banking_deg.reserve(n);
                tel.grade_deg.reserve(n);
                tel.elevation_m.reserve(n);
                tel.tire_temp_front_C.reserve(n);
                tel.tire_temp_rear_C.reserve(n);
                tel.tire_grip_front_mult.reserve(n);
                tel.tire_grip_rear_mult.reserve(n);

                bool any_fz = false;
                bool any_aero = false;
                bool any_drivetrain = false;
                bool any_elevation = false;
                bool any_thermal = false;
                for (const auto& smp : result.samples) {
                    tel.s_m.push_back(smp.s_m);
                    tel.time_s.push_back(smp.time_s);
                    tel.x_m.push_back(smp.x_m);
                    tel.y_m.push_back(smp.y_m);
                    tel.v_mps.push_back(smp.v_mps);
                    tel.v_kph.push_back(smp.v_kph);
                    tel.g_lat.push_back(smp.g_lat);
                    tel.g_long.push_back(smp.g_long);
                    tel.g_total.push_back(smp.g_total);
                    tel.fz_fl_N.push_back(smp.fz_fl_N);
                    tel.fz_fr_N.push_back(smp.fz_fr_N);
                    tel.fz_rl_N.push_back(smp.fz_rl_N);
                    tel.fz_rr_N.push_back(smp.fz_rr_N);
                    tel.downforce_N.push_back(smp.downforce_N);
                    tel.drag_N.push_back(smp.drag_N);
                    tel.alpha_front_deg.push_back(smp.alpha_front_deg);
                    tel.alpha_rear_deg.push_back(smp.alpha_rear_deg);
                    tel.kappa_rear.push_back(smp.kappa_rear);
                    tel.phase.push_back(smp.phase);
                    tel.rpm.push_back(smp.rpm);
                    tel.gear.push_back(static_cast<double>(smp.gear));
                    tel.power_kW.push_back(smp.power_kW);
                    tel.energy_kWh.push_back(smp.energy_kWh);
                    tel.banking_deg.push_back(smp.banking_deg);
                    tel.grade_deg.push_back(smp.grade_deg);
                    tel.elevation_m.push_back(smp.elevation_m);
                    tel.tire_temp_front_C.push_back(smp.tire_temp_front_C);
                    tel.tire_temp_rear_C.push_back(smp.tire_temp_rear_C);
                    tel.tire_grip_front_mult.push_back(smp.tire_grip_front_mult);
                    tel.tire_grip_rear_mult.push_back(smp.tire_grip_rear_mult);

                    if (std::abs(smp.fz_fl_N) > 0.0 || std::abs(smp.fz_fr_N) > 0.0 || std::abs(smp.fz_rl_N) > 0.0 || std::abs(smp.fz_rr_N) > 0.0) {
                        any_fz = true;
                    }
                    if (std::abs(smp.downforce_N) > 0.0 || std::abs(smp.drag_N) > 0.0) {
                        any_aero = true;
                    }
                    if (std::abs(smp.rpm) > 0.0 || smp.gear != 0 || std::abs(smp.power_kW) > 0.0 || std::abs(smp.energy_kWh) > 0.0) {
                        any_drivetrain = true;
                    }
                    if (std::abs(smp.grade_deg) > 1e-6 || std::abs(smp.elevation_m) > 1e-6) {
                        any_elevation = true;
                    }
                    if (std::abs(smp.tire_temp_front_C) > 1e-6 || std::abs(smp.tire_temp_rear_C) > 1e-6 || std::abs(smp.tire_grip_front_mult - 1.0) > 1e-6 || std::abs(smp.tire_grip_rear_mult - 1.0) > 1e-6) {
                        any_thermal = true;
                    }
                }

                tel.column_count = 0;
                tel.total_length_m = geometry.total_length_m;
                tel.lap_time_s = result.summary.lap_time_s;
                tel.has_wheel_loads = any_fz;
                tel.has_aero = any_aero;
                tel.has_pacejka = (vehicle.tire_model == apexbench::TireModelType::PacejkaCombined);
                tel.has_drivetrain = any_drivetrain;
                tel.has_track_profile = true;
                tel.has_elevation = any_elevation;
                tel.has_tire_thermal = true;
                tel.tire_thermal_active = vehicle.tire_thermal.enabled || any_thermal;

                const auto& sim = result.summary;
                RunSummary sum{};
                sum.loaded = true;
                sum.vehicle_name = vehicle.name;
                sum.track_name = track.name;
                sum.lap_time_s = sim.lap_time_s;
                sum.min_speed_kph = sim.min_speed_kph;
                sum.avg_speed_kph = sim.avg_speed_kph;
                sum.max_speed_kph = sim.max_speed_kph;
                sum.peak_lat_g = sim.peak_lat_g;
                sum.peak_accel_g = sim.peak_accel_g;
                sum.peak_brake_g = sim.peak_brake_g;
                sum.wheel_lift_events = static_cast<int>(sim.wheel_lift_events);
                sum.understeer_limit_fraction = sim.understeer_limit_fraction;
                sum.oversteer_limit_fraction = sim.oversteer_limit_fraction;
                sum.max_aero_iterations = sim.max_aero_iterations;
                sum.aero_non_converged_events = static_cast<int>(sim.aero_non_converged_events);
                sum.max_abs_alpha_front_deg = sim.max_abs_alpha_front_deg;
                sum.max_abs_alpha_rear_deg = sim.max_abs_alpha_rear_deg;
                sum.max_abs_kappa = sim.max_abs_kappa;
                sum.tire_saturated_events = static_cast<int>(sim.tire_saturated_events);
                sum.total_energy_kWh = sim.total_energy_kWh;
                sum.fuel_used_L = sim.fuel_used_L;
                sum.peak_rpm = sim.peak_rpm;
                sum.max_gear_used = sim.max_gear_used;
                sum.final_tire_temp_front_C = sim.final_tire_temp_front_C;
                sum.peak_tire_temp_front_C = sim.peak_tire_temp_front_C;
                sum.peak_tire_temp_rear_C = sim.peak_tire_temp_rear_C;
                sum.avg_tire_temp_front_C = sim.avg_tire_temp_front_C;
                sum.avg_tire_temp_rear_C = sim.avg_tire_temp_rear_C;
                sum.has_tire_thermal = vehicle.tire_thermal.enabled || std::abs(sim.final_tire_temp_front_C) > 1e-6 || std::abs(sim.final_tire_temp_rear_C) > 1e-6 || std::abs(sim.peak_tire_temp_front_C) > 1e-6 || std::abs(sim.peak_tire_temp_rear_C) > 1e-6;

                RunEntry run{};
                run.key = key;
                run.label = label;
                run.telemetry_file = path_to_utf8(vehicle_path.filename()) + " @ " + path_to_utf8(track_path.filename());
                run.summary_file = "in-memory";
                run.telemetry = std::move(tel);
                run.summary = std::move(sum);

                LiveRunArtifact art{};
                art.valid = true;
                art.vehicle = std::move(vehicle);
                art.track = std::move(track);
                art.geometry = std::move(geometry);
                art.result = std::move(result);
                art.target_ds_m = target_ds_m;
                art.elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

                out_artifact = std::move(art);
                out_run = std::move(run);
                return true;
            } catch (const std::exception& ex) {
                out_error = ex.what();
                return false;
            }
        
    }
}