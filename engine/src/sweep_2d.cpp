#include "apexbench/sweep_2d.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <exception>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "apexbench/io.hpp"
#include "apexbench/solver.hpp"




namespace apexbench {

    namespace {

        constexpr std::size_t kMaxGridPoints = 10000;

        void validate_axis_value(const SweepParameterInfo& info, double value, const char* axis_tag) {
            if (!std::isfinite(value)) {
                std::ostringstream oss;
                oss << "Sweep2D: valor no finito en eje " << axis_tag << " (" << info.id << ")";
                throw std::runtime_error(oss.str());
            }
            const bool low_ok = info.inclusive_min ? (value >= info.min_valid) : (value > info.min_valid);
            const bool high_ok = std::isinf(info.max_valid)
                ? true
                : (info.inclusive_max ? (value <= info.max_valid) : (value < info.max_valid));
            if (!low_ok || !high_ok) {
                std::ostringstream oss;
                oss << "Sweep2D: valor " << value << " fuera de rango valido en eje "
                    << axis_tag << " (" << info.id << ")";
                throw std::runtime_error(oss.str());
            }
        }

        void validate_axis(
            const SweepParameterInfo& info,
            double min_val,
            double max_val,
            std::size_t steps,
            const char* axis_tag
        ) {
            if (steps < 2) {
                std::ostringstream oss;
                oss << "Sweep2D: eje " << axis_tag << " requiere al menos 2 pasos";
                throw std::runtime_error(oss.str());
            }
            if (!std::isfinite(min_val) || !std::isfinite(max_val)) {
                std::ostringstream oss;
                oss << "Sweep2D: limites no finitos en eje " << axis_tag;
                throw std::runtime_error(oss.str());
            }
            if (min_val >= max_val) {
                std::ostringstream oss;
                oss << "Sweep2D: min debe ser menor que max en eje " << axis_tag;
                throw std::runtime_error(oss.str());
            }
            validate_axis_value(info, min_val, axis_tag);
            validate_axis_value(info, max_val, axis_tag);
        }

        bool is_ignored_in_point_mass(SweepParameter p) {
            return p == SweepParameter::LltdFront || p == SweepParameter::FrontWeightDist || p == SweepParameter::CgHeightM || p == SweepParameter::BrakeBiasFront ||
                p == SweepParameter::AeroBalanceFront || p == SweepParameter::DiffPreloadNm || p == SweepParameter::DiffTorqueBiasRatio || p == SweepParameter::RideHeightFrontMm ||
                p == SweepParameter::RideHeightRearMm;
        }

        void collect_axis_warnings(
            const VehicleConfig& base,
            SolverModel model,
            SweepParameter p,
            double min_val,
            double max_val,
            bool& warned_point_mass,
            std::vector<std::string>& warnings
        ) {
            if (model == SolverModel::PointMass && is_ignored_in_point_mass(p) && !warned_point_mass) {
                warnings.push_back(
                    "PointMass model ignores load transfer, balance, diff, and ride height parameters."
                );
                warned_point_mass = true;
            }
            if (p == SweepParameter::MaxPowerKw && base.powertrain_mode == PowertrainMode::TorqueCurve) {
                warnings.push_back(
                    "Vehicle uses TorqueCurve mode; max_power_W sweep may have little or no effect."
                );
            }
            if (p == SweepParameter::FinalDrive && base.powertrain_mode == PowertrainMode::ConstantPower) {
                warnings.push_back(
                    "Vehicle uses ConstantPower mode; final_drive has no effect on wheel force."
                );
            }
            if ((p == SweepParameter::DiffPreloadNm || p == SweepParameter::DiffTorqueBiasRatio) && base.diff_type != DiffType::Lsd) {
                warnings.push_back(
                    "Vehicle diff_type is not LSD; differential preload/bias changes have no effect."
                );
            }
            if (p == SweepParameter::MuLat && base.tire_model == TireModelType::PacejkaCombined && std::abs(base.pacejka_front.mu_lat - base.pacejka_rear.mu_lat) > 1e-6) {
                warnings.push_back(
                    "Both Pacejka axles receive the same mu_lat; use tire_grip_scale to preserve F/R offset."
                );
            }
            if (p == SweepParameter::Cl && (min_val < base.cl_min || max_val > base.cl_max)) {
                warnings.push_back("CL range extends outside [cl_min, cl_max]; dynamic aero will clamp cl_eff.");
            }
            if (p == SweepParameter::Cd && (min_val < base.cd_min || max_val > base.cd_max)) {
                warnings.push_back("CD range extends outside [cd_min, cd_max]; dynamic aero will clamp cd_eff.");
            }
            if (p == SweepParameter::AeroBalanceFront && (min_val < base.aero_balance_front_min || max_val > base.aero_balance_front_max)) {
                warnings.push_back(
                    "Aero balance range extends outside [min, max]; dynamic aero will clamp balance."
                );
            }
        }

        void collect_warnings_2d(
            const VehicleConfig& base,
            const Sweep2DConfig& config,
            std::vector<std::string>& warnings
        ) {
            bool warned_pm = false;
            collect_axis_warnings(
                base, config.model, config.x_parameter, config.x_min, config.x_max, warned_pm, warnings
            );
            collect_axis_warnings(
                base, config.model, config.y_parameter, config.y_min, config.y_max, warned_pm, warnings
            );

            const bool grip_and_mulat = (config.x_parameter == SweepParameter::TireGripScale && config.y_parameter == SweepParameter::MuLat) || (config.x_parameter == SweepParameter::MuLat && config.y_parameter == SweepParameter::TireGripScale);
            if (grip_and_mulat) {
                warnings.push_back(
                    "Combining tire_grip_scale and mu_lat: X is applied before Y (order-sensitive)."
                );
            }

            if (config.pareto_objective == ParetoObjective::MinFuel &&  base.energy_mode != EnergyMode::Fuel) {
                warnings.push_back(
                    "Pareto objective is MinFuel, but vehicle energy_mode is not Fuel."
                );
            }
        }

        double secondary_objective_value(const SimulationSummary& s, ParetoObjective obj) {
            return (obj == ParetoObjective::MinFuel) ? s.fuel_used_L : s.total_energy_kWh;
        }

        std::size_t resolve_thread_count(std::size_t requested, std::size_t total_points) {
            if (total_points <= 1) {
                return 1;
            }
            if (requested > 0) {
                return std::clamp<std::size_t>(requested, 1, std::min<std::size_t>(32, total_points));   
            }
            const unsigned int hw = std::thread::hardware_concurrency();
            const std::size_t detected = (hw == 0U) ? 1U : static_cast<std::size_t>(hw);
            return std::clamp<std::size_t>(detected, 1, std::min<std::size_t>(16, total_points));
        }

        void compute_pareto_front(Sweep2DResult& result) {
            result.pareto_indices.clear();
            std::vector<std::size_t> candidates;
            candidates.reserve(result.valid_count);

            for (std::size_t i = 0; i < result.points.size(); ++i) {
                Sweep2DPointResult& pt = result.points[i];
                pt.on_pareto_front = false;
                if (pt.ok && std::isfinite(pt.lap_time_s) && std::isfinite(pt.secondary_obj)) {
                    candidates.push_back(i);
                }
            }

            std::sort(candidates.begin(), candidates.end(), [&](std::size_t a, std::size_t b) {
                const auto& pa = result.points[a];
                const auto& pb = result.points[b];
                if (pa.lap_time_s != pb.lap_time_s) {
                    return pa.lap_time_s < pb.lap_time_s;
                }
                if (pa.secondary_obj != pb.secondary_obj) {
                    return pa.secondary_obj < pb.secondary_obj;
                }
               return a < b; 
            });

            constexpr double kEps = 1e-12;
            double min_obj2 = std::numeric_limits<double>::infinity();
            double last_lap = -std::numeric_limits<double>::infinity();
            double last_obj2 = std::numeric_limits<double>::infinity();

            for (const std::size_t idx : candidates) {
                const auto& pt = result.points[idx];
                const bool strictly_better_obj2 = (pt.secondary_obj < min_obj2 - kEps);
                const bool exact_tie = !result.pareto_indices.empty() && std::abs(pt.lap_time_s - last_lap) <= kEps && std::abs(pt.secondary_obj - last_obj2) <= kEps;

                if (result.pareto_indices.empty() || strictly_better_obj2 || exact_tie) {
                    result.points[idx].on_pareto_front = true;
                    result.pareto_indices.push_back(idx);
                    if (pt.secondary_obj < min_obj2) {
                        min_obj2 = pt.secondary_obj;
                    }
                    last_lap = pt.lap_time_s;
                    last_obj2 = pt.secondary_obj;
                }
            }
        }

        std::string csv_escape(std::string_view sv) {
            bool needs_quotes = false;
            for (const char ch : sv) {
                if (ch == ',' || ch == '"' || ch == '\n' || ch == '\r') {
                    needs_quotes = true;
                    break;
                }
            }
            if (!needs_quotes) {
                return std::string(sv);
            }
            std::string out;
            out.reserve(sv.size() + 2);
            out.push_back('"');
            for (const char ch : sv) {
                if (ch == '"') {
                    out.push_back('"');
                }
                out.push_back(ch);
            }
            out.push_back('"');
            return out;
        }
    }

    Sweep2DResult run_sweep_2d(
        const VehicleConfig& base_vehicle,
        const TrackConfig& track,
        const TrackGeometry& geometry,
        const Sweep2DConfig& config,
        const std::atomic<bool>* cancel_flag,
        std::atomic<std::size_t>* completed_count
    ) {
        if (config.x_parameter == config.y_parameter) {
            throw std::runtime_error("Sweep2D: x_parameter y y_parameter deben ser distintos");
        }
        const SweepParameterInfo& x_info = sweep_parameter_info(config.x_parameter);
        const SweepParameterInfo& y_info = sweep_parameter_info(config.y_parameter);
        validate_axis(x_info, config.x_min, config.x_max, config.x_steps, "X");
        validate_axis(y_info, config.y_min, config.y_max, config.y_steps, "Y");

        if (config.x_steps > kMaxGridPoints / config.y_steps) {
            throw std::runtime_error("Sweep2D: la grilla excede el limite maximo de 10000 puntos");
        }

        const std::size_t total_points = config.x_steps * config.y_steps;
        if (completed_count != nullptr) {
            completed_count->store(0, std::memory_order_relaxed);
        }

        Sweep2DResult result{};
        result.x_parameter = x_info.param;
        result.x_id = x_info.id;
        result.x_label = x_info.label;
        result.x_unit = x_info.unit;
        result.x_steps = config.x_steps;

        result.y_parameter = y_info.param;
        result.y_id = y_info.id;
        result.y_label = y_info.label;
        result.y_unit = y_info.unit;
        result.y_steps = config.y_steps;

        result.vehicle_name = base_vehicle.name;
        result.track_name = track.name;
        result.model = config.model;
        result.pareto_objective = config.pareto_objective;
        result.base_x_value = extract_sweep_parameter(base_vehicle, config.x_parameter);
        result.base_y_value = extract_sweep_parameter(base_vehicle, config.y_parameter);

        collect_warnings_2d(base_vehicle, config, result.warnings);

        result.x_values.resize(config.x_steps, 0.0);
        for (std::size_t ix = 0; ix < config.x_steps; ++ix) {
            const double t = static_cast<double>(ix) / static_cast<double>(config.x_steps - 1);
            result.x_values[ix] = config.x_min + (config.x_max - config.x_min) * t;
        }
        result.y_values.resize(config.y_steps, 0.0);
        for (std::size_t iy = 0; iy < config.y_steps; ++iy) {
            const double t = static_cast<double>(iy) / static_cast<double>(config.y_steps - 1);
            result.y_values[iy] = config.y_min + (config.y_max - config.y_min) * t;
        }

        result.points.resize(total_points);
        for (std::size_t iy = 0; iy < config.y_steps; ++iy) {
            for (std::size_t ix = 0; ix < config.x_steps; ++ix) {
                const std::size_t flat = iy * config.x_steps + ix;
                Sweep2DPointResult& pt = result.points[flat];
                pt.flat_index = flat;
                pt.x_index = ix;
                pt.y_index = iy;
                pt.x_value = result.x_values[ix];
                pt.y_value = result.y_values[iy];
            }
        }

        const SimulationResult base_sim = solve_lap(base_vehicle, track, geometry, config.model);
        result.base_lap_time_s = base_sim.summary.lap_time_s;
        result.base_secondary_obj = secondary_objective_value(base_sim.summary, config.pareto_objective);

        if (cancel_flag != nullptr && cancel_flag->load(std::memory_order_relaxed)) {
            result.cancelled = true;
            return result;
        }

        result.threads_used = resolve_thread_count(config.threads, total_points);
        std::atomic<std::size_t> next_index{0};
        std::atomic<bool> saw_cancel{false};

        auto worker = [&]() {
            for (;;) {
                if (cancel_flag != nullptr && cancel_flag->load(std::memory_order_relaxed)) {
                    saw_cancel.store(true, std::memory_order_relaxed);
                    break;
                }
                const std::size_t idx = next_index.fetch_add(1, std::memory_order_relaxed);
                if (idx >= total_points) {
                    break;
                }

                Sweep2DPointResult& pt = result.points[idx];
                try {
                    VehicleConfig cand = base_vehicle;
                    apply_sweep_parameter(cand, config.x_parameter, pt.x_value);
                    apply_sweep_parameter(cand, config.y_parameter, pt.y_value);
                    const SimulationResult sim = solve_lap(cand, track, geometry, config.model);
                    pt.ok = true;
                    pt.summary = sim.summary;
                    pt.lap_time_s = sim.summary.lap_time_s;
                    pt.delta_lap_time_s = pt.lap_time_s - result.base_lap_time_s;
                    pt.secondary_obj = secondary_objective_value(sim.summary, config.pareto_objective);
                } catch (const std::exception& ex) {
                    pt.ok = false;
                    pt.error = ex.what();
                }

                if (completed_count != nullptr) {
                    completed_count->fetch_add(1, std::memory_order_relaxed);
                }
            }
        };

        if (result.threads_used <= 1) {
            worker();
        } else {
            std::vector<std::thread> pool;
            pool.reserve(result.threads_used);
            for (std::size_t t = 0; t < result.threads_used; ++t) {
                pool.emplace_back(worker);
            }
            for (std::thread& th : pool) {
                if (th.joinable()) {
                    th.join();
                }
            }
        }

        result.cancelled = saw_cancel.load(std::memory_order_relaxed);

        double best_time = std::numeric_limits<double>::infinity();
        double worst_time = -std::numeric_limits<double>::infinity();
        for (std::size_t i = 0; i < total_points; ++i) {
            const Sweep2DPointResult& pt = result.points[i];
            if (pt.ok) {
                ++result.valid_count;
                if (pt.lap_time_s < best_time) {
                    best_time = pt.lap_time_s;
                    result.best_index = i;
                }
                if (pt.lap_time_s > worst_time) {
                    worst_time = pt.lap_time_s;
                    result.worst_index = i;
                }
            } else if (!pt.error.empty()) {
                result.warnings.push_back(
                    "Cell (" + std::to_string(pt.x_index) + ", " + std::to_string(pt.y_index) + ") failed: " + pt.error
                );
            }
        }

        if (result.valid_count == 0) {
            if (result.cancelled) {
                return result;
            }
            throw std::runtime_error("Sweep2D: todos los puntos de la grilla fallaron");
        }

        result.min_lap_time_s = best_time;
        result.max_lap_time_s = worst_time;
        compute_pareto_front(result);
        return result;
    }

    Sweep2DResult run_sweep_2d(
        const VehicleConfig& base_vehicle,
        const TrackConfig& track,
        const Sweep2DConfig& config,
        const std::atomic<bool>* cancel_flag,
        std::atomic<std::size_t>* completed_count
    ) {
        if (!std::isfinite(config.target_ds_m) || config.target_ds_m <= 0.0) {
            throw std::runtime_error("Sweep2D: target_ds_m debe ser finito y > 0");
        }
        const TrackGeometry geometry = discretize_track(track, config.target_ds_m);
        return run_sweep_2d(base_vehicle, track, geometry, config, cancel_flag, completed_count);
    }

    void export_sweep_2d_csv(
        const std::filesystem::path& path,
        const Sweep2DResult& result
    ) {
        if (!path.parent_path().empty()) {
            std::filesystem::create_directories(path.parent_path());
        }
        std::ofstream out(path);
        if (!out.is_open()) {
            throw std::runtime_error("No se pudo escribir CSV de barrido 2D: " + path.string());
        }

        out << "flat_index,x_index,y_index,x_parameter,x_value,y_parameter,y_value,"
               "ok,on_pareto_front,lap_time_s,delta_lap_time_s,secondary_obj,"
               "avg_speed_kph,max_speed_kph,min_speed_kph,"
               "peak_lat_g,peak_accel_g,peak_brake_g,"
               "understeer_limit_fraction,oversteer_limit_fraction,"
               "wheel_lift_events,tire_saturated_events,"
               "min_wheel_load_N,max_wheel_load_N,"
               "total_energy_kWh,fuel_used_L,peak_rpm,max_gear_used,error\n";
        out << std::fixed;

        for (const Sweep2DPointResult& p : result.points) {
            out << p.flat_index << ','
                << p.x_index << ','
                << p.y_index << ','
                << csv_escape(result.x_id) << ','
                << std::setprecision(6) << p.x_value << ','
                << csv_escape(result.y_id) << ','
                << std::setprecision(6) << p.y_value << ','
                << (p.ok ? 1 : 0) << ','
                << (p.on_pareto_front ? 1 : 0) << ',';
            if (p.ok) {
                const SimulationSummary& s = p.summary;
                out << std::setprecision(6) << p.lap_time_s << ','
                    << p.delta_lap_time_s << ','
                    << p.secondary_obj << ','
                    << std::setprecision(3) << s.avg_speed_kph << ','
                    << s.max_speed_kph << ','
                    << s.min_speed_kph << ','
                    << std::setprecision(4) << s.peak_lat_g << ','
                    << s.peak_accel_g << ','
                    << s.peak_brake_g << ','
                    << s.understeer_limit_fraction << ','
                    << s.oversteer_limit_fraction << ','
                    << s.wheel_lift_events << ','
                    << s.tire_saturated_events << ','
                    << std::setprecision(2) << s.min_wheel_load_N << ','
                    << s.max_wheel_load_N << ','
                    << std::setprecision(5) << s.total_energy_kWh << ','
                    << s.fuel_used_L << ','
                    << std::setprecision(1) << s.peak_rpm << ','
                    << s.max_gear_used << ',';
            } else {
                out << ",,,,,,,,,,,,,,,,,,,";
            }
            out << csv_escape(p.error) << '\n';
        }

        out.flush();
        if (!out.good()) {
            throw std::runtime_error("Error al volcar CSV de barrido 2D: " + path.string());
        }
    }
}