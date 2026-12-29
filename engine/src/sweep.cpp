#include "apexbench/sweep.hpp"

#include <algorithm>
#include <array>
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

#include "apexbench/io.hpp"
#include "apexbench/solver.hpp"

namespace apexbench {

    namespace {

        constexpr double kInf = std::numeric_limits<double>::infinity();

        constexpr std::array<SweepParameterInfo, 16> kSweepParams = {{
            {SweepParameter::LltdFront,           "lltd_front",             "LLTD Front",           "-",  0.0, 1.0,  false, false},
            {SweepParameter::FrontWeightDist,     "front_weight_dist",      "Front Weight Dist",    "-",  0.0, 1.0,  false, false},
            {SweepParameter::CgHeightM,           "cg_height_m",            "CG Height",            "m",  0.0, kInf, false, false},
            {SweepParameter::MassKg,              "mass_kg",                "Vehicle Mass",         "kg", 0.0, kInf, false, false},
            {SweepParameter::BrakeBiasFront,      "brake_bias_front",       "Brake Bias Front",     "-",  0.0, 1.0,  false, false},
            {SweepParameter::Cl,                  "cl",                     "Downforce Coeff (Cl)", "-",  0.0, kInf, true,  false},
            {SweepParameter::Cd,                  "cd",                     "Drag Coeff (Cd)",      "-",  0.0, kInf, true,  false},
            {SweepParameter::AeroBalanceFront,    "aero_balance_front",     "Aero Balance Front",   "-",  0.0, 1.0,  true,  true},
            {SweepParameter::TireGripScale,       "tire_grip_scale",        "Tire Grip Scale",      "x",  0.0, kInf, false, false},
            {SweepParameter::MuLat,               "mu_lat",                 "Peak Mu Lat",          "-",  0.0, kInf, false, false},
            {SweepParameter::MaxPowerKw,          "max_power_kw",           "Max Power",            "kW", 0.0, kInf, false, false},
            {SweepParameter::FinalDrive,          "final_drive",            "Final Drive Ratio",    "-",  0.0, kInf, false, false},
            {SweepParameter::DiffPreloadNm,       "diff_preload_nm",        "Diff Preload",         "Nm", 0.0, kInf, true,  false},
            {SweepParameter::DiffTorqueBiasRatio, "diff_torque_bias_ratio", "Diff Torque Bias",     "-",  1.0, kInf, true,  false},
            {SweepParameter::RideHeightFrontMm,   "ride_height_front_mm",   "Ride Height Front",    "mm", 0.0, kInf, false, false},
            {SweepParameter::RideHeightRearMm,    "ride_height_rear_mm",    "Ride Height Rear",     "mm", 0.0, kInf, false, false}
        }};

        void validate_parameter_value(const SweepParameterInfo& info, double value) {
            if (!std::isfinite(value)) {
                throw std::runtime_error(
                    std::string("Sweep: valor no finito para ") + info.id
                );
            }
            const bool low_ok = info.inclusive_min ? (value >= info.min_valid) : (value > info.min_valid);
            const bool high_ok = std::isinf(info.max_valid)
                ? true
                : (info.inclusive_max ? (value <= info.max_valid) : (value < info.max_valid));
            if (!low_ok || !high_ok) {
                std::ostringstream oss;
                oss << "Sweep: valor " << value << " fuera de rango valido para " << info.id;
                throw std::runtime_error(oss.str());
            }
        }

        void validate_sweep_config(const Sweep1DConfig& config, const SweepParameterInfo& info) {
            if (config.steps < 2) {
                throw std::runtime_error("Sweep: se requieren al menos 2 pasos (steps >= 2)");
            }
            if (!std::isfinite(config.min_value) || !std::isfinite(config.max_value)) {
                throw std::runtime_error("Sweep: min_value y max_value deben ser finitos");
            }
            if (config.min_value >= config.max_value) {
                throw std::runtime_error("Sweep: min_value debe ser estrictamente menor que max_value");
            }
            validate_parameter_value(info, config.min_value);
            validate_parameter_value(info, config.max_value);
        }

        void collect_warnings(
            const VehicleConfig& base,
            const Sweep1DConfig& config,
            std::vector<std::string>& warnings
        ) {
            const SweepParameter p = config.parameter;
            if (config.model == SolverModel::PointMass && (p == SweepParameter::LltdFront || p == SweepParameter::FrontWeightDist || p == SweepParameter::CgHeightM ||
                p == SweepParameter::BrakeBiasFront || p == SweepParameter::AeroBalanceFront || p == SweepParameter::DiffPreloadNm ||  p == SweepParameter::DiffTorqueBiasRatio ||
                p == SweepParameter::RideHeightFrontMm || p == SweepParameter::RideHeightRearMm)) {
                    warnings.push_back(
                        "PointMass model ignores load transfer, balance, diff, and ride height parameters."
                    );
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
            if (p == SweepParameter::Cl && (config.min_value < base.cl_min || config.max_value > base.cl_max)) {
                warnings.push_back("Sweep range extends outside [cl_min, cl_max]; dynamic aero will clamp cl_eff.");
            }
            if (p == SweepParameter::Cd && (config.min_value < base.cd_min || config.max_value > base.cd_max)) {
                warnings.push_back("Sweep range extends outside [cd_min, cd_max]; dynamic aero will clamp cd_eff.");
            }
            if (p == SweepParameter::AeroBalanceFront && (config.min_value < base.aero_balance_front_min || config.max_value > base.aero_balance_front_max)) {
                warnings.push_back(
                    "Sweep range extends outside [aero_balance_front_min, aero_balance_front_max]; dynamic aero will clamp balance."
                );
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

    std::span<const SweepParameterInfo> all_sweep_parameters() {
        return std::span<const SweepParameterInfo>(kSweepParams.data(), kSweepParams.size());
    }

    const SweepParameterInfo& sweep_parameter_info(SweepParameter param) {
        for (const SweepParameterInfo& info : kSweepParams) {
            if (info.param == param) {
                return info;
            }
        }
        throw std::runtime_error("Sweep: parametro no reconocido");
    }

    SweepParameter parse_sweep_parameter(const std::string& id) {
        for (const SweepParameterInfo& info : kSweepParams) {
            if (id == info.id) {
                return info.param;
            }
        }
        throw std::runtime_error("Sweep: id de parametro desconocido: " + id);
    }

    double extract_sweep_parameter(const VehicleConfig& vehicle, SweepParameter param) {
        switch (param) {
            case SweepParameter::LltdFront:
                return vehicle.lltd_front;
            case SweepParameter::FrontWeightDist:
                return vehicle.front_weight_dist;
            case SweepParameter::CgHeightM:
                return vehicle.cg_height_m;
            case SweepParameter::MassKg:
                return vehicle.mass_kg;
            case SweepParameter::BrakeBiasFront:
                return vehicle.brake_bias_front;
            case SweepParameter::Cl:
                return vehicle.cl;
            case SweepParameter::Cd:
                return vehicle.cd;
            case SweepParameter::AeroBalanceFront:
                return vehicle.aero_balance_front;
            case SweepParameter::TireGripScale:
                return 1.0;
            case SweepParameter::MuLat:
                if (vehicle.tire_model == TireModelType::PacejkaCombined) {
                    return 0.5 * (vehicle.pacejka_front.mu_lat + vehicle.pacejka_rear.mu_lat);
                }
                return vehicle.mu_lat;
            case SweepParameter::MaxPowerKw:
                return vehicle.max_power_W * 0.001;
            case SweepParameter::FinalDrive:
                return vehicle.final_drive;
            case SweepParameter::DiffPreloadNm:
                return vehicle.diff_preload_Nm;
            case SweepParameter::DiffTorqueBiasRatio:
                return vehicle.diff_torque_bias_ratio;
            case SweepParameter::RideHeightFrontMm:
                return vehicle.ride_height_front_static_m * 1000.0;
            case SweepParameter::RideHeightRearMm:
                return vehicle.ride_height_rear_static_m * 1000.0;
        }
        throw std::runtime_error("Sweep: parametro no reconocido en extract_sweep_parameter");
    }

    void apply_sweep_parameter(VehicleConfig& vehicle, SweepParameter param, double value) {
        const SweepParameterInfo& info = sweep_parameter_info(param);
        validate_parameter_value(info, value);

        switch (param) {
            case SweepParameter::LltdFront:
                vehicle.lltd_front = value;
                return;
            case SweepParameter::FrontWeightDist:
                vehicle.front_weight_dist = value;
                return;
            case SweepParameter::CgHeightM:
                vehicle.cg_height_m = value;
                return;
            case SweepParameter::MassKg:
                vehicle.mass_kg = value;
                return;
            case SweepParameter::BrakeBiasFront:
                vehicle.brake_bias_front = value;
                return;
            case SweepParameter::Cl:
                vehicle.cl = value;
                return;
            case SweepParameter::Cd:
                vehicle.cd = value;
                return;
            case SweepParameter::AeroBalanceFront:
                vehicle.aero_balance_front = value;
                return;
            case SweepParameter::TireGripScale:
                vehicle.mu_lat *= value;
                vehicle.mu_long_accel *= value;
                vehicle.mu_long_brake *= value;
                vehicle.pacejka_front.mu_lat *= value;
                vehicle.pacejka_front.mu_long_accel *= value;
                vehicle.pacejka_front.mu_long_brake *= value;
                vehicle.pacejka_rear.mu_lat *= value;
                vehicle.pacejka_rear.mu_long_accel *= value;
                vehicle.pacejka_rear.mu_long_brake *= value;
                return;
            case SweepParameter::MuLat:
                vehicle.mu_lat = value;
                if (vehicle.tire_model == TireModelType::PacejkaCombined) {
                    vehicle.pacejka_front.mu_lat = value;
                    vehicle.pacejka_rear.mu_lat = value;
                }
                return;
            case SweepParameter::MaxPowerKw:
                vehicle.max_power_W = value * 1000.0;
                return;
            case SweepParameter::FinalDrive:
                vehicle.final_drive = value;
                return;
            case SweepParameter::DiffPreloadNm:
                vehicle.diff_preload_Nm = value;
                return;
            case SweepParameter::DiffTorqueBiasRatio:
                vehicle.diff_torque_bias_ratio = value;
                return;
            case SweepParameter::RideHeightFrontMm:
                vehicle.ride_height_front_static_m = value * 0.001;
                return;
            case SweepParameter::RideHeightRearMm:
                vehicle.ride_height_rear_static_m = value * 0.001;
                return;
        }
        throw std::runtime_error("Sweep: parametro no reconocido en apply_sweep_parameter");
    }

    void suggested_sweep_range(
        const VehicleConfig& base_vehicle,
        SweepParameter param,
        double& out_min,
        double& out_max
    ) {
        const double base_val = extract_sweep_parameter(base_vehicle, param);
        switch (param) {
            case SweepParameter::LltdFront:
                out_min = std::max(0.20, base_val - 0.15);
                out_max = std::min(0.80, base_val + 0.15);
                break;
            case SweepParameter::FrontWeightDist:
                out_min = std::max(0.30, base_val - 0.08);
                out_max = std::min(0.70, base_val + 0.08);
                break;
            case SweepParameter::CgHeightM:
                out_min = std::max(0.10, base_val - 0.08);
                out_max = base_val + 0.08;
                break;
            case SweepParameter::MassKg:
                out_min = std::max(50.0, base_val * 0.85);
                out_max = base_val * 1.15;
                break;
            case SweepParameter::BrakeBiasFront:
                out_min = std::max(0.40, base_val - 0.12);
                out_max = std::min(0.85, base_val + 0.12);
                break;
            case SweepParameter::Cl:
                out_min = std::max(0.0, base_val - 1.0);
                out_max = std::max(out_min + 1.0, base_val + 1.0);
                break;
            case SweepParameter::Cd:
                out_min = std::max(0.0, base_val - 0.4);
                out_max = std::max(out_min + 0.4, base_val + 0.4);
                break;
            case SweepParameter::AeroBalanceFront:
                out_min = std::max(0.05, base_val - 0.15);
                out_max = std::min(0.95, base_val + 0.15);
                break;
            case SweepParameter::TireGripScale:
                out_min = 0.85;
                out_max = 1.15;
                break;
            case SweepParameter::MuLat:
                out_min = std::max(0.50, base_val - 0.25);
                out_max = base_val + 0.25;
                break;
            case SweepParameter::MaxPowerKw:
                out_min = std::max(10.0, base_val * 0.80);
                out_max = std::max(out_min + 10.0, base_val * 1.20);
                break;
            case SweepParameter::FinalDrive:
                out_min = std::max(1.0, base_val * 0.85);
                out_max = std::max(out_min + 0.5, base_val * 1.15);
                break;
            case SweepParameter::DiffPreloadNm:
                out_min = 0.0;
                out_max = std::max(60.0, base_val * 2.0);
                break;
            case SweepParameter::DiffTorqueBiasRatio:
                out_min = 1.0;
                out_max = std::max(3.5, base_val + 1.5);
                break;
            case SweepParameter::RideHeightFrontMm:
            case SweepParameter::RideHeightRearMm: {
                const double safe_base = std::max(20.0, base_val);
                out_min = std::max(5.0, safe_base - 10.0);
                out_max = safe_base + 10.0;
                break;
            }
        }
        if (out_min >= out_max) {
            out_max = out_min + 0.1;
        }
    }

    Sweep1DResult run_sweep_1d(
        const VehicleConfig& base_vehicle,
        const TrackConfig& track,
        const TrackGeometry& geometry,
        const Sweep1DConfig& config
    ) {
        const SweepParameterInfo& info = sweep_parameter_info(config.parameter);
        validate_sweep_config(config, info);

        Sweep1DResult result{};
        result.parameter = info.param;
        result.parameter_id = info.id;
        result.parameter_label = info.label;
        result.parameter_unit = info.unit;
        result.vehicle_name = base_vehicle.name;
        result.track_name = track.name;
        result.model = config.model;
        result.base_param_value = extract_sweep_parameter(base_vehicle, config.parameter);

        collect_warnings(base_vehicle, config, result.warnings);

        const SimulationResult base_sim = solve_lap(base_vehicle, track, geometry, config.model);
        result.base_lap_time_s = base_sim.summary.lap_time_s;

        result.points.reserve(config.steps);
        double best_time = std::numeric_limits<double>::infinity();
        double worst_time = -std::numeric_limits<double>::infinity();

        for (std::size_t i = 0; i < config.steps; ++i) {
            const double t = static_cast<double>(i) / static_cast<double>(config.steps - 1);
            const double val = config.min_value + (config.max_value - config.min_value) * t;

            SweepPointResult pt{};
            pt.step_index = i;
            pt.value = val;

            try {
                VehicleConfig cand = base_vehicle;
                apply_sweep_parameter(cand, config.parameter, val);
                const SimulationResult sim = solve_lap(cand, track, geometry, config.model);
                pt.ok = true;
                pt.summary = sim.summary;
                pt.lap_time_s = sim.summary.lap_time_s;
                pt.delta_lap_time_s = pt.lap_time_s - result.base_lap_time_s;

                if (pt.lap_time_s < best_time) {
                    best_time = pt.lap_time_s;
                    result.best_index = i;
                }
                if (pt.lap_time_s > worst_time) {
                    worst_time = pt.lap_time_s;
                    result.worst_index = i;
                }
                ++result.valid_count;
            } catch (const std::exception& ex) {
                pt.ok = false;
                pt.error = ex.what();
                result.warnings.push_back(
                    "Step " + std::to_string(i + 1) + " (" + std::to_string(val) + ") failed: " + ex.what()
                );
            }

            result.points.push_back(std::move(pt));
        }

        if (result.valid_count == 0) {
            throw std::runtime_error("Sweep: todos los puntos del barrido fallaron");
        }
        result.min_lap_time_s = best_time;
        result.max_lap_time_s = worst_time;
        return result;
    }

    Sweep1DResult run_sweep_1d(
        const VehicleConfig& base_vehicle,
        const TrackConfig& track,
        const Sweep1DConfig& config
    ) {
        if (!std::isfinite(config.target_ds_m) || config.target_ds_m <= 0.0) {
            throw std::runtime_error("Sweep: target_ds_m debe ser finito y > 0");
        }
        const TrackGeometry geometry = discretize_track(track, config.target_ds_m);
        return run_sweep_1d(base_vehicle, track, geometry, config);
    }

    void export_sweep_1d_csv(
        const std::filesystem::path& path,
        const Sweep1DResult& result
    ) {
        if (!path.parent_path().empty()) {
            std::filesystem::create_directories(path.parent_path());
        }
        std::ofstream out(path);
        if (!out.is_open()) {
            throw std::runtime_error("No se pudo escribir CSV de barrido: " + path.string());
        }

        out << "step_index,parameter,value,ok,lap_time_s,delta_lap_time_s,"
               "avg_speed_kph,max_speed_kph,min_speed_kph,"
               "peak_lat_g,peak_accel_g,peak_brake_g,"
               "understeer_limit_fraction,oversteer_limit_fraction,"
               "wheel_lift_events,tire_saturated_events,"
               "min_wheel_load_N,max_wheel_load_N,"
               "total_energy_kWh,fuel_used_L,peak_rpm,max_gear_used,error\n";

        out << std::fixed;
        for (const SweepPointResult& p : result.points) {
            out << p.step_index << ','
                << csv_escape(result.parameter_id) << ','
                << std::setprecision(6) << p.value << ','
                << (p.ok ? 1 : 0) << ',';
            if (p.ok) {
                const SimulationSummary& s = p.summary;
                out << std::setprecision(6) << p.lap_time_s << ','
                    << p.delta_lap_time_s << ','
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
                out << ",,,,,,,,,,,,,,,,,,";
            }
            out << csv_escape(p.error) << '\n';
        }

        out.flush();
        if (!out.good()) {
            throw std::runtime_error("Error al volcar CSV de barrido: " + path.string());
        }
    }
}









