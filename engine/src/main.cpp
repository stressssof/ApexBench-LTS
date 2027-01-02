#include <cmath>
#include <cstddef>
#include <exception>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>

#include "apexbench/io.hpp"
#include "apexbench/solver.hpp"
#include "apexbench/tire_model.hpp"
#include "apexbench/types.hpp"
#include "cli_subcommands.hpp"

namespace {

    struct CliOptions {
        std::filesystem::path vehicle_path = "data/vehicles/fsae_baseline.json";
        std::filesystem::path track_path = "data/tracks/oval_test.json";
        std::filesystem::path out_csv = "output/track_discretized.csv";
        std::filesystem::path out_telemetry = "output/telemetry.csv";
        std::filesystem::path out_json = "output/summary.json";
        std::filesystem::path export_tire_curve{};
        apexbench::SolverModel model = apexbench::SolverModel::LoadTransfer;
        double target_ds_m = 1.0;
        bool show_help = false;
        bool thermal_converge = false;
        int thermal_max_laps = 15;
        double thermal_tol_C = 0.25;
    };

    double parse_positive_double(const std::string& raw, const std::string& flag) {
        std::size_t consumed = 0;
        const double value = std::stod(raw, &consumed);
        if (consumed != raw.size() || !std::isfinite(value) || value <= 0.0) {
            throw std::runtime_error("Valor invalido para " + flag + ": " + raw);
        }
        return value;
    }

    int parse_positive_int(const std::string& raw, const std::string& flag) {
        std::size_t consumed = 0;
        const int value = std::stoi(raw, &consumed);
        if (consumed != raw.size() || value <= 0) {
            throw std::runtime_error("Valor entero positivo invalido para " + flag + ": '" + raw + "'");
        }
        return value;
    }

    apexbench::SolverModel parse_model(const std::string& raw) {
        if (raw == "point_mass") {
            return apexbench::SolverModel::PointMass;
        }
        if (raw == "load_transfer") {
            return apexbench::SolverModel::LoadTransfer;
        }
        throw std::runtime_error(
            "Modelo invalido '" + raw + "' (usa point_mass o load_transfer)"
        );
    }

    CliOptions parse_args(int argc, char* argv[]) {
        CliOptions opts{};

        for (int i = 1; i < argc; ++i) {
            const std::string arg = argv[i];
            if (arg == "--help" || arg == "-h") {
                opts.show_help = true;
                return opts;
            }
            if (arg == "--thermal-converge") {
                opts.thermal_converge = true;
                continue;
            }
            if (i + 1 >= argc) {
                throw std::runtime_error("Falta el valor para la opcion: " + arg);
            }

            const std::string val = argv[++i];
            if (arg == "--vehicle") {
                opts.vehicle_path = val;
            } else if (arg == "--track") {
                opts.track_path = val;
            } else if (arg == "--model") {
                opts.model = parse_model(val);
            }else if (arg == "--ds") {
                opts.target_ds_m = parse_positive_double(val, arg);
            } else if (arg == "--out-csv") {
                opts.out_csv = val;
            } else if (arg == "--out-telemetry") {
                opts.out_telemetry = val;
            } else if (arg == "--out-json") {
                opts.out_json = val;
            } else if (arg == "--export-tire-curve") {
                opts.export_tire_curve = val;
            } else if (arg == "--thermal-max-laps") {
                opts.thermal_max_laps = parse_positive_int(val, arg);
            } else if (arg == "--thermal-tol") {
                opts.thermal_tol_C = parse_positive_double(val, arg);
            } else {
                throw std::runtime_error("Opcion desconocida: " + arg);
            }
        }

        return opts;
    }

    void print_help() {
        std::cout
            << "ApexBench-LTS Engine (punto-masa 3 pasadas)\n"
            << "Uso:\n"
            << "  apexbench_engine [opciones]\n\n"
            << "Opciones:\n"
            << "  --vehicle <ruta>        JSON del vehiculo (default: data/vehicles/fsae_baseline.json)\n"
            << "  --track <ruta>          JSON del circuito (default: data/tracks/oval_test.json)\n"
            << "  --model <nombre>        point_mass | load_transfer (default: load_transfer)\n"
            << "  --ds <metros>           Paso objetivo de discretizacion (default: 1.0)\n"
            << "  --out-csv <ruta>        CSV de pista discretizada (default: output/track_discretized.csv)\n"
            << "  --out-telemetry <ruta>  CSV de telemetria LTS (default: output/telemetry.csv)\n"
            << "  --out-json <ruta>       JSON de resumen (default: output/summary.json)\n"
            << "  --export-tire-curve <ruta>  CSV de curvas Pacejka (requiere pacejka_combined)\n"
            << "  --thermal-converge      Converge temperatura inicial/final entre vueltas (flying lap)\n"
            << "  --thermal-max-laps <N>  Maximo de vueltas para convergencia termica (default: 15)\n"
            << "  --thermal-tol <C>       Tolerancia |T_end - T_start| en C (default: 0.25)\n"
            << "  --help, -h              Muestra esta ayuda\n"
            << "\nSubcomandos:\n"
            << "  sweep     Barrido parametrico 1D (--help para opciones)\n"
            << "  sweep2d   Barrido 2D multihilo + Pareto (--help para opciones)\n"
            << "  sector    Analisis y comparacion por sectores (--help para opciones)\n"
            << "  import    Importar XY CSV / GPS CSV / GPX a JSON (--help para opciones)\n"
            << "  stint     Simulacion multi-vuelta con degradacion y SOC (--help para opciones)\n";

    }

} 

int main(int argc, char* argv[]) {
    try {

        if (argc >= 2) {
            const std::string_view cmd = argv[1];
            if (cmd == "sweep") {
                return apexbench::cli::run_sweep_cli(argc, argv);
            }
            if (cmd == "sweep2d") {
                return apexbench::cli::run_sweep2d_cli(argc, argv);
            }
            if (cmd == "sector") {
                return apexbench::cli::run_sector_cli(argc, argv);
            }
            if (cmd == "import") {
                return apexbench::cli::run_import_cli(argc, argv);
            }
            if (cmd == "stint") {
                return apexbench::cli::run_stint_cli(argc, argv);
            }
        }

        const CliOptions opts = parse_args(argc, argv);
        if (opts.show_help) {
            print_help();
            return 0;
        }

        const apexbench::VehicleConfig vehicle = apexbench::load_vehicle_json(opts.vehicle_path);
        if (!opts.export_tire_curve.empty()) {
            apexbench::export_tire_curves_csv(opts.export_tire_curve, vehicle);
            std::cout << "Curvas Pacejka: " << opts.export_tire_curve.string() << '\n';
        }
        const apexbench::TrackConfig track = apexbench::load_track_json(opts.track_path);
        const apexbench::TrackGeometry geometry = apexbench::discretize_track(track, opts.target_ds_m);
        
        apexbench::ThermalConvergenceOptions thermal_opts{};
        thermal_opts.max_laps = opts.thermal_max_laps;
        thermal_opts.temp_tol_C = opts.thermal_tol_C;
        const apexbench::SimulationResult result = opts.thermal_converge
            ? apexbench::solve_lap_thermal_converged(vehicle, track, geometry, opts.model, thermal_opts)
            : apexbench::solve_lap(vehicle, track, geometry, opts.model);

        apexbench::write_track_csv(opts.out_csv, geometry);
        apexbench::write_telemetry_csv(opts.out_telemetry, result);
        apexbench::write_summary_json(opts.out_json, vehicle, track, geometry, result, opts.target_ds_m);

        const apexbench::SimulationSummary& sim = result.summary;
        std::cout << "=== ApexBench-LTS Engine (" << sim.solver_model << ") ===\n";
        std::cout << std::fixed << std::setprecision(2);
        std::cout << "Vehiculo      : " << vehicle.name
                << " (" << vehicle.mass_kg << " kg, "
                << (vehicle.max_power_W / 1000.0) << " kW)\n";
        std::cout << "Circuito      : " << track.name
                << " (" << track.segments.size() << " segmentos, "
                << geometry.total_length_m << " m)\n";
        std::cout << "Discretizacion: " << geometry.points.size()
                << " puntos (ds objetivo = " << opts.target_ds_m << " m)\n";

        if (track.closed_loop) {
            std::cout << std::scientific << std::setprecision(3);
            std::cout << "Error cierre  : " << geometry.closure_error_m << " m\n";
        }

        std::cout << std::fixed << std::setprecision(3);
        std::cout << "Tiempo vuelta : " << sim.lap_time_s << " s\n";
        std::cout << std::setprecision(2);
        std::cout << "Vel. promedio : " << sim.avg_speed_mps << " m/s (" << sim.avg_speed_kph << " km/h)\n";
        std::cout << "Vel. min/max  : " << sim.min_speed_mps << " / " << sim.max_speed_mps
                << " m/s (" << sim.min_speed_kph << " / " << sim.max_speed_kph << " km/h)\n";
        std::cout << "Pico G lat    : " << sim.peak_lat_g << " G\n";
        std::cout << "Pico G acc/fr : +" << sim.peak_accel_g << " / -" << sim.peak_brake_g << " G\n";
        std::cout << "Carga rueda   : min " << sim.min_wheel_load_N << " N  /  max " << sim.max_wheel_load_N << " N  (lift: " << sim.wheel_lift_events << " nodos)\n";
        std::cout << "Balance curva : subviraje " << (sim.understeer_limit_fraction * 100.0) << " % / sobreviraje " << (sim.oversteer_limit_fraction * 100.0) << " %\n";
        if (opts.model == apexbench::SolverModel::LoadTransfer && sim.braking_fraction > 0.0) {
            std::cout << "Limite frenada: del " << (sim.front_brake_limit_fraction * 100.0)
                      << " % / tras " << (sim.rear_brake_limit_fraction * 100.0) << " %\n";
        }
        if (vehicle.tire_model == apexbench::TireModelType::PacejkaCombined) {
            std::cout << "Pacejka picos : |aF| " << sim.max_abs_alpha_front_deg
                      << " deg / |aR| " << sim.max_abs_alpha_rear_deg
                      << " deg / |k| " << sim.max_abs_kappa
                      << " (sat: " << sim.tire_saturated_events << " nodos)\n";
        }
        if (sim.shift_events > 0) {
            std::cout << "Cambios marcha: " << sim.shift_events
                      << " (corte total: " << std::setprecision(3) << sim.total_shift_time_s << " s)\n"
                      << std::setprecision(2);
        }
        if (vehicle.energy_mode == apexbench::EnergyMode::Electric && (sim.regen_energy_kWh > 0.0 || vehicle.battery_capacity_kWh > 0.0)) {
            std::cout << std::setprecision(4)
                      << "Energia EV    : bruta " << sim.total_energy_kWh
                      << " kWh / regen " << sim.regen_energy_kWh
                      << " kWh (F " << sim.regen_energy_front_kWh
                      << " / R " << sim.regen_energy_rear_kWh << ")"
                      << " / neta " << sim.net_energy_kWh << " kWh";
            if (vehicle.battery_capacity_kWh > 0.0) {
                std::cout << std::setprecision(2)
                          << "  (SOC " << (sim.final_soc * 100.0)
                          << " %, min " << (sim.min_soc * 100.0) << " %)";
            }
            std::cout << '\n';
        }
        if (vehicle.tire_thermal.enabled) {
            std::cout << std::setprecision(1)
                      << "Termico F/R   : end " << sim.final_tire_temp_front_C << " / " << sim.final_tire_temp_rear_C
                      << " C | pk " << sim.peak_tire_temp_front_C << " / " << sim.peak_tire_temp_rear_C << " C";
            if (opts.thermal_converge) {
                std::cout << " | " << (sim.thermal_converged ? "convergio" : "no convergio")
                          << " en " << sim.thermal_lap_iterations << " vueltas"
                          << " (dT=" << std::setprecision(3) << sim.thermal_lap_delta_C << " C)";
            }
            std::cout << std::setprecision(2) << '\n';
        }
        std::cout << "Telemetria    : " << opts.out_telemetry.string() << '\n';
        std::cout << "Resumen JSON  : " << opts.out_json.string() << '\n';
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "[ERROR] " << ex.what() << '\n';
        return 1;
    }
}
