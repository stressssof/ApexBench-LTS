#include "cli_subcommands.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "apexbench/io.hpp"
#include "apexbench/sector_analysis.hpp"
#include "apexbench/solver.hpp"
#include "apexbench/stint.hpp"
#include "apexbench/sweep.hpp"
#include "apexbench/sweep_2d.hpp"
#include "apexbench/track_import.hpp"
#include "apexbench/track_io.hpp"
#include "apexbench/types.hpp"







namespace apexbench::cli {


    namespace {

        void ensure_parent_dir(const std::filesystem::path& path) {
            if (!path.parent_path().empty()) {
                std::filesystem::create_directories(path.parent_path());
            }
        }

        double parse_double(const std::string& raw, const std::string& flag) {
            std::size_t consumed = 0;
            const double value = std::stod(raw, &consumed);
            if (consumed != raw.size() || !std::isfinite(value)) {
                throw std::runtime_error("Valor invalido para " + flag + ": " + raw);
            }
            return value;
        }

        double parse_positive_double(const std::string& raw, const std::string& flag) {
            const double value = parse_double(raw, flag);
            if (value <= 0.0) {
                throw std::runtime_error("Valor debe ser > 0 para " + flag + ": " + raw);
            }
            return value;
        }

        std::size_t parse_size_t(const std::string& raw, const std::string& flag) {
            if (raw.empty()) {
                throw std::runtime_error("Valor vacio para " + flag);
            }
            for (const char ch : raw) {
                if (!std::isdigit(static_cast<unsigned char>(ch))) {
                    throw std::runtime_error("Entero >= 0 invalido para " + flag + ": " + raw);
                }
            }
            return static_cast<std::size_t>(std::stoull(raw));
        }

        int parse_non_negative_int(const std::string& raw, const std::string& flag) {
            const std::size_t v = parse_size_t(raw, flag);
            return static_cast<int>(v);
        }


        SolverModel parse_model(const std::string& raw) {
            if (raw == "point_mass") {
                return SolverModel::PointMass;
            }
            if (raw == "load_transfer") {
                return SolverModel::LoadTransfer;
            }
            throw std::runtime_error("Modelo invalido '" + raw + "' (usa point_mass o load_transfer)");
        }

        ParetoObjective parse_objective(const std::string& raw) {
            if (raw == "energy") {
                return ParetoObjective::MinEnergy;
            }
            if (raw == "fuel") {
                return ParetoObjective::MinFuel;
            }
            throw std::runtime_error("Objetivo invalido '" + raw + "' (usa energy o fuel)");
        }

        ImportFormat parse_import_format(const std::string& raw) {
            if (raw == "auto") {
                return ImportFormat::Auto;
            }
            if (raw == "xy_csv") {
                return ImportFormat::XyCsv;
            }
            if (raw == "gps_csv") {
                return ImportFormat::GpsCsv;
            }
            if (raw == "gpx") {
                return ImportFormat::Gpx;
            }
            throw std::runtime_error("Formato invalido '" + raw + "' (usa auto, xy_csv, gps_csv o gpx)");
        }

        std::string require_value(int& i, int argc, char* argv[], const std::string& flag) {
            if (i + 1 >= argc) {
                throw std::runtime_error("Falta el valor para la opcion: " + flag);
            }
            return argv[++i];
        }

        void print_sweep_params() {
            std::cout << "Parametros de barrido disponibles:\n";
            for (const SweepParameterInfo& info : all_sweep_parameters()) {
                std::cout << "  " << std::left << std::setw(22) << info.id
                          << info.label;
                if (info.unit[0] != '\0') {
                    std::cout << " [" << info.unit << "]";
                }
                std::cout << "  ("
                          << (info.inclusive_min ? "[" : "(") << info.min_valid << ", ";
                if (std::isinf(info.max_valid)) {
                    std::cout << "+inf)";
                } else {
                    std::cout << info.max_valid << (info.inclusive_max ? "]" : ")");
                }
                std::cout << ")\n";
            }
        }

        struct TraceBuffers {
            std::vector<double> s_m;
            std::vector<double> time_s;
            std::vector<double> v_kph;
            std::vector<double> g_long;
            std::vector<double> g_lat;

            SectorTraceView view() const {
                return SectorTraceView{s_m, time_s, v_kph, g_long, g_lat};
            }
        };

        TraceBuffers make_trace_buffers(const SimulationResult& sim) {
            TraceBuffers buf{};
            const std::size_t n = sim.samples.size();
            buf.s_m.reserve(n);
            buf.time_s.reserve(n);
            buf.v_kph.reserve(n);
            buf.g_long.reserve(n);
            buf.g_lat.reserve(n);
            for (const TelemetrySample& s : sim.samples) {
                buf.s_m.push_back(s.s_m);
                buf.time_s.push_back(s.time_s);
                buf.v_kph.push_back(s.v_kph);
                buf.g_long.push_back(s.g_long);
                buf.g_lat.push_back(s.g_lat);
            }
            return buf;
        }

        void print_sweep_help() {
            std::cout
                << "Uso:\n"
                << "  apexbench_engine sweep --param <id> [opciones]\n\n"
                << "Opciones:\n"
                << "  --vehicle <ruta>    JSON del vehiculo (default: data/vehicles/fsae_baseline.json)\n"
                << "  --track <ruta>      JSON del circuito (default: data/tracks/oval_test.json)\n"
                << "  --param <id>        Parametro a barrer (usa --list-params para ver ids)\n"
                << "  --min <val>         Limite inferior (opcional junto a --max: usa rango sugerido)\n"
                << "  --max <val>         Limite superior\n"
                << "  --steps <n>         Numero de pasos >= 2 (default: 9)\n"
                << "  --model <nombre>    point_mass | load_transfer (default: load_transfer)\n"
                << "  --ds <metros>       Paso de discretizacion (default: 1.0)\n"
                << "  --out <ruta>        CSV de salida (default: output/sweep_1d.csv)\n"
                << "  --list-params       Lista todos los ids de parametros soportados\n"
                << "  --help, -h          Muestra esta ayuda\n";
        }

        void print_stint_help() {
            std::cout
                << "Uso:\n"
                << "  apexbench_engine stint [opciones]\n\n"
                << "Opciones:\n"
                << "  --vehicle <ruta>       JSON del vehiculo (default: data/vehicles/fsae_baseline.json)\n"
                << "  --track <ruta>         JSON del circuito (default: data/tracks/oval_test.json)\n"
                << "  --model <nombre>       point_mass | load_transfer (default: load_transfer)\n"
                << "  --ds <metros>          Paso de discretizacion (default: 1.0)\n"
                << "  --laps <n>             Numero de vueltas >= 1 (default: 5)\n"
                << "  --grip-drop-lap <val>  Caida de agarre por vuelta en [0, 0.25) (default: 0.0)\n"
                << "  --grip-drop-kwh <val>  Caida de agarre por kWh acumulado >= 0 (default: 0.0)\n"
                << "  --min-grip <val>       Piso de agarre en (0, 1] (default: 0.70)\n"
                << "  --initial-fuel <L>     Combustible inicial (0 = sin limite, default: 0.0)\n"
                << "  --no-fuel-mass         No reducir masa por consumo de combustible\n"
                << "  --min-soc <val>        Corte de bateria EV en [0, 1) (default: 0.0)\n"
                << "  --out <ruta>           CSV de salida (default: output/stint.csv)\n"
                << "  --help, -h             Muestra esta ayuda\n";
        }

        void print_sweep2d_help() {
            std::cout
                << "Uso:\n"
                << "  apexbench_engine sweep2d --x-param <id> --y-param <id> [opciones]\n\n"
                << "Opciones:\n"
                << "  --vehicle <ruta>      JSON del vehiculo (default: data/vehicles/fsae_baseline.json)\n"
                << "  --track <ruta>        JSON del circuito (default: data/tracks/oval_test.json)\n"
                << "  --x-param <id>        Parametro eje X (usa --list-params)\n"
                << "  --x-min <val>         Minimo eje X (opcional junto a --x-max)\n"
                << "  --x-max <val>         Maximo eje X\n"
                << "  --x-steps <n>         Pasos eje X >= 2 (default: 7)\n"
                << "  --y-param <id>        Parametro eje Y (distinto de X)\n"
                << "  --y-min <val>         Minimo eje Y (opcional junto a --y-max)\n"
                << "  --y-max <val>         Maximo eje Y\n"
                << "  --y-steps <n>         Pasos eje Y >= 2 (default: 7)\n"
                << "  --model <nombre>      point_mass | load_transfer (default: load_transfer)\n"
                << "  --ds <metros>         Paso de discretizacion (default: 1.0)\n"
                << "  --objective <nombre>  Objetivo secundario Pareto: energy | fuel (default: energy)\n"
                << "  --threads <n>         Hilos (0 = auto, default: 0)\n"
                << "  --out <ruta>          CSV de salida (default: output/sweep_2d.csv)\n"
                << "  --list-params         Lista todos los ids de parametros soportados\n"
                << "  --help, -h            Muestra esta ayuda\n";
        }

        void print_sector_help() {
            std::cout
                << "Uso:\n"
                << "  apexbench_engine sector [opciones]\n\n"
                << "Opciones:\n"
                << "  --vehicle <ruta>      Vehiculo candidato (default: data/vehicles/fsae_baseline.json)\n"
                << "  --ref-vehicle <ruta>  Vehiculo referencia (activa comparacion de sectores)\n"
                << "  --track <ruta>        JSON del circuito (default: data/tracks/oval_test.json)\n"
                << "  --model <nombre>      Modelo candidato: point_mass | load_transfer (default: load_transfer)\n"
                << "  --ref-model <nombre>  Modelo referencia (activa comparacion si se especifica)\n"
                << "  --ds <metros>         Paso de discretizacion (default: 1.0)\n"
                << "  --length-tol <m>      Tolerancia de longitud de sector (default: 1.0)\n"
                << "  --out <ruta>          CSV de salida (default: output/sector_analysis.csv o sector_comparison.csv)\n"
                << "  --help, -h            Muestra esta ayuda\n";
        }

        void print_import_help() {
            std::cout
                << "Uso:\n"
                << "  apexbench_engine import --input <ruta> [opciones]\n\n"
                << "Opciones:\n"
                << "  --input <ruta>        Archivo fuente XY CSV, GPS CSV o GPX\n"
                << "  --out <ruta>          JSON de salida (default: output/imported_track.json)\n"
                << "  --format <fmt>        auto | xy_csv | gps_csv | gpx (default: auto)\n"
                << "  --name <texto>        Nombre del circuito (default: GPX <name> o nombre de archivo)\n"
                << "  --open-loop           Marca el circuito como abierto (default: cerrado)\n"
                << "  --air-density <val>   Densidad aire kg/m^3 (default: 1.225)\n"
                << "  --default-grip <val>  Grip base por defecto (default: 1.0)\n"
                << "  --resample-ds <m>     Paso de remuestreo uniforme (default: 1.0)\n"
                << "  --smooth <n>          Ventana de suavizado (0 o impar >= 3, default: 0)\n"
                << "  --curv-thresh <1/m>   Umbral |k| para curva (default: 0.004)\n"
                << "  --min-seg <m>         Longitud minima de segmento (default: 4.0)\n"
                << "  --min-angle <deg>     Barrido angular minimo de curva (default: 2.0)\n"
                << "  --help, -h            Muestra esta ayuda\n";
        }
    }

    int run_sweep_cli(int argc, char* argv[]) {
        std::filesystem::path vehicle_path = "data/vehicles/fsae_baseline.json";
        std::filesystem::path track_path = "data/tracks/oval_test.json";
        std::filesystem::path out_csv = "output/sweep_1d.csv";
        std::string param_id;
        std::optional<double> min_val;
        std::optional<double> max_val;
        std::size_t steps = 9;
        SolverModel model = SolverModel::LoadTransfer;
        double target_ds_m = 1.0;

        for (int i = 2; i < argc; ++i) {
            const std::string arg = argv[i];
            if (arg == "--help" || arg == "-h") {
                print_sweep_help();
                return 0;
            }
            if (arg == "--list-params") {
                print_sweep_params();
                return 0;
            }
            const std::string val = require_value(i, argc, argv, arg);
            if (arg == "--vehicle") {
                vehicle_path = val;
            } else if (arg == "--track") {
                track_path = val;
            } else if (arg == "--param") {
                param_id = val;
            } else if (arg == "--min") {
                min_val = parse_double(val, arg);
            } else if (arg == "--max") {
                max_val = parse_double(val, arg);
            } else if (arg == "--steps") {
                steps = parse_size_t(val, arg);
            } else if (arg == "--model") {
                model = parse_model(val);
            } else if (arg == "--ds") {
                target_ds_m = parse_positive_double(val, arg);
            } else if (arg == "--out") {
                out_csv = val;
            } else {
                throw std::runtime_error("Opcion desconocida en sweep: " + arg);
            }
        }

        if (param_id.empty()) {
            throw std::runtime_error("sweep requiere --param <id> (usa --list-params para ver opciones)");
        }
        if (min_val.has_value() != max_val.has_value()) {
            throw std::runtime_error("sweep requiere ambos --min y --max, o ninguno para usar rango sugerido");
        }

        const VehicleConfig vehicle = load_vehicle_json(vehicle_path);
        const TrackConfig track = load_track_json(track_path);

        Sweep1DConfig cfg{};
        cfg.parameter = parse_sweep_parameter(param_id);
        cfg.steps = steps;
        cfg.model = model;
        cfg.target_ds_m = target_ds_m;
        if (min_val.has_value()) {
            cfg.min_value = *min_val;
            cfg.max_value = *max_val;
        } else {
            suggested_sweep_range(vehicle, cfg.parameter, cfg.min_value, cfg.max_value);
        }

        const Sweep1DResult res = run_sweep_1d(vehicle, track, cfg);
        ensure_parent_dir(out_csv);
        export_sweep_1d_csv(out_csv, res);

        std::cout << "=== ApexBench-LTS Sweep 1D (" << res.parameter_id << ") ===\n";
        std::cout << std::fixed << std::setprecision(4);
        std::cout << "Vehiculo   : " << res.vehicle_name << " | Circuito: " << res.track_name << '\n';
        std::cout << "Rango      : " << cfg.min_value << " .. " << cfg.max_value << " (" << cfg.steps << " pasos, validos: " << res.valid_count << ")\n";
        std::cout << "Base       : " << res.base_param_value << " " << res.parameter_unit << " -> " << std::setprecision(3) << res.base_lap_time_s << " s\n";
        if (res.valid_count > 0 && res.best_index < res.points.size()) {
            const SweepPointResult& best = res.points[res.best_index];
            std::cout << "Mejor      : " << std::setprecision(4) << best.value << " " << res.parameter_unit
                      << " -> " << std::setprecision(3) << best.lap_time_s << " s ("
                      << std::showpos << best.delta_lap_time_s << std::noshowpos << " s)\n";
        }
        for (const std::string& w : res.warnings) {
            std::cout << "[WARN] " << w << '\n';
        }
        std::cout << "CSV        : " << out_csv.string() << '\n';
        return 0;
    }

    int run_sweep2d_cli(int argc, char* argv[]) {
        std::filesystem::path vehicle_path = "data/vehicles/fsae_baseline.json";
        std::filesystem::path track_path = "data/tracks/oval_test.json";
        std::filesystem::path out_csv = "output/sweep_2d.csv";
        std::string x_id;
        std::string y_id;
        std::optional<double> x_min;
        std::optional<double> x_max;
        std::optional<double> y_min;
        std::optional<double> y_max;
        std::size_t x_steps = 7;
        std::size_t y_steps = 7;
        SolverModel model = SolverModel::LoadTransfer;
        double target_ds_m = 1.0;
        ParetoObjective obj = ParetoObjective::MinEnergy;
        std::size_t threads = 0;

        for (int i = 2; i < argc; ++i) {
            const std::string arg = argv[i];
            if (arg == "--help" || arg == "-h") {
                print_sweep2d_help();
                return 0;
            }
            if (arg == "--list-params") {
                print_sweep_params();
                return 0;
            }
            const std::string val = require_value(i, argc, argv, arg);
            if (arg == "--vehicle") {
                vehicle_path = val;
            } else if (arg == "--track") {
                track_path = val;
            } else if (arg == "--x-param") {
                x_id = val;
            } else if (arg == "--x-min") {
                x_min = parse_double(val, arg);
            } else if (arg == "--x-max") {
                x_max = parse_double(val, arg);
            } else if (arg == "--x-steps") {
                x_steps = parse_size_t(val, arg);
            } else if (arg == "--y-param") {
                y_id = val;
            } else if (arg == "--y-min") {
                y_min = parse_double(val, arg);
            } else if (arg == "--y-max") {
                y_max = parse_double(val, arg);
            } else if (arg == "--y-steps") {
                y_steps = parse_size_t(val, arg);
            } else if (arg == "--model") {
                model = parse_model(val);
            } else if (arg == "--ds") {
                target_ds_m = parse_positive_double(val, arg);
            } else if (arg == "--objective") {
                obj = parse_objective(val);
            } else if (arg == "--threads") {
                threads = parse_size_t(val, arg);
            } else if (arg == "--out") {
                out_csv = val;
            } else {
                throw std::runtime_error("Opcion desconocida en sweep2d: " + arg);
            }
        }

        if (x_id.empty() || y_id.empty()) {
            throw std::runtime_error("sweep2d requiere --x-param <id> y --y-param <id> (usa --list-params)");
        }
        if (x_min.has_value() != x_max.has_value()) {
            throw std::runtime_error("sweep2d requiere ambos --x-min y --x-max, o ninguno");
        }
        if (y_min.has_value() != y_max.has_value()) {
            throw std::runtime_error("sweep2d requiere ambos --y-min y --y-max, o ninguno");
        }

        const VehicleConfig vehicle = load_vehicle_json(vehicle_path);
        const TrackConfig track = load_track_json(track_path);

        Sweep2DConfig cfg{};
        cfg.x_parameter = parse_sweep_parameter(x_id);
        cfg.y_parameter = parse_sweep_parameter(y_id);
        cfg.x_steps = x_steps;
        cfg.y_steps = y_steps;
        cfg.model = model;
        cfg.target_ds_m = target_ds_m;
        cfg.pareto_objective = obj;
        cfg.threads = threads;

        if (x_min.has_value()) {
            cfg.x_min = *x_min;
            cfg.x_max = *x_max;
        } else {
            suggested_sweep_range(vehicle, cfg.x_parameter, cfg.x_min, cfg.x_max);
        }
        if (y_min.has_value()) {
            cfg.y_min = *y_min;
            cfg.y_max = *y_max;
        } else {
            suggested_sweep_range(vehicle, cfg.y_parameter, cfg.y_min, cfg.y_max);
        }

        const Sweep2DResult res = run_sweep_2d(vehicle, track, cfg);
        ensure_parent_dir(out_csv);
        export_sweep_2d_csv(out_csv, res);

        const char* obj_unit = (res.pareto_objective == ParetoObjective::MinFuel) ? "L" : "kWh";
        std::cout << "=== ApexBench-LTS Sweep 2D (" << res.x_id << " x " << res.y_id << ") ===\n";
        std::cout << "Vehiculo   : " << res.vehicle_name << " | Circuito: " << res.track_name << '\n';
        std::cout << "Grilla     : " << res.x_steps << "x" << res.y_steps << " (" << res.valid_count << "/" << res.points.size() << " validos, " << res.threads_used << " hilos)\n";
        std::cout << std::fixed << std::setprecision(3);
        std::cout << "Base       : " << res.base_lap_time_s << " s | "<< std::setprecision(5) << res.base_secondary_obj << " " << obj_unit << '\n';
        if (res.valid_count > 0 && res.best_index < res.points.size()) {
            const Sweep2DPointResult& best = res.points[res.best_index];
            std::cout << "Mejor      : (" << std::setprecision(4) << best.x_value << ", " << best.y_value 
                      << ") -> " << std::setprecision(3) << best.lap_time_s << " s ("
                      << std::showpos << best.delta_lap_time_s << std::noshowpos << " s)\n";
        }
        std::cout << "Pareto     : " << res.pareto_indices.size() << " punto(s)\n";
        const std::size_t max_show = std::min<std::size_t>(res.pareto_indices.size(), 10);
        for (std::size_t k = 0; k < max_show; ++k) {
            const Sweep2DPointResult& p = res.points[res.pareto_indices[k]];
            std::cout << "  [" << (k + 1) << "] ("
                      << std::setprecision(4) << p.x_value << ", " << p.y_value
                      << ")  lap=" << std::setprecision(3) << p.lap_time_s << " s"
                      << "  obj2=" << std::setprecision(5) << p.secondary_obj << " " << obj_unit << '\n';
        }
        for (const std::string& w : res.warnings) {
            std::cout << "[WARN] " << w << '\n';
        }
        std::cout << "CSV        : " << out_csv.string() << '\n';
        return 0;
    }

    int run_sector_cli(int argc, char* argv[]) {
        std::filesystem::path vehicle_path = "data/vehicles/fsae_baseline.json";
        std::filesystem::path ref_vehicle_path{};
        std::filesystem::path track_path = "data/tracks/oval_test.json";
        std::filesystem::path out_csv{};
        SolverModel model = SolverModel::LoadTransfer;
        std::optional<SolverModel> ref_model_opt;
        double target_ds_m = 1.0;
        double length_tol_m = 1.0;

        for (int i = 2; i < argc; ++i) {
            const std::string arg = argv[i];
            if (arg == "--help" || arg == "-h") {
                print_sector_help();
                return 0;
            }
            const std::string val = require_value(i, argc, argv, arg);
            if (arg == "--vehicle") {
                vehicle_path = val;
            } else if (arg == "--ref-vehicle") {
                ref_vehicle_path = val;
            } else if (arg == "--track") {
                track_path = val;
            } else if (arg == "--model") {
                model = parse_model(val);
            } else if (arg == "--ref-model") {
                ref_model_opt = parse_model(val);
            } else if (arg == "--ds") {
                target_ds_m = parse_positive_double(val, arg);
            } else if (arg == "--length-tol") {
                length_tol_m = parse_positive_double(val, arg);
            } else if (arg == "--out") {
                out_csv = val;
            } else {
                throw std::runtime_error("Opcion desconocida en sector: " + arg);
            }
        }

        const bool compare_mode = !ref_vehicle_path.empty() || ref_model_opt.has_value();
        if (out_csv.empty()) {
            out_csv = compare_mode ? "output/sector_comparison.csv" : "output/sector_analysis.csv";
        }

        const VehicleConfig cand_vehicle = load_vehicle_json(vehicle_path);
        const TrackConfig track = load_track_json(track_path);
        const TrackGeometry geometry = discretize_track(track, target_ds_m);

        const SimulationResult cand_sim = solve_lap(cand_vehicle, track, geometry, model);
        const TraceBuffers cand_buf = make_trace_buffers(cand_sim);
        const SectorAnalysisResult cand_analysis = analyze_track_sectors(track, cand_buf.view(), length_tol_m);

        ensure_parent_dir(out_csv);

        if (!compare_mode) {
            export_sector_analysis_csv(out_csv, cand_analysis);
            std::cout << "=== ApexBench-LTS Sector Analysis ===\n";
            std::cout << "Vehiculo   : " << cand_vehicle.name << " (" << cand_sim.summary.solver_model << ")\n";
            std::cout << "Circuito   : " << track.name << " | Tiempo total: " << std::fixed << std::setprecision(3) << cand_analysis.total_time_s << " s\n";
            for (const SectorMetrics& s : cand_analysis.sectors) {
                std::cout << "  [" << s.index << "] " << std::left << std::setw(22) << s.name 
                          << std::setw(12) << segment_type_to_string(s.type)
                          << "  t=" << std::right << std::setw(6) << std::setprecision(3) << s.sector_time_s << " s"
                          << "  in/out=" << std::setprecision(1) << s.entry_v_kph << "/" << s.exit_v_kph << " kph";
                if (s.has_apex) {
                    std::cout << "  apex=" << s.apex_v_kph << " kph";
                }
                std::cout << "  |gLat|=" << std::setprecision(2) << s.peak_abs_g_lat << " G\n";
            }
            std::cout << "CSV        : " << out_csv.string() << '\n';
            return 0;
        }

        const SolverModel ref_model = ref_model_opt.value_or(model);
        const bool same_vehicle_path = ref_vehicle_path.empty() || (ref_vehicle_path == vehicle_path);
        const VehicleConfig ref_vehicle = same_vehicle_path
            ? cand_vehicle
            : load_vehicle_json(ref_vehicle_path);

        const SimulationResult ref_sim = solve_lap(ref_vehicle, track, geometry, ref_model);
        const TraceBuffers ref_buf = make_trace_buffers(ref_sim);
        const SectorAnalysisResult ref_analysis = analyze_track_sectors(track, ref_buf.view(), length_tol_m);

        const std::string cand_lbl = cand_vehicle.name + " [" + cand_sim.summary.solver_model + "]";
        const std::string ref_lbl = ref_vehicle.name + " [" + ref_sim.summary.solver_model + "]";
        const SectorComparisonResult cmp = compare_sector_analyses(cand_analysis, ref_analysis, cand_lbl, ref_lbl);

        export_sector_comparison_csv(out_csv, cmp);

        std::cout << "=== ApexBench-LTS Sector Comparison ===\n";
        std::cout << "Cand       : " << cmp.cand_label << '\n';
        std::cout << "Ref        : " << cmp.ref_label << '\n';
        std::cout << std::fixed << std::setprecision(3) << std::showpos;
        std::cout << "Delta tot. : " << cmp.total_delta_s << " s" << "  (rectas: " << cmp.straight_delta_s << " s, curvas: " << cmp.corner_delta_s << " s)\n";
        std::cout << std::noshowpos;
        for (const SectorDelta& d : cmp.sectors) {
            std::cout << "  [" << d.index << "] " << std::left << std::setw(22) << d.name
                      << std::right << std::setprecision(3)
                      << "  " << d.cand_time_s << " vs " << d.ref_time_s << " s"
                      << "  (" << std::showpos << d.delta_time_s << std::noshowpos << " s)";
            if (d.has_apex) {
                std::cout << "  dApex=" << std::showpos << std::setprecision(2) << d.delta_apex_kph << std::noshowpos << " kph";
            }
            std::cout << '\n';
        }
        std::cout << "CSV        : " << out_csv.string() << '\n';
        return 0;
    }

    int run_import_cli(int argc, char* argv[]) {
        std::filesystem::path input_path{};
        std::filesystem::path out_json = "output/imported_track.json";
        TrackImportOptions opts{};
        for (int i = 2; i < argc; ++i) {
            const std::string arg = argv[i];
            if (arg == "--help" || arg == "-h") {
                print_import_help();
                return 0;
            }
            if (arg == "--open-loop") {
                opts.closed_loop = false;
                continue;
            }
            const std::string val = require_value(i, argc, argv, arg);
            if (arg == "--input") {
                input_path = val;
            } else if (arg == "--out") {
                out_json = val;
            } else if (arg == "--format") {
                opts.format = parse_import_format(val);
            } else if (arg == "--name") {
                opts.track_name = val;
            } else if (arg == "--air-density") {
                opts.air_density_kgpm3 = parse_positive_double(val, arg);
            } else if (arg == "--default-grip") {
                opts.default_grip_scale = parse_positive_double(val, arg);
            } else if (arg == "--resample-ds") {
                opts.resample_ds_m = parse_positive_double(val, arg);
            } else if (arg == "--smooth") {
                opts.smoothing_window = parse_non_negative_int(val, arg);
            } else if (arg == "--curv-thresh") {
                opts.curvature_threshold_1pm = parse_positive_double(val, arg);
            } else if (arg == "--min-seg") {
                opts.min_segment_length_m = parse_positive_double(val, arg);
            } else if (arg == "--min-angle") {
                opts.min_corner_angle_deg = parse_positive_double(val, arg);
            } else {
                throw std::runtime_error("Opcion desconocida en import: " + arg);
            }
        }

        if (input_path.empty()) {
            throw std::runtime_error("import requiere --input <ruta>");
        }

        const TrackImportResult res = import_track_file(input_path, opts);
        ensure_parent_dir(out_json);
        save_track_json(out_json, res.track);

        const TrackImportStats& st = res.stats;
        std::cout << "=== ApexBench-LTS Track Import ===\n";
        std::cout << "Circuito   : " << res.track.name << " (" << import_format_to_string(st.detected_format) << ")\n";
        std::cout << "Puntos     : " << st.raw_point_count << " raw -> " << st.resampled_point_count << " remuestreados -> " << st.segment_count << " segmentos\n";
        std::cout << std::fixed << std::setprecision(2);
        std::cout << "Longitud   : " << st.raw_length_m << " m raw | " << st.fitted_length_m << " m ajustada\n";
        if (res.track.closed_loop) {
            std::cout << std::setprecision(3)
                      << "Cierre     : " << st.raw_closure_error_m << " m raw | "
                      << st.fitted_closure_error_m << " m ajustado"
                      << " (heading neto: " << std::setprecision(2) << st.net_heading_deg << " deg)\n";
        }
        for (const std::string& w : st.warnings) {
            std::cout << "[WARN] " << w << '\n';
        }
        std::cout << "JSON       : " << out_json.string() << '\n';
        return 0;
    }

    int run_stint_cli(int argc, char* argv[]) {
        std::filesystem::path vehicle_path = "data/vehicles/fsae_baseline.json";
        std::filesystem::path track_path = "data/tracks/oval_test.json";
        std::filesystem::path out_csv = "output/stint.csv";
        StintConfig cfg{};

        for (int i = 2; i < argc; ++i) {
            const std::string arg = argv[i];
            if (arg == "--help" || arg == "-h") {
                print_stint_help();
                return 0;
            }
            if (arg == "--no-fuel-mass") {
                cfg.update_fuel_mass = false;
                continue;
            }
            const std::string val = require_value(i, argc, argv, arg);
            if (arg == "--vehicle") {
                vehicle_path = val;
            } else if (arg == "--track") {
                track_path = val;
            } else if (arg == "--model") {
                cfg.model = parse_model(val);
            } else if (arg == "--ds") {
                cfg.target_ds_m = parse_positive_double(val, arg);
            } else if (arg == "--laps") {
                cfg.laps = parse_size_t(val, arg);
            } else if (arg == "--grip-drop-lap") {
                cfg.grip_drop_per_lap = parse_double(val, arg);
            } else if (arg == "--grip-drop-kwh") {
                cfg.grip_drop_per_kWh = parse_double(val, arg);
            } else if (arg == "--min-grip") {
                cfg.min_grip_scale = parse_double(val, arg);
            } else if (arg == "--initial-fuel") {
                cfg.initial_fuel_L = parse_double(val, arg);
            } else if (arg == "--min-soc") {
                cfg.min_soc_cutoff = parse_double(val, arg);
            } else if (arg == "--out") {
                out_csv = val;
            } else {
                throw std::runtime_error("Opcion desconocida en stint: " + arg);
            }
        }

        const VehicleConfig vehicle = load_vehicle_json(vehicle_path);
        const TrackConfig track = load_track_json(track_path);
        const StintResult res = run_stint(vehicle, track, cfg);
        ensure_parent_dir(out_csv);
        export_stint_csv(out_csv, res);

        const bool track_soc = (vehicle.energy_mode == EnergyMode::Electric && vehicle.battery_capacity_kWh > 0.0);

        std::cout << "=== ApexBench-LTS Stint Simulation ===\n";
        std::cout << "Vehiculo    : " << res.vehicle_name << '\n';
        std::cout << "Circuito    : " << res.track_name << '\n';
        std::cout << "Vueltas     : " << res.completed_laps << " / " << cfg.laps;
        if (res.stopped_low_soc) {
            std::cout << "  [DETENIDO: LOW SOC]";
        } else if (res.stopped_out_of_fuel) {
            std::cout << "  [DETENIDO: SIN COMBUSTIBLE]";
        }
        std::cout << '\n';

        std::cout << std::fixed;
        for (const StintLapResult& r : res.laps) {
            std::cout << "  [L" << std::setw(2) << r.lap_index << "]"
                      << "  grip=" << std::setprecision(3) << r.grip_multiplier
                      << "  m=" << std::setprecision(1) << r.start_mass_kg << " kg"
                      << "  t=" << std::setprecision(3) << r.lap_time_s << " s"
                      << " (" << std::showpos << r.delta_to_lap1_s << std::noshowpos << " s)"
                      << "  E_net=" << std::setprecision(4) << r.net_energy_kWh << " kWh";
            if (track_soc) {
                std::cout << "  SOC=" << std::setprecision(1) << (r.end_soc * 100.0) << "%";
            } else if (r.fuel_used_L > 0.0) {
                std::cout << "  fuel=" << std::setprecision(3) << r.fuel_used_L << " L";
            }
            std::cout << '\n';
        }

        std::cout << "Tiempo total: " << std::setprecision(3) << res.total_time_s << " s"
                  << "  (" << std::setprecision(1) << res.total_distance_m << " m)"
                  << "  Degrad.: " << std::showpos << std::setprecision(3)
                  << res.lap_time_degradation_s << std::noshowpos << " s\n";
        std::cout << "Energia     : bruta " << std::setprecision(4) << res.total_energy_kWh
                  << " kWh / regen " << res.total_regen_kWh
                  << " kWh / neta " << res.total_net_energy_kWh << " kWh\n";
        if (track_soc) {
            std::cout << "Bateria SOC : final " << std::setprecision(2) << (res.final_soc * 100.0)
                      << " %  (min " << (res.min_soc * 100.0) << " %)\n";
        }
        if (res.total_fuel_L > 0.0) {
            std::cout << "Combustible : " << std::setprecision(3) << res.total_fuel_L
                      << " L  (masa final: " << std::setprecision(2) << res.final_mass_kg << " kg)\n";
        }
        std::cout << "CSV         : " << out_csv.string() << '\n';
        return 0;
    }
}