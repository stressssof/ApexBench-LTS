#include "apexbench/json_io.hpp"
#include "apexbench/solver.hpp"
#include "apexbench/types.hpp"

#include <exception>
#include <filesystem>
#include <iostream>

int main(int argc, char* argv[]) {
    if (argc < 3) {
        std::cerr << "Uso: " << argv[0]
                  << " <vehicle.json> <track.json> [output_dir]\n";
        return 1;
    }

    const std::filesystem::path vehicle_path = argv[1];
    const std::filesystem::path track_path = argv[2];
    const std::filesystem::path output_dir = (argc >= 4) ? argv[3] : "engine/output";

    try {
        const apexbench::VehicleParams vehicle = apexbench::load_vehicle_json(vehicle_path);
        const apexbench::Track track = apexbench::load_track_json(track_path);

        apexbench::SimulationConfig config;
        config.step_m = 1.0;

        const apexbench::SimulationResult result =
            apexbench::run_baseline_check(vehicle, track, config);

        const std::filesystem::path csv_path = output_dir / "telemetry_baseline.csv";
        const std::filesystem::path json_path = output_dir / "telemetry_baseline.json";

        apexbench::export_result_csv(result, csv_path);
        apexbench::export_result_json(result, json_path);

        std::cout << "Vehiculo: " << vehicle.name << " (" << vehicle.mass_kg << " kg)\n";
        std::cout << "Pista: " << track.name << " (" << track.segments.size() << " segmentos)\n";
        std::cout << "Longitud total: " << result.total_distance_m << " m\n";
        std::cout << "Muestras discretizadas: " << result.samples.size() << '\n';
        std::cout << "CSV exportado: " << csv_path.string() << '\n';
        std::cout << "JSON exportado: " << json_path.string() << '\n';
    } catch (const std::exception& ex) {
        std::cerr << "[ERROR] " << ex.what() << '\n';
        return 1;
    }

    return 0;
}