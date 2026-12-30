#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "apexbench/io.hpp"
#include "apexbench/sweep_2d.hpp"


namespace {

    struct TestCase {
        const char* name;
        void (*fn)();
    };

    std::filesystem::path source_file(const char* rel_path) {
        return std::filesystem::path(APEXBENCH_SOURCE_DIR) / rel_path;
    }

    void expect_true(bool condition, const std::string& msg) {
        if (!condition) {
            throw std::runtime_error(msg);
        }
    }

    void expect_near(double actual, double expected, double tol, const std::string& label) {
        const double diff = std::abs(actual - expected);
        if (!std::isfinite(actual) || diff > tol) {
            std::ostringstream oss;
            oss << std::fixed << std::setprecision(9)
                << label << ": obtenido=" << actual << ", esperado=" << expected
                << ", diff=" << diff << ", tol=" << tol;
            throw std::runtime_error(oss.str());
        }
    }

    template <typename Fn>
    void expect_throws(Fn&& fn, const std::string& label) {
        bool threw = false;
        try {
            fn();
        } catch (const std::exception&) {
            threw = true;
        }
        if (!threw) {
            throw std::runtime_error(label + ": se esperaba excepcion");
        }
    }

    std::size_t count_csv_columns(const std::string& line) {
        return static_cast<std::size_t>(std::count(line.begin(), line.end(), ',')) + 1;
    }

    void test_sweep_2d_grid_layout_and_determinism() {
        const apexbench::VehicleConfig base = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_baseline.json"));
        const apexbench::TrackConfig oval = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        const apexbench::TrackGeometry geom = apexbench::discretize_track(oval, 1.0);
        const double orig_mass = base.mass_kg;

        apexbench::Sweep2DConfig cfg{};
        cfg.x_parameter = apexbench::SweepParameter::MassKg;
        cfg.x_min = 240.0;
        cfg.x_max = 320.0;
        cfg.x_steps = 3;
        cfg.y_parameter = apexbench::SweepParameter::TireGripScale;
        cfg.y_min = 0.90;
        cfg.y_max = 1.10;
        cfg.y_steps = 3;
        cfg.model = apexbench::SolverModel::LoadTransfer;
        cfg.threads = 1;

        const apexbench::Sweep2DResult seq = apexbench::run_sweep_2d(base, oval, geom, cfg);

        cfg.threads = 4;
        std::atomic<std::size_t> done{0};
        const apexbench::Sweep2DResult par = apexbench::run_sweep_2d(base, oval, geom, cfg, nullptr, &done);

        expect_near(base.mass_kg, orig_mass, 1e-12, "base_vehicle no debe mutar");
        expect_true(seq.threads_used == 1, "seq debe usar 1 hilo");
        expect_true(par.threads_used == 4, "par debe usar 4 hilos en grilla de 9 puntos");
        expect_true(done.load() == 9, "completed_count debe llegar a 9");
        expect_true(seq.valid_count == 9 && par.valid_count == 9, "9 puntos validos");
        expect_true(!par.cancelled, "no debe marcar cancelled");

        for (std::size_t iy = 0; iy < 3; ++iy) {
            for (std::size_t ix = 0; ix < 3; ++ix) {
                const std::size_t idx = iy * 3 + ix;
                const auto& ps = seq.points[idx];
                const auto& pp = par.points[idx];
                expect_true(pp.flat_index == idx && pp.x_index == ix && pp.y_index == iy, "layout fila-mayor incorrecto");
                expect_near(pp.lap_time_s, ps.lap_time_s, 1e-12, "determinismo multihilo lap_time_s");
                expect_near(pp.secondary_obj, ps.secondary_obj, 1e-12, "determinismo multihilo obj2");
            }
        }

        expect_true(par.best_index == 2 * 3 + 0, "best_index debe ser (mass=min, grip=max)");
        expect_true(par.worst_index == 0 * 3 + 2, "worst_index debe ser (mass=max, grip=min)");
    }

    void test_sweep_2d_pareto_front_properties() {
        const apexbench::VehicleConfig base = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_baseline.json"));
        const apexbench::TrackConfig autox = apexbench::load_track_json(source_file("data/tracks/fsae_autox_demo.json"));

        apexbench::Sweep2DConfig cfg{};
        cfg.x_parameter = apexbench::SweepParameter::MassKg;
        cfg.x_min = 250.0;
        cfg.x_max = 330.0;
        cfg.x_steps = 4;
        cfg.y_parameter = apexbench::SweepParameter::Cl;
        cfg.y_min = 0.5;
        cfg.y_max = 2.5;
        cfg.y_steps = 4;
        cfg.model = apexbench::SolverModel::LoadTransfer;
        cfg.pareto_objective = apexbench::ParetoObjective::MinEnergy;
        cfg.threads = 0;

        const apexbench::Sweep2DResult res = apexbench::run_sweep_2d(base, autox, cfg);
        expect_true(res.valid_count == 16, "16 puntos validos en grilla 4x4");
        expect_true(!res.pareto_indices.empty(), "frente de Pareto no debe estar vacio");

        std::size_t flagged_count = 0;
        for (const auto& pt : res.points) {
            if (pt.on_pareto_front) {
                ++flagged_count;
            }
        }
        expect_true(flagged_count == res.pareto_indices.size(), "bandera on_pareto_front inconsistente");

        for (std::size_t k = 0; k < res.pareto_indices.size(); ++k) {
            const auto& pk = res.points[res.pareto_indices[k]];
            expect_true(pk.on_pareto_front, "indice Pareto debe tener on_pareto_front=true");
            if (k > 0) {
                const auto& prev = res.points[res.pareto_indices[k - 1]];
                expect_true(pk.lap_time_s >= prev.lap_time_s - 1e-12, "pareto_indices debe estar ordenado asc por lap_time_s");
                for (const auto& q : res.points) {
                    if (!q.ok) {
                        continue;
                    }
                    const bool no_worse = q.lap_time_s <= pk.lap_time_s + 1e-12 && q.secondary_obj <= pk.secondary_obj + 1e-12;
                    const bool strictly_better = q.lap_time_s < pk.lap_time_s - 1e-12 || q.secondary_obj < pk.secondary_obj - 1e-12;
                    expect_true(!(no_worse && strictly_better), "ningun punto valido debe dominar estrictamente al frente de Pareto");
                }
            }
        }

    }

    void test_sweep_2d_cancellation() {
        const apexbench::VehicleConfig base = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_baseline.json"));
        const apexbench::TrackConfig oval = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        const apexbench::TrackGeometry geom = apexbench::discretize_track(oval, 1.0);
        
        apexbench::Sweep2DConfig cfg{};
        cfg.x_steps = 4;
        cfg.y_steps = 4;
        cfg.threads = 2;

        std::atomic<bool> cancel{true};
        std::atomic<std::size_t> done{0};
        const apexbench::Sweep2DResult res = apexbench::run_sweep_2d(base, oval, geom, cfg, &cancel, &done);

        expect_true(res.cancelled, "debe reportar cancelled=true");
        expect_true(res.valid_count == 0, "cancelado antes de iniciar debe tener 0 validos");
        expect_true(done.load() == 0, "completed_count debe ser 0");
    }

    void test_sweep_2d_warnings_and_csv_export() {
        const apexbench::VehicleConfig base = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_baseline.json"));
        const apexbench::TrackConfig oval = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));

        apexbench::Sweep2DConfig cfg{};
        cfg.x_parameter = apexbench::SweepParameter::LltdFront;
        cfg.x_min = 0.40;
        cfg.x_max = 0.60;
        cfg.x_steps = 2;
        cfg.y_parameter = apexbench::SweepParameter::AeroBalanceFront;
        cfg.y_min = 0.35;
        cfg.y_max = 0.50;
        cfg.y_steps = 3;
        cfg.model = apexbench::SolverModel::PointMass;
        cfg.pareto_objective = apexbench::ParetoObjective::MinFuel;

        const apexbench::Sweep2DResult res = apexbench::run_sweep_2d(base, oval, cfg);
        expect_true(res.warnings.size() >= 2, "debe emitir advertencias de PointMass y MinFuel");

        const auto csv_path = std::filesystem::temp_directory_path() / "apex_sweep_2d_test.csv";
        apexbench::export_sweep_2d_csv(csv_path, res);

        std::ifstream in(csv_path);
        std::vector<std::string> lines;
        std::string line;
        while (std::getline(in, line)) {
            if (!line.empty()) {
                lines.push_back(line);
            }
        }
        in.close();
        std::filesystem::remove(csv_path);

        expect_true(lines.size() == 7, "CSV 2D debe tener header + 6 filas");
        for (const std::string& row : lines) {
            expect_true(count_csv_columns(row) == 29, "CSV 2D debe tener 29 columnas por fila");
        }
    }

    void test_sweep_2d_rejects_invalid_inputs() {
        const apexbench::VehicleConfig base = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_baseline.json"));
        const apexbench::TrackConfig oval = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        const apexbench::TrackGeometry geom = apexbench::discretize_track(oval, 1.0);

        expect_throws([&]() {
            apexbench::Sweep2DConfig c{};
            c.x_parameter = apexbench::SweepParameter::LltdFront;
            c.y_parameter = apexbench::SweepParameter::LltdFront;
            apexbench::run_sweep_2d(base, oval, geom, c);
        }, "ejes identicos");

        expect_throws([&]() {
            apexbench::Sweep2DConfig c{};
            c.x_steps = 1;
            apexbench::run_sweep_2d(base, oval, geom, c);
        }, "x_steps < 2");

        expect_throws([&]() {
            apexbench::Sweep2DConfig c{};
            c.y_steps = 1;
            apexbench::run_sweep_2d(base, oval, geom, c);
        }, "y_steps < 2");

        expect_throws([&]() {
            apexbench::Sweep2DConfig c{};
            c.x_min = 0.6;
            c.x_max = 0.4;
            apexbench::run_sweep_2d(base, oval, geom, c);
        }, "x_min >= x_max");

        expect_throws([&]() {
            apexbench::Sweep2DConfig c{};
            c.y_min = std::numeric_limits<double>::quiet_NaN();
            c.y_max = 0.5;
            apexbench::run_sweep_2d(base, oval, geom, c);
        }, "NaN en y_min");

        expect_throws([&]() {
            apexbench::Sweep2DConfig c{};
            c.x_steps = 200;
            c.y_steps = 200;
            apexbench::run_sweep_2d(base, oval, geom, c);
        }, "grilla > 10000");

        expect_throws([&]() {
            apexbench::Sweep2DConfig c{};
            c.target_ds_m = 0.0;
            apexbench::run_sweep_2d(base, oval, c);
        }, "target_ds_m <= 0");
    }
}

int main() {
    const std::vector<TestCase> cases = {
        {"sweep_2d_grid_layout_and_determinism", test_sweep_2d_grid_layout_and_determinism},
        {"sweep_2d_pareto_front_properties", test_sweep_2d_pareto_front_properties},
        {"sweep_2d_cancellation", test_sweep_2d_cancellation},
        {"sweep_2d_warnings_and_csv_export", test_sweep_2d_warnings_and_csv_export},
        {"sweep_2d_rejects_invalid_inputs", test_sweep_2d_rejects_invalid_inputs}
    };

    int failed = 0;
    for (const TestCase& tc : cases) {
        try {
            tc.fn();
            std::cout << "[PASS] " << tc.name << '\n';
        } catch (const std::exception& ex) {
            ++failed;
            std::cerr << "[FAIL] " << tc.name << " -> " << ex.what() << '\n';   
        }
    }

    std::cout << "\nResumen sweep_2d: "
              << (cases.size() - static_cast<std::size_t>(failed))
              << " passed, " << failed << " failed (total " << cases.size() << ").\n";
    return (failed == 0) ? 0 : 1;
}