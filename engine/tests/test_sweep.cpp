#include <algorithm>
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
#include "apexbench/solver.hpp"
#include "apexbench/sweep.hpp"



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
            oss << std::fixed << std::setprecision(6)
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

    void test_metadata_apply_extract_and_ranges() {
        const apexbench::VehicleConfig base = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_baseline.json"));
        const auto params = apexbench::all_sweep_parameters();
        expect_true(params.size() == 16, "se esperaban 16 parametros de barrido");

        for (const auto& info : params) {
            expect_true(info.id != nullptr && info.id[0] != '\0', "id vacio");
            expect_true(info.label != nullptr && info.label[0] != '\0', "label vacio");
            expect_true(apexbench::parse_sweep_parameter(info.id) == info.param, "parse roundtrip");

            double lo = 0.0;
            double hi = 0.0;
            apexbench::suggested_sweep_range(base, info.param, lo, hi);
            expect_true(std::isfinite(lo) && std::isfinite(hi) && lo < hi, std::string("rango sugerido invalido para ") + info.id);
            
            apexbench::VehicleConfig copy = base;
            const double mid = 0.5 * (lo + hi);
            apexbench::apply_sweep_parameter(copy, info.param, mid);

            if (info.param != apexbench::SweepParameter::TireGripScale) {
                expect_near(
                    apexbench::extract_sweep_parameter(copy, info.param),
                    mid,
                    1e-9,
                    std::string("extract roundtrip ") + info.id
                );
            } else {
                expect_near(copy.mu_lat, base.mu_lat * mid, 1e-9, "TireGripScale mu_lat");
                expect_near(copy.mu_long_accel, base.mu_long_accel * mid, 1e-9, "TireGripScale mu_long_accel");
                expect_near(copy.mu_long_brake, base.mu_long_brake * mid, 1e-9, "TireGripScale mu_long_brake");
                if (base.tire_model == apexbench::TireModelType::PacejkaCombined) {
                    expect_near(copy.pacejka_front.mu_lat, base.pacejka_front.mu_lat * mid, 1e-9, "TireGripScale p_front");
                    expect_near(copy.pacejka_rear.mu_lat, base.pacejka_rear.mu_lat * mid, 1e-9, "TireGripScale p_rear");
                }
            }
        }
    }


    void test_sweep_mass_monotonic_lap_time() {
        const apexbench::VehicleConfig base = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_baseline.json"));
        const apexbench::TrackConfig oval = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        const apexbench::TrackGeometry geom = apexbench::discretize_track(oval, 1.0);

        const double orig_mass = base.mass_kg;
        const apexbench::SimulationResult ref = apexbench::solve_lap(base, oval, geom, apexbench::SolverModel::LoadTransfer);

        apexbench::Sweep1DConfig cfg{};
        cfg.parameter = apexbench::SweepParameter::MassKg;
        cfg.min_value = 240.0;
        cfg.max_value = 360.0;
        cfg.steps = 5;
        cfg.model = apexbench::SolverModel::LoadTransfer;

        const apexbench::Sweep1DResult res = apexbench::run_sweep_1d(base, oval, geom, cfg);
        expect_near(base.mass_kg, orig_mass, 1e-12, "base_vehicle no debe mutar");
        expect_true(res.points.size() == 5, "deben generarse 5 puntos");
        expect_true(res.valid_count == 5, "todos los puntos deben ser validos");
        expect_near(res.base_lap_time_s, ref.summary.lap_time_s, 1e-9, "base_lap_time_s");

        for (std::size_t i = 0; i < res.points.size(); ++i) {
            expect_true(res.points[i].ok, "punto debe tener ok=true");
            expect_near(
                res.points[i].delta_lap_time_s,
                res.points[i].lap_time_s - res.base_lap_time_s,
                1e-9,
                "delta_lap_time_s"
            );
            if (i > 0) {
                expect_true(
                    res.points[i].lap_time_s > res.points[i - 1].lap_time_s,
                    "mas masa debe incrementar lap_time_s"
                );
            }
        }

        expect_true(res.best_index == 0, "menor masa debe ser best_index");
        expect_true(res.worst_index == 4, "mayor masa debe ser worst_index");
    }

    void test_sweep_grip_scale_reduces_lap_time() {
        const apexbench::VehicleConfig base = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_baseline.json"));
        const apexbench::TrackConfig autox = apexbench::load_track_json(source_file("data/tracks/fsae_autox_demo.json"));

        apexbench::Sweep1DConfig cfg{};
        cfg.parameter = apexbench::SweepParameter::TireGripScale;
        cfg.min_value = 0.85;
        cfg.max_value = 1.15;
        cfg.steps = 5;
        cfg.model = apexbench::SolverModel::LoadTransfer;
        cfg.target_ds_m = 1.0;

        const apexbench::Sweep1DResult res = apexbench::run_sweep_1d(base, autox, cfg);
        expect_true(res.valid_count == 5, "5 puntos validos en autox");
        expect_true(res.points.back().lap_time_s < res.points.front().lap_time_s, "mayor grip debe reducir lap_time_s");
        expect_true(res.points.back().summary.peak_lat_g > res.points.front().summary.peak_lat_g, "mayor grip debe aumentar peak_lat_g");
        expect_true(res.best_index == 4, "grip 1.15 debe ser best_index");
    }

    void test_sweep_lltd_finds_minimum() {
        const apexbench::VehicleConfig base = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_baseline.json"));
        const apexbench::TrackConfig oval = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        const apexbench::TrackGeometry geom = apexbench::discretize_track(oval, 1.0);

        apexbench::Sweep1DConfig cfg{};
        cfg.parameter = apexbench::SweepParameter::LltdFront;
        cfg.min_value = 0.30;
        cfg.max_value = 0.70;
        cfg.steps = 9;
        cfg.model = apexbench::SolverModel::LoadTransfer;

        const apexbench::Sweep1DResult res = apexbench::run_sweep_1d(base, oval, geom, cfg);
        expect_true(res.valid_count == 9, "9 puntos validos en barrido LLTD");

        double expected_min = res.points.front().lap_time_s;
        for (const auto& p : res.points) {
            expected_min = std::min(expected_min, p.lap_time_s);
        }
        expect_near(res.points[res.best_index].lap_time_s, expected_min, 1e-12, "best_index == minimo");
        expect_near(res.min_lap_time_s, expected_min, 1e-12, "min_lap_time_s == minimo");
        expect_true(res.max_lap_time_s >= res.min_lap_time_s, "max >= min");
    }

    void test_sweep_warnings_and_csv_export() {
        const apexbench::VehicleConfig base = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_baseline.json"));
        const apexbench::TrackConfig oval = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));

        apexbench::Sweep1DConfig cfg{};
        cfg.parameter = apexbench::SweepParameter::LltdFront;
        cfg.min_value = 0.40;
        cfg.max_value = 0.60;
        cfg.steps = 3;
        cfg.model = apexbench::SolverModel::PointMass;

        const apexbench::Sweep1DResult res = apexbench::run_sweep_1d(base, oval, cfg);
        expect_true(!res.warnings.empty(), "PointMass + LltdFront debe emitir advertencia");

        const auto csv_path = std::filesystem::temp_directory_path() / "apex_sweep_test.csv";
        apexbench::export_sweep_1d_csv(csv_path, res);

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

        expect_true(lines.size() == 4, "CSV debe tener header + 3 filas");
        for (const std::string& row : lines) {
            expect_true(count_csv_columns(row) == 23, "CSV debe tener 23 columnas por fila");
        }
    }

    void test_sweep_rejects_invalid_inputs() {
        const apexbench::VehicleConfig base = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_baseline.json"));
        const apexbench::TrackConfig oval = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        const apexbench::TrackGeometry geom = apexbench::discretize_track(oval, 1.0);

        expect_throws([&]() {
            apexbench::parse_sweep_parameter("parametro_inexistente");
        }, "id desconocido");

        expect_throws([&]() {
            apexbench::Sweep1DConfig c{};
            c.steps = 1;
            apexbench::run_sweep_1d(base, oval, geom, c);
        }, "steps < 2");

        expect_throws([&]() {
            apexbench::Sweep1DConfig c{};
            c.min_value = 0.60;
            c.max_value = 0.40;
            apexbench::run_sweep_1d(base, oval, geom, c);
        }, "min >= max");

        expect_throws([&]() {
            apexbench::Sweep1DConfig c{};
            c.parameter = apexbench::SweepParameter::MassKg;
            c.min_value = -10.0;
            c.max_value = 200.0;
            apexbench::run_sweep_1d(base, oval, geom, c);
        }, "masa negativa");

        expect_throws([&]() {
            apexbench::Sweep1DConfig c{};
            c.parameter = apexbench::SweepParameter::LltdFront;
            c.min_value = 0.2;
            c.max_value = 1.0;
            apexbench::run_sweep_1d(base, oval, geom, c);
        }, "lltd_front >= 1.0");

        expect_throws([&]() {
            apexbench::Sweep1DConfig c{};
            c.parameter = apexbench::SweepParameter::AeroBalanceFront;
            c.min_value = 0.3;
            c.max_value = 1.2;
            apexbench::run_sweep_1d(base, oval, geom, c);
        }, "aero_balance_front > 1.0");

        expect_throws([&]() {
            apexbench::Sweep1DConfig c{};
            c.parameter = apexbench::SweepParameter::DiffTorqueBiasRatio;
            c.min_value = 0.5;
            c.max_value = 3.0;
            apexbench::run_sweep_1d(base, oval, geom, c);
        }, "diff_torque_bias_ratio < 1.0");

        expect_throws([&]() {
            apexbench::Sweep1DConfig c{};
            c.min_value = std::numeric_limits<double>::quiet_NaN();
            c.max_value = 0.6;
            apexbench::run_sweep_1d(base, oval, geom, c);
        }, "NaN en min_value");

        expect_throws([&]() {
            apexbench::Sweep1DConfig c{};
            c.target_ds_m = 0.0;
            apexbench::run_sweep_1d(base, oval, c);
        }, "target_ds_m <= 0");
    }
}

int main() {

    const std::vector<TestCase> cases = {
        {"metadata_apply_extract_and_ranges", test_metadata_apply_extract_and_ranges},
        {"sweep_mass_monotonic_lap_time", test_sweep_mass_monotonic_lap_time},
        {"sweep_grip_scale_reduces_lap_time", test_sweep_grip_scale_reduces_lap_time},
        {"sweep_lltd_finds_minimum", test_sweep_lltd_finds_minimum},
        {"sweep_warnings_and_csv_export", test_sweep_warnings_and_csv_export},
        {"sweep_rejects_invalid_inputs", test_sweep_rejects_invalid_inputs}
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
    std::cout << "\nResumen sweep: "
              << (cases.size() - static_cast<std::size_t>(failed))
              << " passed, " << failed << " failed (total " << cases.size() << ").\n";
    return (failed == 0) ? 0 : 1;
}