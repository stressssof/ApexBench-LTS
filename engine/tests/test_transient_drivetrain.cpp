#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "apexbench/drivetrain.hpp"
#include "apexbench/io.hpp"
#include "apexbench/solver.hpp"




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
            oss << std::fixed << std::setprecision(9) << label << ": obtenido=" << actual << ", esperado=" << expected << ", diff=" << diff << ", tol=" << tol;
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

    apexbench::VehicleConfig make_torque_curve_vehicle() {
        apexbench::VehicleConfig v = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_baseline.json"));
        v.powertrain_mode = apexbench::PowertrainMode::TorqueCurve;
        v.torque_curve = {
            {2000.0, 35.0},
            {6000.0, 50.0},
            {10000.0, 52.0},
            {12000.0, 44.0}
        };
        v.gear_ratios = {2.75, 2.05, 1.60, 1.30};
        v.final_drive = 3.6;
        v.wheel_radius_m = 0.23;
        v.idle_rpm = 2000.0;
        v.max_rpm = 12000.0;
        v.shift_rpm = 11500.0;
        v.max_speed_mps = 65.0;
        v.shift_time_s = 0.0;
        v.engine_inertia_kgm2 = 0.0;
        v.wheel_inertia_total_kgm2 = 0.0;
        return v;
    }

    apexbench::TrackConfig make_drag_straight(double length_m) {
        apexbench::TrackConfig t{};
        t.schema_version = "1.0";
        t.name = "Drag Straight Test";
        t.closed_loop = false;
        t.air_density_kgpm3 = 1.225;
        apexbench::TrackSegment seg{};
        seg.name = "Main Straight";
        seg.type = apexbench::SegmentType::Straight;
        seg.length_m = length_m;
        seg.radius_m = 0.0;
        seg.grip_scale = 1.0;
        t.segments.push_back(seg);
        return t;
    }

    void test_zero_defaults_omitted_in_json() {
        const apexbench::VehicleConfig base = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_baseline.json"));
        const auto tmp = std::filesystem::temp_directory_path() / "apex_transient_zero.json";
        apexbench::save_vehicle_json(tmp, base);
        std::ifstream in(tmp);
        std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        in.close();
        std::filesystem::remove(tmp);

        expect_true(text.find("shift_time_s") == std::string::npos, "debe omitir shift_time_s cuando es 0");
        expect_true(text.find("engine_inertia_kgm2") == std::string::npos, "debe omitir engine_inertia_kgm2 cuando es 0");
        expect_true(text.find("wheel_inertia_total_kgm2") == std::string::npos, "debe omitir wheel_inertia_total_kgm2 cuando es 0");
    }

    void test_effective_mass_formula_and_inertia_slows_accel() {
        apexbench::VehicleConfig v_zero = make_torque_curve_vehicle();
        apexbench::VehicleConfig v_inert = v_zero;
        v_inert.wheel_inertia_total_kgm2 = 1.2;
        v_inert.engine_inertia_kgm2 = 0.08;

        const apexbench::DrivetrainModel m_inert = apexbench::build_drivetrain_model(v_inert);
        const double inv_r2 = 1.0 / (v_inert.wheel_radius_m * v_inert.wheel_radius_m);
        const double total_r1 = v_inert.gear_ratios[0] * v_inert.final_drive;
        const double expected_m1 = v_inert.mass_kg + v_inert.wheel_inertia_total_kgm2 * inv_r2 + v_inert.engine_inertia_kgm2 * total_r1 * total_r1 * inv_r2;

        expect_near(apexbench::effective_mass_kg(v_inert.mass_kg, m_inert, 1, true), expected_m1, 1e-9, "m_eff en 1a marcha");
        expect_near(apexbench::effective_mass_kg(v_inert.mass_kg, m_inert, 0, false), v_inert.mass_kg + v_inert.wheel_inertia_total_kgm2 * inv_r2, 1e-9, "m_eff desembragado (solo ruedas)");

        const apexbench::TrackConfig drag = make_drag_straight(250.0);
        const apexbench::TrackGeometry g_drag = apexbench::discretize_track(drag, 1.0);
        for (const auto model : {apexbench::SolverModel::PointMass, apexbench::SolverModel::LoadTransfer}) {
            const auto r_zero = apexbench::solve_lap(v_zero, drag, g_drag, model);
            const auto r_inert = apexbench::solve_lap(v_inert, drag, g_drag, model);
            expect_true(r_inert.summary.lap_time_s > r_zero.summary.lap_time_s + 0.05, "mayor inercia rotacional debe ralentizar la aceleracion");
        }

        const apexbench::TrackConfig oval = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        const apexbench::TrackGeometry g_oval = apexbench::discretize_track(oval, 1.0);
        const auto o_zero = apexbench::solve_lap(v_zero, oval, g_oval, apexbench::SolverModel::LoadTransfer);
        const auto o_inert = apexbench::solve_lap(v_inert, oval, g_oval, apexbench::SolverModel::LoadTransfer);
        expect_near(o_inert.summary.min_speed_mps, o_zero.summary.min_speed_mps, 1e-3, "velocidad minima de curva invariante ante inercia rotacional");
    }

    void test_shift_time_causes_power_cut_and_slower_lap() {
        apexbench::VehicleConfig v0 = make_torque_curve_vehicle();
        apexbench::VehicleConfig v1 = v0;
        v1.shift_time_s = 0.15;
        apexbench::VehicleConfig v2 = v0;
        v2.shift_time_s = 0.30;

        const apexbench::TrackConfig drag = make_drag_straight(350.0);
        const apexbench::TrackGeometry g = apexbench::discretize_track(drag, 1.0);

        const auto r0 = apexbench::solve_lap(v0, drag, g, apexbench::SolverModel::LoadTransfer);
        const auto r1 = apexbench::solve_lap(v1, drag, g, apexbench::SolverModel::LoadTransfer);
        const auto r2 = apexbench::solve_lap(v2, drag, g, apexbench::SolverModel::LoadTransfer);

        expect_true(r1.summary.shift_events >= 1, "debe registrar al menos un upshift en 350 m");
        expect_true(r1.summary.shift_events <= 3, "no debe haber chattering de cambios (max 3 upshifts)");
        expect_true(r1.summary.lap_time_s > r0.summary.lap_time_s + 0.05, "shift_time 0.15 s debe aumentar tiempo en recta");
        expect_true(r2.summary.lap_time_s > r1.summary.lap_time_s + 0.05, "shift_time 0.30 s debe ser mas lento que 0.15 s");
        expect_near(r1.summary.total_shift_time_s, static_cast<double>(r1.summary.shift_events) * v1.shift_time_s, 0.05, "tiempo total en corte acorde al numero de cambios");

        bool saw_shifting_phase = false;
        for (const auto& s : r1.samples) {
            if (s.phase == "shifting") {
                saw_shifting_phase = true;
                expect_near(s.throttle, 0.0, 1e-12, "throttle = 0 durante shifting");
                expect_near(s.power_kW, 0.0, 1e-12, "power_kW = 0 durante shifting");
            }
        }
        expect_true(saw_shifting_phase, "debe existir al menos un nodo con phase=shifting");
    }

    void test_constant_power_wheel_inertia_and_roundtrip_validation() {
        apexbench::VehicleConfig cp = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_baseline.json"));
        cp.wheel_radius_m = 0.23;
        cp.wheel_inertia_total_kgm2 = 1.6;
        const apexbench::TrackConfig drag = make_drag_straight(200.0);
        const apexbench::TrackGeometry g = apexbench::discretize_track(drag, 1.0);
        const auto r_cp_inert = apexbench::solve_lap(cp, drag, g, apexbench::SolverModel::PointMass);

        apexbench::VehicleConfig cp0 = cp;
        cp0.wheel_inertia_total_kgm2 = 0.0;
        const auto r_cp0 = apexbench::solve_lap(cp0, drag, g, apexbench::SolverModel::PointMass);
        expect_true(r_cp_inert.summary.lap_time_s > r_cp0.summary.lap_time_s + 0.02, "wheel_inertia tambien aplica en constant_power con wheel_radius_m > 0");

        apexbench::VehicleConfig tc = make_torque_curve_vehicle();
        tc.shift_time_s = 0.12;
        tc.engine_inertia_kgm2 = 0.05;
        tc.wheel_inertia_total_kgm2 = 1.1;

        const auto tmp = std::filesystem::temp_directory_path() / "apex_transient_roundtrip.json";
        apexbench::save_vehicle_json(tmp, tc);
        const apexbench::VehicleConfig reloaded = apexbench::load_vehicle_json(tmp);
        std::filesystem::remove(tmp);

        expect_near(reloaded.shift_time_s, 0.12, 1e-9, "roundtrip shift_time_s");
        expect_near(reloaded.engine_inertia_kgm2, 0.05, 1e-9, "roundtrip engine_inertia_kgm2");
        expect_near(reloaded.wheel_inertia_total_kgm2, 1.1, 1e-9, "roundtrip wheel_inertia_total_kgm2");

        expect_throws([&]() {
            apexbench::VehicleConfig bad = tc;
            bad.shift_time_s = 2.5;
            apexbench::validate_drivetrain_config(bad, "bad_shift_high");
        }, "shift_time_s > 2.0");

        expect_throws([&]() {
            apexbench::VehicleConfig bad = tc;
            bad.engine_inertia_kgm2 = -0.01;
            apexbench::validate_drivetrain_config(bad, "bad_eng_inertia_neg");
        }, "engine_inertia_kgm2 < 0");

        expect_throws([&]() {
            apexbench::VehicleConfig bad = cp0;
            bad.shift_time_s = 0.1;
            apexbench::validate_drivetrain_config(bad, "bad_shift_cp");
        }, "shift_time_s en constant_power");

        expect_throws([&]() {
            apexbench::VehicleConfig bad = cp0;
            bad.wheel_radius_m = 0.0;
            bad.wheel_inertia_total_kgm2 = 1.0;
            apexbench::validate_drivetrain_config(bad, "bad_wheel_inertia_no_radius");
        }, "wheel_inertia sin wheel_radius_m");
    }
}


int main() {

    const std::vector<TestCase> cases = {
        {"zero_defaults_omitted_in_json", test_zero_defaults_omitted_in_json},
        {"effective_mass_formula_and_inertia_slows_accel", test_effective_mass_formula_and_inertia_slows_accel},
        {"shift_time_causes_power_cut_and_slower_lap", test_shift_time_causes_power_cut_and_slower_lap},
        {"constant_power_wheel_inertia_and_roundtrip_validation", test_constant_power_wheel_inertia_and_roundtrip_validation}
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
    std::cout << "\nResumen transient drivetrain: " << (cases.size() - static_cast<std::size_t>(failed)) << " passed, " << failed << " failed (total " << cases.size() << ").\n";
    return (failed == 0) ? 0 : 1;
}