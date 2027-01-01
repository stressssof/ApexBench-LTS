#include <cmath>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>
#include <system_error>

#include "apexbench/io.hpp"
#include "apexbench/solver.hpp"
#include "apexbench/stint.hpp"
#include "apexbench/tire_model.hpp"
#include "apexbench/track_io.hpp"


namespace {

    void check(bool cond, const std::string& msg) {
        if (!cond) {
            throw std::runtime_error("FAIL: " + msg);
        }
    }

    apexbench::VehicleConfig make_thermal_vehicle(bool enabled, double init_temp_C = 25.0) {
        apexbench::VehicleConfig v{};
        v.schema_version = "1.0";
        v.name = "Thermal Test FSAE";
        v.mass_kg = 280.0;
        v.wheelbase_m = 1.55;
        v.cg_height_m = 0.28;
        v.front_weight_dist = 0.48;
        v.track_front_m = 1.22;
        v.track_rear_m = 1.20;
        v.lltd_front = 0.48;
        v.brake_bias_front = 0.65;
        v.frontal_area_m2 = 1.1;
        v.cl = 1.2;
        v.cd = 0.85;
        v.aero_balance_front = 0.45;
        v.mu_lat = 1.5;
        v.mu_long_accel = 1.4;
        v.mu_long_brake = 1.6;
        v.load_sensitivity = 0.00015;
        v.max_power_W = 60000.0;
        v.drivetrain_efficiency = 0.90;
        v.max_speed_mps = 45.0;
        v.rolling_resistance_coeff = 0.015;
        v.drive_layout = apexbench::DriveLayout::Rwd;
        v.powertrain_mode = apexbench::PowertrainMode::ConstantPower;
        v.energy_mode = apexbench::EnergyMode::Electric;
        v.motor_efficiency = 0.92;
        v.tire_thermal.enabled = enabled;
        v.tire_thermal.ambient_temp_C = 25.0;
        v.tire_thermal.initial_temp_front_C = init_temp_C;
        v.tire_thermal.initial_temp_rear_C = init_temp_C;
        v.tire_thermal.optimal_temp_C = 85.0;
        v.tire_thermal.temp_window_C = 65.0;
        v.tire_thermal.min_grip_factor = 0.80;
        v.tire_thermal.thermal_capacity_J_per_C = 1200.0;
        v.tire_thermal.cooling_base_W_per_C = 8.0;
        v.tire_thermal.cooling_speed_W_per_C_mps = 0.6;
        v.tire_thermal.heating_coeff = 0.055;
        return v;
    }

    apexbench::TrackConfig make_oval_track() {
        apexbench::TrackConfig t{};
        t.schema_version = "1.0";
        t.name = "Thermal Oval";
        t.closed_loop = true;
        t.air_density_kgpm3 = 1.225;
        t.segments.push_back({"S1", apexbench::SegmentType::Straight, 100.0, 0.0, 1.0, 0.0, 0.0});
        t.segments.push_back(apexbench::make_arc_segment("C1", apexbench::SegmentType::LeftCorner, 25.0, 180.0, 1.0, 0.0, 0.0));
        t.segments.push_back({"S2", apexbench::SegmentType::Straight, 100.0, 0.0, 1.0, 0.0, 0.0});
        t.segments.push_back(apexbench::make_arc_segment("C2", apexbench::SegmentType::LeftCorner, 25.0, 180.0, 1.0, 0.0, 0.0));
        return t;
    }
}


int main() {

    const auto oval = make_oval_track();
    const auto geom = apexbench::discretize_track(oval, 1.0);

    {
        apexbench::TireThermalConfig tc{};
        tc.enabled = true;
        tc.optimal_temp_C = 85.0;
        tc.temp_window_C = 65.0;
        tc.min_grip_factor = 0.80;

        check(std::abs(apexbench::tire_thermal_grip_factor(tc, 85.0) - 1.0) < 1e-12, "peak at optimal temp");
        const double cold = apexbench::tire_thermal_grip_factor(tc, 55.0);
        const double hot = apexbench::tire_thermal_grip_factor(tc, 115.0);
        check(std::abs(cold - hot) < 1e-12, "symmetric grip curve around optimal temp");
        check(cold < 1.0 && cold > 0.80, "intermediate grip inside window");
        check(std::abs(apexbench::tire_thermal_grip_factor(tc, 250.0) - 0.80) < 1e-12, "clamp at min_grip_factor");

        tc.enabled = false;
        check(std::abs(apexbench::tire_thermal_grip_factor(tc, 20.0) - 1.0) < 1e-12, "disabled returns 1.0");
    }

    {
        apexbench::TireThermalConfig tc{};
        tc.enabled = true;
        tc.ambient_temp_C = 25.0;
        tc.thermal_capacity_J_per_C = 1000.0;
        tc.cooling_base_W_per_C = 10.0;
        tc.cooling_speed_W_per_C_mps = 0.5;

        const double cooled = apexbench::step_axle_temp_C(tc, 100.0, 0.0, 20.0, 10.0);
        check(cooled < 100.0 && cooled > 25.0, "pure cooling moves toward ambient");

        const double eq = apexbench::step_axle_temp_C(tc, 25.0, 1000.0, 20.0, 10000.0);
        const double expected_eq = 25.0 + 1000.0 / (10.0 + 0.5 * 20.0);
        check(std::abs(eq - expected_eq) < 1e-4, "steady-state equilibrium mismatch");

        tc.cooling_base_W_per_C = 0.0;
        tc.cooling_speed_W_per_C_mps = 0.0;
        const double adiab = apexbench::step_axle_temp_C(tc, 30.0, 500.0, 10.0, 4.0);
        check(std::abs(adiab - 32.0) < 1e-9, "adiabatic heating mismatch");
    }

    {
        const auto v_off = make_thermal_vehicle(false, 25.0);
        const auto r_off = apexbench::solve_lap(v_off, oval, geom, apexbench::SolverModel::LoadTransfer);
        check(std::abs(r_off.samples.front().tire_grip_front_mult - 1.0) < 1e-12, "disabled mult must be 1.0");

        const auto r_cold = apexbench::solve_lap(make_thermal_vehicle(true, 25.0), oval, geom, apexbench::SolverModel::LoadTransfer);
        const auto r_opt = apexbench::solve_lap(make_thermal_vehicle(true, 85.0), oval, geom, apexbench::SolverModel::LoadTransfer);
        const auto r_hot = apexbench::solve_lap(make_thermal_vehicle(true, 150.0), oval, geom, apexbench::SolverModel::LoadTransfer);

        check(r_opt.summary.lap_time_s < r_cold.summary.lap_time_s, "optimal temp must be faster than cold");
        check(r_opt.summary.lap_time_s < r_hot.summary.lap_time_s, "optimal temp must be faster than overheated");
        check(r_cold.summary.final_tire_temp_rear_C > r_cold.summary.final_tire_temp_front_C, "RWD rear axle should run hotter than front axle");
        check(r_cold.summary.final_tire_temp_front_C > 25.0, "front tire should warm up over lap");
    }

    {
        apexbench::StintConfig cfg{};
        cfg.laps = 5;
        cfg.model = apexbench::SolverModel::LoadTransfer;
        const auto stint = apexbench::run_stint(make_thermal_vehicle(true, 25.0), oval, cfg);
        check(stint.completed_laps == 5, "stint should complete 5 laps");
        for (std::size_t i = 1; i < stint.laps.size(); ++i) {
            check(std::abs(stint.laps[i].start_tire_temp_front_C - stint.laps[i - 1].end_tire_temp_front_C) < 1e-9, "front temp continuity mismatch across laps");
            check(std::abs(stint.laps[i].start_tire_temp_rear_C - stint.laps[i - 1].end_tire_temp_rear_C) < 1e-9, "rear temp continuity mismatch across laps");
        }
        check(stint.laps.back().end_tire_temp_rear_C > stint.laps.front().end_tire_temp_rear_C, "rear temp should climb during cold stint");
        check(stint.laps.back().lap_time_s < stint.laps.front().lap_time_s, "warming up toward optimal window should improve lap time");
    }

    {
        const auto tmp = std::filesystem::temp_directory_path() / "apexbench_test_tire_thermal.json";
        const auto v_save = make_thermal_vehicle(true, 33.5);
        apexbench::save_vehicle_json(tmp, v_save);
        const auto v_load = apexbench::load_vehicle_json(tmp);
        std::error_code ec;
        std::filesystem::remove(tmp, ec);

        check(v_load.tire_thermal.enabled, "JSON round-trip enabled mismatch");
        check(std::abs(v_load.tire_thermal.initial_temp_front_C - 33.5) < 1e-9, "JSON round-trip initial_temp_front_C");
        check(std::abs(v_load.tire_thermal.heating_coeff - 0.055) < 1e-9, "JSON round-trip heating_coeff");

        const auto tmp_bad = std::filesystem::temp_directory_path() / "apexbench_test_tire_thermal_bad.json";
        bool threw = false;
        try {
            auto bad = make_thermal_vehicle(true, 25.0);
            bad.tire_thermal.temp_window_C = -10.0;
            apexbench::save_vehicle_json(tmp_bad, bad);
            (void)apexbench::load_vehicle_json(tmp_bad);
        } catch (const std::exception&) {
            threw = true;
        }
        std::filesystem::remove(tmp_bad, ec);
        check(threw, "negative temp_window_C must throw");
    }

    std::cout << "test_tire_thermal: ALL PASSED\n";
    return 0;
}