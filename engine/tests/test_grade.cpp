#include <cmath>
#include <filesystem>
#include <iostream>
#include <numbers>
#include <stdexcept>
#include <string>

#include "apexbench/io.hpp"
#include "apexbench/solver.hpp"
#include "apexbench/track_io.hpp"




namespace {

    constexpr double kDegToRad = std::numbers::pi / 180.0;

    void check(bool cond, const std::string& msg) {
        if (!cond) {
            throw std::runtime_error("FAIL: " + msg);
        }
    }

    apexbench::VehicleConfig make_test_vehicle() {
        apexbench::VehicleConfig v{};
        v.schema_version = "1.0";
        v.name = "Grade Test FSAE";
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
        v.max_power_W = 60000.0;
        v.drivetrain_efficiency = 0.90;
        v.max_speed_mps = 45.0;
        v.rolling_resistance_coeff = 0.015;
        v.drive_layout = apexbench::DriveLayout::Rwd;
        v.powertrain_mode = apexbench::PowertrainMode::ConstantPower;
        v.energy_mode = apexbench::EnergyMode::Electric;
        v.motor_efficiency = 0.92;
        return v;
    }
    

    apexbench::TrackConfig make_straight_track(double grade_deg, double len_m = 120.0) {
        apexbench::TrackConfig t{};
        t.schema_version = "1.0";
        t.name = "Grade Straight";
        t.closed_loop = false;
        t.air_density_kgpm3 = 1.225;
        apexbench::TrackSegment s{};
        s.name = "Main";
        s.type = apexbench::SegmentType::Straight;
        s.length_m = len_m;
        s.radius_m = 0.0;
        s.grip_scale = 1.0;
        s.grade_deg = grade_deg;
        t.segments.push_back(s);
        return t;
    }
}

int main() {

    const auto veh = make_test_vehicle();

    {
        apexbench::TrackConfig t{};
        t.schema_version = "1.0";
        t.name = "Hill Loop";
        t.air_density_kgpm3 = 1.225;
        t.segments.push_back({"Up", apexbench::SegmentType::Straight, 100.0, 0.0, 1.0, 0.0, 10.0});
        t.segments.push_back({"Down", apexbench::SegmentType::Straight, 100.0, 0.0, 1.0, 0.0, -10.0});
        const auto geom = apexbench::discretize_track(t, 1.0);
        const double expected_peak = 100.0 * std::sin(10.0 * kDegToRad);
        check(std::abs(geom.points[100].elevation_m - expected_peak) < 1e-4, "elevation peak mismatch");
        check(std::abs(geom.end_elevation_m) < 1e-4, "end elevation should return to ~0 m");
    }

    {
        const auto trk = make_straight_track(0.0);
        const auto wl_flat = apexbench::compute_wheel_loads(veh, trk, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        const double g_rad = 15.0 * kDegToRad;
        const auto wl_up = apexbench::compute_wheel_loads(veh, trk, 0.0, 0.0, 0.0, 0.0, 0.0, g_rad);
        const double expected_total = veh.mass_kg * apexbench::kGravityMps2 * std::cos(g_rad);
        check(std::abs((wl_up.fz_front_axle_N + wl_up.fz_rear_axle_N) - expected_total) < 1e-3, "normal load should scale with cos(grade)");
        check(wl_up.fz_rear_axle_N > wl_flat.fz_rear_axle_N, "uphill should transfer load to rear axle");
        check(wl_up.fz_front_axle_N < wl_flat.fz_front_axle_N, "uphill should unload front axle");
    }

    for (const auto model : {apexbench::SolverModel::PointMass, apexbench::SolverModel::LoadTransfer}) {
        const auto trk_up = make_straight_track(12.0);
        const auto trk_flat = make_straight_track(0.0);
        const auto trk_down = make_straight_track(-12.0);

        const auto r_up = apexbench::solve_lap(veh, trk_up, apexbench::discretize_track(trk_up, 1.0), model);
        const auto r_flat = apexbench::solve_lap(veh, trk_flat, apexbench::discretize_track(trk_flat, 1.0), model);
        const auto r_down = apexbench::solve_lap(veh, trk_down, apexbench::discretize_track(trk_down, 1.0), model);

        check(r_up.summary.total_energy_kWh > r_flat.summary.total_energy_kWh, "uphill must consume more energy than flat");
        check(r_down.summary.total_energy_kWh < r_flat.summary.total_energy_kWh, "downhill must consume less energy than flat");
        check(std::abs(r_up.samples.front().grade_deg - 12.0) < 1e-6, "telemetry grade_deg mismatch");
    }

    {
        apexbench::TrackConfig t_flat{};
        t_flat.schema_version = "1.0";
        t_flat.name = "Corner Flat";
        t_flat.closed_loop = true;
        t_flat.air_density_kgpm3 = 1.225;
        t_flat.segments.push_back(apexbench::make_arc_segment("C1", apexbench::SegmentType::LeftCorner, 20.0, 360.0, 1.0, 0.0, 0.0));

        apexbench::TrackConfig t_grade = t_flat;
        t_grade.segments[0].grade_deg = 15.0;

        const auto r_flat = apexbench::solve_lap(veh, t_flat, apexbench::discretize_track(t_flat, 1.0), apexbench::SolverModel::PointMass);
        const auto r_grade = apexbench::solve_lap(veh, t_grade, apexbench::discretize_track(t_grade, 1.0), apexbench::SolverModel::PointMass);
        check(r_grade.samples.front().v_apex_mps < r_flat.samples.front().v_apex_mps, "cornering on 15 deg grade should lower v_apex_mps (flat=" + std::to_string(r_flat.samples.front().v_apex_mps) + ", grade=" + std::to_string(r_grade.samples.front().v_apex_mps) + ")");
        check(r_grade.summary.min_speed_mps < r_flat.summary.min_speed_mps, "cornering on 15 deg grade should lower pure lateral limit");
    }

    {
        const auto tmp = std::filesystem::temp_directory_path() / "apexbench_test_grade.json";
        const auto t_save = make_straight_track(7.5, 80.0);
        apexbench::save_track_json(tmp, t_save);
        const auto t_load = apexbench::load_track_json(tmp);
        std::filesystem::remove(tmp);
        check(std::abs(t_load.segments[0].grade_deg - 7.5) < 1e-9, "JSON round-trip grade_deg mismatch");

        bool threw = false;
        try {
            apexbench::validate_track_config(make_straight_track(35.0), "bad");
        } catch (const std::exception&) {
            threw = true;
        }
        check(threw, "grade_deg > 30 should throw");
    }

    std::cout << "test_grade: ALL PASSED\n";
    return 0;
}