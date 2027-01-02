#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <string>

#include "apexbench/drivetrain.hpp"
#include "apexbench/io.hpp"
#include "apexbench/solver.hpp"
#include "apexbench/types.hpp"



namespace {

    bool near(double a, double b, double eps = 1e-6) {
        return std::abs(a - b) <= eps;
    }

    bool expect(bool cond, const std::string& msg) {
        if (!cond) {
            std::cerr << "[FAIL] " << msg << '\n';
            return false;
        }
        return true;
    }

    template <typename Fn>
    bool expect_throws(Fn&& fn, const std::string& msg) {
        try {
            fn();
        } catch (const std::exception&) {
            return true;
        }
        std::cerr << "[FAIL] se esperaba excepcion: " << msg << '\n';
        return false;
    }

    apexbench::VehicleConfig make_ev_vehicle(apexbench::DriveLayout layout, double regen_W) {
        const std::filesystem::path base_path = std::filesystem::path(APEXBENCH_SOURCE_DIR) / "data" / "vehicles" / "fsae_baseline.json";
        apexbench::VehicleConfig v = apexbench::load_vehicle_json(base_path);
        v.energy_mode = apexbench::EnergyMode::Electric;
        v.motor_efficiency = 0.92;
        v.drive_layout = layout;
        v.battery_capacity_kWh = 6.0;
        v.initial_soc = 0.80;
        v.regen_max_power_W = regen_W;
        v.regen_efficiency = 0.82;
        return v;
    }
}


int main() {
    const std::filesystem::path track_path = std::filesystem::path(APEXBENCH_SOURCE_DIR) / "data" / "tracks" / "oval_test.json";
    const apexbench::TrackConfig track = apexbench::load_track_json(track_path);
    const apexbench::TrackGeometry geom = apexbench::discretize_track(track, 1.0);


    {
        apexbench::VehicleConfig v_front = make_ev_vehicle(apexbench::DriveLayout::Rwd, 0.0);
        v_front.brake_bias_front = 0.88;
        const auto res_f = apexbench::solve_lap(v_front, track, geom, apexbench::SolverModel::LoadTransfer);

        apexbench::VehicleConfig v_rear = make_ev_vehicle(apexbench::DriveLayout::Rwd, 0.0);
        v_rear.brake_bias_front = 0.35;
        const auto res_r = apexbench::solve_lap(v_rear, track, geom, apexbench::SolverModel::LoadTransfer);

        if (!expect(res_f.summary.braking_fraction > 0.0 && res_r.summary.braking_fraction > 0.0, "oval_test debe tener distancia de frenada > 0")) {
            return 1;
        }
        if (!expect(near(res_f.summary.front_brake_limit_fraction + res_f.summary.rear_brake_limit_fraction, res_f.summary.braking_fraction, 1e-9), "front + rear brake limit deben sumar braking_fraction (bias delantero)")) {
            return 1;
        }
        if (!expect(near(res_r.summary.front_brake_limit_fraction + res_r.summary.rear_brake_limit_fraction, res_r.summary.braking_fraction, 1e-9), "front + rear brake limit deben sumar braking_fraction (bias trasero)")) {
            return 1;
        }
        if (!expect(res_f.summary.front_brake_limit_fraction > res_r.summary.front_brake_limit_fraction, "mayor brake_bias_front debe aumentar la fraccion limitada adelante")) {
            return 1;
        }
        if (!expect(res_r.summary.rear_brake_limit_fraction > res_f.summary.rear_brake_limit_fraction, "menor brake_bias_front debe aumentar la fraccion limitada atras")) {
            return 1;
        }
    }

    {
        const auto r_fwd = apexbench::solve_lap(make_ev_vehicle(apexbench::DriveLayout::Fwd, 25000.0), track, geom, apexbench::SolverModel::LoadTransfer).summary;
        const auto r_rwd = apexbench::solve_lap(make_ev_vehicle(apexbench::DriveLayout::Rwd, 25000.0), track, geom, apexbench::SolverModel::LoadTransfer).summary;
        const auto r_awd = apexbench::solve_lap(make_ev_vehicle(apexbench::DriveLayout::Awd, 25000.0), track, geom, apexbench::SolverModel::LoadTransfer).summary;

        if (!expect(r_fwd.regen_energy_front_kWh > 0.0 && near(r_fwd.regen_energy_rear_kWh, 0.0, 1e-12),"FWD auto debe regenerar solo en el eje delantero")) {
            return 1;
        }
        if (!expect(r_rwd.regen_energy_rear_kWh > 0.0 && near(r_rwd.regen_energy_front_kWh, 0.0, 1e-12), "RWD auto debe regenerar solo en el eje trasero")) {
            return 1;
        }
        if (!expect(r_awd.regen_energy_front_kWh > 0.0 && r_awd.regen_energy_rear_kWh > 0.0 && near(r_awd.regen_energy_front_kWh + r_awd.regen_energy_rear_kWh, r_awd.regen_energy_kWh, 1e-12), "AWD auto debe regenerar en ambos ejes y conservar la suma")) {
            return 1;
        }
    }

    {
        apexbench::VehicleConfig v_f_only = make_ev_vehicle(apexbench::DriveLayout::Awd, 25000.0);
        v_f_only.regen_bias_front = 1.0;
        const auto s_f = apexbench::solve_lap(v_f_only, track, geom, apexbench::SolverModel::LoadTransfer).summary;
        if (!expect(s_f.regen_energy_front_kWh > 0.0 && near(s_f.regen_energy_rear_kWh, 0.0, 1e-12), "regen_bias_front=1.0 debe regenerar solo adelante")) {
            return 1;
        }

        apexbench::VehicleConfig v_r_only = make_ev_vehicle(apexbench::DriveLayout::Awd, 25000.0);
        v_r_only.regen_bias_front = 0.0;
        const auto s_r = apexbench::solve_lap(v_r_only, track, geom, apexbench::SolverModel::LoadTransfer).summary;
        if (!expect(s_r.regen_energy_rear_kWh > 0.0 && near(s_r.regen_energy_front_kWh, 0.0, 1e-12), "regen_bias_front=0.0 debe regenerar solo atras")) {
            return 1;
        }

        apexbench::VehicleConfig v_split = make_ev_vehicle(apexbench::DriveLayout::Awd, 40000.0);
        v_split.regen_bias_front = 0.60;
        v_split.initial_soc = 0.9999;
        const auto s_split = apexbench::solve_lap(v_split, track, geom, apexbench::SolverModel::LoadTransfer).summary;
        if (!expect(near(s_split.regen_energy_front_kWh + s_split.regen_energy_rear_kWh, s_split.regen_energy_kWh, 1e-12), "clamp de SOC debe conservar regen_front + regen_rear == regen_total")) {
            return 1;
        }
    }

    {
        const auto tmp_default = std::filesystem::temp_directory_path() / "apex_regen_bias_default.json";
        apexbench::VehicleConfig v_auto = make_ev_vehicle(apexbench::DriveLayout::Rwd, 15000.0);
        apexbench::save_vehicle_json(tmp_default, v_auto);
        std::ifstream in(tmp_default);
        const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        in.close();
        std::filesystem::remove(tmp_default);
        if (!expect(text.find("regen_bias_front") == std::string::npos, "save_vehicle_json debe omitir regen_bias_front cuando vale -1.0")) {
            return 1;
        }    
        if (!expect(text.find("track_front_m") != std::string::npos, "save_vehicle_json debe incluir track_front_m")) {
            return 1;
        }

        const auto tmp_custom = std::filesystem::temp_directory_path() / "apex_regen_bias_custom.json";
        apexbench::VehicleConfig v_custom = make_ev_vehicle(apexbench::DriveLayout::Awd, 20000.0);
        v_custom.regen_bias_front = 0.55;
        apexbench::save_vehicle_json(tmp_custom, v_custom);
        const apexbench::VehicleConfig loaded = apexbench::load_vehicle_json(tmp_custom);
        std::filesystem::remove(tmp_custom);
        if (!expect(near(loaded.regen_bias_front, 0.55, 1e-9), "round-trip JSON debe preservar regen_bias_front")) {
            return 1;
        }

        if (!expect_throws([&]() {
            apexbench::VehicleConfig bad = make_ev_vehicle(apexbench::DriveLayout::Awd, 20000.0);
            bad.regen_bias_front = -0.5;
            apexbench::validate_drivetrain_config(bad, "test");
        }, "regen_bias_front = -0.5")) {
            return 1;
        }

        if (!expect_throws([&]() {
            apexbench::VehicleConfig bad = make_ev_vehicle(apexbench::DriveLayout::Awd, 20000.0);
            bad.regen_bias_front = 1.2;
            apexbench::validate_drivetrain_config(bad, "test");
        }, "regen_bias_front = 1.2")) {
            return 1;
        }
    }

    std::cout << "[OK] test_brake_regen_axle paso todas las verificaciones.\n";
    return 0;
}