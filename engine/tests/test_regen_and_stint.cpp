#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "apexbench/drivetrain.hpp"
#include "apexbench/io.hpp"
#include "apexbench/solver.hpp"
#include "apexbench/stint.hpp"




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

    apexbench::VehicleConfig make_ev_vehicle(apexbench::DriveLayout layout, double regen_W) {
        apexbench::VehicleConfig v = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_baseline.json"));
        v.energy_mode = apexbench::EnergyMode::Electric;
        v.motor_efficiency = 0.92;
        v.drive_layout = layout;
        v.battery_capacity_kWh = 6.0;
        v.initial_soc = 0.80;
        v.regen_max_power_W = regen_W;
        v.regen_efficiency = 0.82;
        return v;
    }

    void test_defaults_omitted_and_regen_disabled_in_baseline() {
        const apexbench::VehicleConfig base = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_baseline.json"));
        const apexbench::TrackConfig oval = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        const apexbench::TrackGeometry geom = apexbench::discretize_track(oval, 1.0);
        const auto res = apexbench::solve_lap(base, oval, geom, apexbench::SolverModel::LoadTransfer);

        expect_near(res.summary.regen_energy_kWh, 0.0, 1e-12, "baseline sin regen");
        expect_near(res.summary.net_energy_kWh, res.summary.total_energy_kWh, 1e-12, "net == total sin regen");

        const auto tmp = std::filesystem::temp_directory_path() / "apex_regen_default.json";
        apexbench::save_vehicle_json(tmp, base);
        std::ifstream in(tmp);
        std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        in.close();
        std::filesystem::remove(tmp);

        expect_true(text.find("battery_capacity_kWh") == std::string::npos, "debe omitir battery_capacity_kWh");
        expect_true(text.find("regen_max_power_W") == std::string::npos, "debe omitir regen_max_power_W");
        expect_true(text.find("initial_soc") == std::string::npos, "debe omitir initial_soc por defecto");
        expect_true(text.find("regen_efficiency") == std::string::npos, "debe omitir regen_efficiency por defecto");
    }

    void test_electric_regen_recovers_energy_and_tracks_soc() {
        const apexbench::TrackConfig oval = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        const apexbench::TrackGeometry geom = apexbench::discretize_track(oval, 1.0);

        const auto ev_noregen = make_ev_vehicle(apexbench::DriveLayout::Rwd, 0.0);
        const auto ev_rwd = make_ev_vehicle(apexbench::DriveLayout::Rwd, 25000.0);
        const auto ev_awd = make_ev_vehicle(apexbench::DriveLayout::Awd, 25000.0);

        const auto r_none = apexbench::solve_lap(ev_noregen, oval, geom, apexbench::SolverModel::LoadTransfer);
        const auto r_rwd = apexbench::solve_lap(ev_rwd, oval, geom, apexbench::SolverModel::LoadTransfer);
        const auto r_awd = apexbench::solve_lap(ev_awd, oval, geom, apexbench::SolverModel::LoadTransfer);

        expect_true(r_rwd.summary.regen_energy_kWh > 0.0, "RWD EV con regen debe recuperar energia");
        expect_true(r_rwd.summary.net_energy_kWh < r_none.summary.net_energy_kWh, "regen debe reducir la energia neta consumida");
        expect_true(r_rwd.summary.net_energy_kWh > 0.0, "energia neta en vuelta cerrada debe seguir > 0"); 
        expect_true(r_awd.summary.regen_energy_kWh >= r_rwd.summary.regen_energy_kWh, "AWD debe recuperar >= que RWD a igual limite de potencia");

        const double expected_soc = ev_rwd.initial_soc - (r_rwd.summary.net_energy_kWh / ev_rwd.battery_capacity_kWh);
        expect_near(r_rwd.summary.final_soc, expected_soc, 1e-9, "conservacion exacta de SOC");
        expect_true(r_rwd.summary.min_soc <= r_rwd.summary.final_soc, "min_soc <= final_soc");

        const auto tmp = std::filesystem::temp_directory_path() / "apex_ev_regen_roundtrip.json";
        apexbench::save_vehicle_json(tmp, ev_rwd);
        const auto reloaded = apexbench::load_vehicle_json(tmp);
        std::filesystem::remove(tmp);

        expect_near(reloaded.battery_capacity_kWh, 6.0, 1e-9, "roundtrip battery_capacity_kWh");
        expect_near(reloaded.initial_soc, 0.80, 1e-9, "roundtrip initial_soc");
        expect_near(reloaded.regen_max_power_W, 25000.0, 1e-6, "roundtrip regen_max_power_W");
        expect_near(reloaded.regen_efficiency, 0.82, 1e-9, "roundtrip regen_efficiency");

        expect_throws([&]() {
            auto bad = ev_rwd;
            bad.initial_soc = 1.2;
            apexbench::validate_drivetrain_config(bad, "bad_soc");
        }, "initial_soc > 1.0");

        expect_throws([&]() {
            auto bad = ev_rwd;
            bad.energy_mode = apexbench::EnergyMode::Fuel;
            apexbench::validate_drivetrain_config(bad, "regen_in_fuel");
        }, "regen en modo fuel");
    }

    void test_stint_tire_degradation_monotonic_and_floor() {
        const apexbench::VehicleConfig base = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_baseline.json"));
        const apexbench::TrackConfig oval = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        const apexbench::TrackGeometry geom = apexbench::discretize_track(oval, 1.0);
        const auto single = apexbench::solve_lap(base, oval, geom, apexbench::SolverModel::LoadTransfer);

        apexbench::StintConfig cfg{};
        cfg.laps = 5;
        cfg.grip_drop_per_lap = 0.05;
        cfg.min_grip_scale = 0.85;
        cfg.update_fuel_mass = false;

        const apexbench::StintResult stint = apexbench::run_stint(base, oval, cfg);
        expect_true(stint.completed_laps == 5, "debe completar 5 vueltas");
        expect_near(stint.laps[0].lap_time_s, single.summary.lap_time_s, 1e-9, "vuelta 1 == solve_lap");
        expect_near(stint.laps[0].grip_multiplier, 1.00, 1e-12, "grip vuelta 1");
        expect_near(stint.laps[1].grip_multiplier, 0.95, 1e-12, "grip vuelta 2");
        expect_near(stint.laps[2].grip_multiplier, 0.90, 1e-12, "grip vuelta 3");
        expect_near(stint.laps[3].grip_multiplier, 0.85, 1e-12, "grip vuelta 4");
        expect_near(stint.laps[4].grip_multiplier, 0.85, 1e-12, "grip piso vuelta 5");

        expect_true(stint.laps[1].lap_time_s > stint.laps[0].lap_time_s, "vuelta 2 > vuelta 1");
        expect_true(stint.laps[2].lap_time_s > stint.laps[1].lap_time_s, "vuelta 3 > vuelta 2");
        expect_true(stint.laps[3].lap_time_s > stint.laps[2].lap_time_s, "vuelta 4 > vuelta 3");
        expect_near(stint.laps[4].lap_time_s, stint.laps[3].lap_time_s, 1e-9, "vuelta 5 == vuelta 4 en piso");
        expect_true(stint.lap_time_degradation_s > 0.1, "degradacion positiva visible");
    }

    void test_stint_electric_soc_cutoff_and_fuel_mass_reduction() {
        const apexbench::TrackConfig oval = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));

        auto ev = make_ev_vehicle(apexbench::DriveLayout::Rwd, 15000.0);
        ev.battery_capacity_kWh = 0.80;
        ev.initial_soc = 0.80;

        apexbench::StintConfig ev_cfg{};
        ev_cfg.laps = 20;
        ev_cfg.min_soc_cutoff = 0.25;
        const apexbench::StintResult ev_stint = apexbench::run_stint(ev, oval, ev_cfg);

        expect_true(ev_stint.stopped_low_soc, "EV debe detenerse por bajo SOC");
        expect_true(ev_stint.completed_laps >= 2 && ev_stint.completed_laps < 20, "EV debe correr varias vueltas y detenerse antes de la 20");
        expect_true(ev_stint.final_soc <= 0.25, "final_soc <= min_soc_cutoff");

        apexbench::VehicleConfig ice = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_baseline.json"));
        ice.energy_mode = apexbench::EnergyMode::Fuel;
        ice.bsfc_g_per_kWh = 300.0;
        ice.fuel_density_kg_per_L = 0.745;

        apexbench::StintConfig ice_cfg{};
        ice_cfg.laps = 10;
        ice_cfg.grip_drop_per_lap = 0.0;
        ice_cfg.update_fuel_mass = true;
        const apexbench::StintResult ice_stint = apexbench::run_stint(ice, oval, ice_cfg);

        expect_true(ice_stint.completed_laps == 10, "ICE completa 10 vueltas");
        expect_true(ice_stint.laps.back().start_mass_kg < ice_stint.laps.front().start_mass_kg, "masa debe reducirse por consumo de combustible");
        expect_true(ice_stint.laps.back().lap_time_s < ice_stint.laps.front().lap_time_s, "sin degradacion de agarre, menos masa = vuelta mas rapida");

        const auto csv_path = std::filesystem::temp_directory_path() / "apex_stint_export.csv";
        apexbench::export_stint_csv(csv_path, ev_stint);
        std::ifstream in(csv_path);
        std::size_t lines = 0;
        std::string line;
        while (std::getline(in, line)) {
            if (!line.empty()) {
                ++lines;
            }
        }
        in.close();
        std::filesystem::remove(csv_path);
        expect_true(lines == ev_stint.completed_laps + 1, "CSV de stint debe tener cabecera + vueltas completadas");
    }
}

int main() {
    const std::vector<TestCase> cases = {
        {"defaults_omitted_and_regen_disabled_in_baseline", test_defaults_omitted_and_regen_disabled_in_baseline},
        {"electric_regen_recovers_energy_and_tracks_soc", test_electric_regen_recovers_energy_and_tracks_soc},
        {"stint_tire_degradation_monotonic_and_floor", test_stint_tire_degradation_monotonic_and_floor},
        {"stint_electric_soc_cutoff_and_fuel_mass_reduction", test_stint_electric_soc_cutoff_and_fuel_mass_reduction}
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
    std::cout << "\nResumen regen y stint: " << (cases.size() - static_cast<std::size_t>(failed)) << " passed, " << failed << " failed (total " << cases.size() << ").\n";
    return (failed == 0) ? 0 : 1;
}