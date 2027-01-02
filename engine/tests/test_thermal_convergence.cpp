#include <cmath>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>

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

    apexbench::VehicleConfig make_thermal_vehicle(double init_temp_C) {
        const std::filesystem::path base_path = std::filesystem::path(APEXBENCH_SOURCE_DIR) / "data" / "vehicles" / "fsae_baseline.json";
        apexbench::VehicleConfig v = apexbench::load_vehicle_json(base_path);
        v.tire_thermal.enabled = true;
        v.tire_thermal.ambient_temp_C = 25.0;
        v.tire_thermal.initial_temp_front_C = init_temp_C;
        v.tire_thermal.initial_temp_rear_C = init_temp_C;
        v.tire_thermal.optimal_temp_C = 85.0;
        v.tire_thermal.temp_window_C = 30.0;
        v.tire_thermal.min_grip_factor = 0.75;
        v.tire_thermal.thermal_capacity_J_per_C = 1800.0;
        v.tire_thermal.cooling_base_W_per_C = 12.0;
        v.tire_thermal.cooling_speed_W_per_C_mps = 1.6;
        v.tire_thermal.heating_coeff = 0.08;
        return v;
    }
}

int main() {

    const std::filesystem::path track_path = std::filesystem::path(APEXBENCH_SOURCE_DIR) / "data" / "tracks" / "oval_test.json";
    const apexbench::TrackConfig track = apexbench::load_track_json(track_path);
    const apexbench::TrackGeometry geom = apexbench::discretize_track(track, 1.0);

    {
        const std::filesystem::path base_path = std::filesystem::path(APEXBENCH_SOURCE_DIR) / "data" / "vehicles" / "fsae_baseline.json";
        const apexbench::VehicleConfig base = apexbench::load_vehicle_json(base_path);
        const auto single = apexbench::solve_lap(base, track, geom, apexbench::SolverModel::LoadTransfer);
        const auto conv = apexbench::solve_lap_thermal_converged(base, track, geom, apexbench::SolverModel::LoadTransfer);

        if (!expect(conv.summary.thermal_lap_iterations == 1 && conv.summary.thermal_converged && near(conv.summary.thermal_lap_delta_C, 0.0, 1e-12), "vehiculo sin termico debe salir en 1 vuelta como convergido")) {
            return 1;          
        }
        if (!expect(near(conv.summary.lap_time_s, single.summary.lap_time_s, 1e-9), "vehiculo sin termico debe conservar lap_time_s exacto")) {
            return 1;
        }
    }

    {
        apexbench::ThermalConvergenceOptions opts{};
        opts.max_laps = 30;
        opts.temp_tol_C = 0.2;

        const auto cold = apexbench::solve_lap_thermal_converged(make_thermal_vehicle(25.0), track, geom, apexbench::SolverModel::LoadTransfer, opts);
        const auto hot = apexbench::solve_lap_thermal_converged(make_thermal_vehicle(115.0), track, geom, apexbench::SolverModel::LoadTransfer, opts);
        if (!expect(cold.summary.thermal_converged && cold.summary.thermal_lap_iterations > 1 &&  cold.summary.thermal_lap_delta_C <= opts.temp_tol_C, "arranque en frio debe converger en > 1 vuelta")) {
            return 1;
        }
        if (!expect(hot.summary.thermal_converged && hot.summary.thermal_lap_iterations > 1 && hot.summary.thermal_lap_delta_C <= opts.temp_tol_C, "arranque en caliente debe converger en > 1 vuelta")) {
            return 1;
        }

        if (!expect(cold.summary.final_tire_temp_front_C > 25.0 && cold.summary.final_tire_temp_rear_C > 25.0, "arranque en frio debe subir temperatura")) {
            return 1;
        }
        if (!expect(hot.summary.final_tire_temp_front_C < 115.0 && hot.summary.final_tire_temp_rear_C < 115.0, "arranque en caliente debe bajar temperatura")) {
            return 1;
        }

        const double bnd_cold_f = std::abs(cold.samples.front().tire_temp_front_C - cold.summary.final_tire_temp_front_C);
        const double bnd_cold_r = std::abs(cold.samples.front().tire_temp_rear_C - cold.summary.final_tire_temp_rear_C);
        if (!expect(bnd_cold_f <= opts.temp_tol_C + 1e-9 && bnd_cold_r <= opts.temp_tol_C + 1e-9, "condicion periodica |T_start - T_end| <= tol (cold)")) {
            return 1;
        }

        if (!expect(std::abs(cold.summary.final_tire_temp_front_C - hot.summary.final_tire_temp_front_C) <= 2.0 && std::abs(cold.summary.final_tire_temp_rear_C - hot.summary.final_tire_temp_rear_C) <= 2.0, "frio y caliente deben converger al mismo equilibrio termico")) {
            return 1;
        }
        if (!expect(std::abs(cold.summary.lap_time_s - hot.summary.lap_time_s) <= 0.2, "frio y caliente deben converger al mismo tiempo de vuelta")) {
            return 1;
        }
    }

    {
        apexbench::ThermalConvergenceOptions tight{};
        tight.max_laps = 1;
        tight.temp_tol_C = 0.01;
        const auto res = apexbench::solve_lap_thermal_converged(make_thermal_vehicle(25.0), track, geom, apexbench::SolverModel::LoadTransfer, tight);
        if (!expect(!res.summary.thermal_converged && res.summary.thermal_lap_iterations == 1, "max_laps=1 desde frio no debe marcar convergencia")) {
            return 1;
        }
    }

    {
        const auto th_veh = make_thermal_vehicle(25.0);
        if (!expect_throws([&]() {
            (void)apexbench::solve_lap_thermal_converged(th_veh, track, geom, apexbench::SolverModel::LoadTransfer, {0, 0.2});
        }, "max_laps = 0")) {
            return 1;
        }
        if (!expect_throws([&]() {
            (void)apexbench::solve_lap_thermal_converged(th_veh, track, geom, apexbench::SolverModel::LoadTransfer, {10, 0.0});
        }, "temp_tol_C = 0.0")) {
            return 1;
        }
        if (!expect_throws([&]() {
            apexbench::TrackConfig open_track = track;
            open_track.closed_loop = false;
            (void)apexbench::solve_lap_thermal_converged(th_veh, open_track, geom, apexbench::SolverModel::LoadTransfer, {10, 0.2});
        }, "pista abierta con modelo termico activo")) {
            return 1;
        }
    }

    std::cout << "[OK] test_thermal_convergence paso todas las verificaciones.\n";
    return 0;
}
