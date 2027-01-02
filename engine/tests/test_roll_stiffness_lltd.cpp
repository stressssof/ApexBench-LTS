#include <cmath>
#include <filesystem>
#include <iostream>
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
}

int main() {
    const std::filesystem::path base_path = std::filesystem::path(APEXBENCH_SOURCE_DIR) / "data" / "vehicles" / "fsae_baseline.json";

    apexbench::VehicleConfig v = apexbench::load_vehicle_json(base_path);

    apexbench::TrackConfig flat_track{};
    flat_track.air_density_kgpm3 = 1.225;

    v.use_roll_stiffness_lltd = false;
    v.lltd_front = 0.48;
    if (!expect(near(apexbench::effective_lltd_front(v), 0.48), "manual fallback debe devolver lltd_front")) {
        return 1;
    }

    v.track_front_m = 1.20;
    v.track_rear_m = 1.20;
    v.cg_height_m = 0.28;
    v.front_weight_dist = 0.45;
    v.use_roll_stiffness_lltd = true;
    v.wheel_rate_front_Npm = 25000.0;
    v.wheel_rate_rear_Npm = 25000.0;
    v.arb_roll_stiffness_front_Nmprad = 0.0;
    v.arb_roll_stiffness_rear_Nmprad = 0.0;
    v.roll_center_front_m = 0.0;
    v.roll_center_rear_m = 0.0;

    if (!expect(near(apexbench::front_roll_stiffness_Nmprad(v), 18000.0), "kf sin ARB debe ser 18000 Nm/rad")) {
        return 1;
    }
    if (!expect(near(apexbench::effective_lltd_front(v), 0.50), "ejes simetricos con RC=0 deben dar LLTD=0.50")) {
        return 1;
    }

    v.arb_roll_stiffness_front_Nmprad = 9000.0;
    if (!expect(near(apexbench::effective_lltd_front(v), 0.60), "ARB delantero de 9000 debe subir LLTD a 0.60")) {
        return 1;
    }

    v.arb_roll_stiffness_rear_Nmprad = 9000.0;
    if (!expect(near(apexbench::effective_lltd_front(v), 0.50), "ARB iguales en ambos ejes deben volver LLTD a 0.50")) {
        return 1;
    }


    v.arb_roll_stiffness_front_Nmprad = 0.0;
    v.arb_roll_stiffness_rear_Nmprad = 0.0;
    v.roll_center_front_m = 0.04;
    v.roll_center_rear_m = 0.08;
    const double h_ra = apexbench::roll_axis_height_at_cg_m(v);
    const double expected_rc = (0.5 * (v.cg_height_m - h_ra) + v.front_weight_dist * v.roll_center_front_m) / v.cg_height_m;

    if (!expect(near(apexbench::effective_lltd_front(v), expected_rc), "LLTD con centros de rolido no coincide")) {
        return 1;
    }
    v.roll_center_front_m = 0.07;
    if (!expect(apexbench::effective_lltd_front(v) > expected_rc, "subir RC delantero debe subir LLTD")) {
        return 1;
    }


    v.roll_center_front_m = 0.0;
    v.roll_center_rear_m = 0.0;
    v.arb_roll_stiffness_front_Nmprad = 0.0;
    v.arb_roll_stiffness_rear_Nmprad = 0.0;
    const apexbench::WheelLoads wl_soft = apexbench::compute_wheel_loads(v, flat_track, 15.0, 0.0, 12.0);
    const double d_front_soft = std::abs(wl_soft.fz_fl_N - wl_soft.fz_fr_N);
    const double d_rear_soft = std::abs(wl_soft.fz_rl_N - wl_soft.fz_rr_N);

    v.arb_roll_stiffness_front_Nmprad = 18000.0;
    const apexbench::WheelLoads wl_stiff = apexbench::compute_wheel_loads(v, flat_track, 15.0, 0.0, 12.0);
    const double d_front_stiff = std::abs(wl_stiff.fz_fl_N - wl_stiff.fz_fr_N);
    const double d_rear_stiff = std::abs(wl_stiff.fz_rl_N - wl_stiff.fz_rr_N);

    if (!expect(d_front_stiff > d_front_soft && d_rear_stiff < d_rear_soft, "ARB delantero mas duro debe mover transferencia de carga hacia el eje delantero")) {
        return 1;
    }


    v.arb_roll_stiffness_front_Nmprad = 120000.0;
    v.arb_roll_stiffness_rear_Nmprad = 0.0;
    v.wheel_rate_rear_Npm = 2000.0;
    const apexbench::WheelLoads wl_lift = apexbench::compute_wheel_loads(v, flat_track, 15.0, 0.0, 14.0);
    const double min_front_fz = std::min(wl_lift.fz_fl_N, wl_lift.fz_fr_N);
    const double total_wheels = wl_lift.fz_fl_N + wl_lift.fz_fr_N + wl_lift.fz_rl_N + wl_lift.fz_rr_N;
    const double total_axles = wl_lift.fz_front_axle_N + wl_lift.fz_rear_axle_N;

    if (!expect(wl_lift.wheel_lift && !wl_lift.rollover, "debe activar wheel_lift sin rollover")) {
        return 1;
    }
    if (!expect(min_front_fz >= -1e-6, "wheel_lift delantero no debe generar carga negativa")) {
        return 1;
    }
    if (!expect(near(total_wheels, total_axles, 1e-4), "la suma de cargas por rueda debe conservar la carga total")) {
        return 1;
    }

    std::cout << "[OK] test_roll_stiffness_lltd paso todas las verificaciones.\n";
    return 0;
}