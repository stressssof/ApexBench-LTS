#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "apexbench/io.hpp"
#include "apexbench/solver.hpp"
#include "apexbench/track_io.hpp"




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

    apexbench::TrackConfig with_corner_banking(apexbench::TrackConfig track, double banking_deg) {
        for (apexbench::TrackSegment& seg : track.segments) {
            if (seg.type != apexbench::SegmentType::Straight) {
                seg.banking_deg = banking_deg;
            }
        }
        return track;
    }

    void test_zero_banking_matches_flat_and_omitted_in_json() {
        const apexbench::VehicleConfig veh = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_baseline.json"));
        const apexbench::TrackConfig flat = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        const apexbench::TrackGeometry geom = apexbench::discretize_track(flat, 1.0);

        for (const auto& pt : geom.points) {
            expect_near(pt.banking_rad, 0.0, 1e-12, "banking_rad en pista plana");
        }

        const auto sim_lt = apexbench::solve_lap(veh, flat, geom, apexbench::SolverModel::LoadTransfer);
        expect_true(sim_lt.summary.lap_time_s > 0.0, "lap_time valido en plano");

        const auto tmp = std::filesystem::temp_directory_path() / "apex_flat_bank_test.json";
        apexbench::save_track_json(tmp, flat);
        std::ifstream in(tmp);
        std::string content((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        in.close();
        std::filesystem::remove(tmp);

        expect_true(content.find("banking_deg") == std::string::npos, "save_track_json debe omitir banking_deg cuando es 0");
    }

    void test_equilibrium_speed_has_zero_lateral_transfer() {
        apexbench::VehicleConfig veh = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_baseline.json"));
        veh.cl = 0.0;
        const apexbench::TrackConfig track = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));

        const double radius_m = 30.0;
        const double abs_k = 1.0 / radius_m;
        const double beta_rad = 25.0 * (std::numbers::pi / 180.0);
        const double v_eq = std::sqrt(apexbench::kGravityMps2 * radius_m * std::tan(beta_rad));
        const double ay_flat = abs_k * v_eq * v_eq;

        const apexbench::WheelLoads wl = apexbench::compute_wheel_loads(veh, track, v_eq, 0.0, ay_flat, beta_rad, abs_k);

        expect_near(wl.dfz_lat_front_N, 0.0, 1e-6, "sin transferencia lateral delantera en v_eq");
        expect_near(wl.dfz_lat_rear_N, 0.0, 1e-6, "sin transferencia lateral trasera en v_eq");
        const double expected_total = (veh.mass_kg * apexbench::kGravityMps2) / std::cos(beta_rad);
        expect_near(wl.fz_front_axle_N + wl.fz_rear_axle_N, expected_total, 1e-4, "carga normal total en equilibrio = mg/cos(beta)");
    }

    void test_banking_monotonicity_pm_and_lt() {
        const apexbench::VehicleConfig veh = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_baseline.json"));
        const apexbench::TrackConfig flat = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        const apexbench::TrackConfig banked = with_corner_banking(flat, 15.0);
        const apexbench::TrackConfig off_camber = with_corner_banking(flat, -10.0);

        const auto g_flat = apexbench::discretize_track(flat, 1.0);
        const auto g_bank = apexbench::discretize_track(banked, 1.0);
        const auto g_off = apexbench::discretize_track(off_camber, 1.0);

        for (const apexbench::SolverModel m : {apexbench::SolverModel::PointMass, apexbench::SolverModel::LoadTransfer}) {
            const auto r_off = apexbench::solve_lap(veh, off_camber, g_off, m);
            const auto r_flat = apexbench::solve_lap(veh, flat, g_flat, m);
            const auto r_bank = apexbench::solve_lap(veh, banked, g_bank, m);

            expect_true(r_bank.summary.lap_time_s < r_flat.summary.lap_time_s - 0.1, "peralte +15 deg debe ser claramente mas rapido que plano");
            expect_true(r_flat.summary.lap_time_s < r_off.summary.lap_time_s - 0.1, "plano debe ser claramente mas rapido que contraperalte -10 deg");
        }
    }

    void test_json_roundtrip_and_validation() {
        const apexbench::TrackConfig flat = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        apexbench::TrackConfig banked = with_corner_banking(flat, 18.5);
        banked.segments.front().banking_deg = -2.0; 

        const auto tmp = std::filesystem::temp_directory_path() / "apex_bank_roundtrip.json";
        apexbench::save_track_json(tmp, banked);
        const apexbench::TrackConfig reloaded = apexbench::load_track_json(tmp);
        std::filesystem::remove(tmp);

        expect_near(reloaded.segments.front().banking_deg, -2.0, 1e-9, "roundtrip recta");
        expect_near(reloaded.segments[1].banking_deg, 18.5, 1e-9, "roundtrip curva");
        expect_throws([&]() {
            apexbench::TrackConfig bad = flat;
            bad.segments[1].banking_deg = 50.0;
            apexbench::validate_track_config(bad, "test_over_45");
        }, "banking > 45 deg");

        expect_throws([&]() {
            apexbench::TrackConfig bad = flat;
            bad.segments[1].banking_deg = -46.0;
            apexbench::validate_track_config(bad, "test_under_m45");
        }, "banking < -45 deg");

        expect_throws([&]() {
            apexbench::TrackConfig bad = flat;
            bad.segments[1].banking_deg = std::numeric_limits<double>::quiet_NaN();
            apexbench::validate_track_config(bad, "test_nan");
        }, "banking NaN");
    }
}


int main() {

    const std::vector<TestCase> cases = {
        {"zero_banking_matches_flat_and_omitted_in_json", test_zero_banking_matches_flat_and_omitted_in_json},
        {"equilibrium_speed_has_zero_lateral_transfer", test_equilibrium_speed_has_zero_lateral_transfer},
        {"banking_monotonicity_pm_and_lt", test_banking_monotonicity_pm_and_lt},
        {"json_roundtrip_and_validation", test_json_roundtrip_and_validation}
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
    std::cout << "\nResumen banking: " << (cases.size() - static_cast<std::size_t>(failed)) << " passed, " << failed << " failed (total " << cases.size() << ").\n";
    return (failed == 0) ? 0 : 1;
}