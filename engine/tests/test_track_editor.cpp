#include <cmath>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <limits>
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

    void test_fsae_autox_demo_geometry_and_solve() {
        const apexbench::TrackConfig track = apexbench::load_track_json(source_file("data/tracks/fsae_autox_demo.json"));
        const apexbench::TrackStats st = apexbench::compute_track_stats(track, 1.0);

        expect_true(track.segments.size() == 9, "fsae_autox_demo debe tener 9 segmentos");
        expect_near(st.total_length_m, 388.513264, 1e-4, "total_length_m");
        expect_true(st.left_corner_length_m > 0.0, "debe tener curvas izquierda");
        expect_true(st.right_corner_length_m > 0.0, "debe tener curvas derecha");
        expect_near(st.min_radius_m, 10.0, 1e-6, "min_radius_m");
        expect_near(st.min_grip_scale, 0.90, 1e-6, "min_grip_scale");
        expect_near(st.max_grip_scale, 1.0, 1e-6, "max_grip_scale");
        expect_near(st.net_heading_deg, 360.0, 1e-3, "net_heading_deg");
        expect_true(st.closure_error_m < 1e-4, "closure_error_m debe ser < 1e-4");

        const apexbench::VehicleConfig v = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_baseline.json"));
        const apexbench::TrackGeometry geom = apexbench::discretize_track(track, 1.0);
        const apexbench::SimulationResult res = apexbench::solve_lap(v, track, geom, apexbench::SolverModel::LoadTransfer);

        expect_true(res.summary.lap_time_s > 0.0, "lap_time_s debe ser > 0");
        expect_true(res.samples.size() == geom.points.size(), "samples debe coincidir con geom");
    }

    void test_save_track_roundtrip() {
        const apexbench::TrackConfig orig = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        const auto tmp = std::filesystem::temp_directory_path() / "apexbench_roundtrip_track.json";

        apexbench::save_track_json(tmp, orig);
        const apexbench::TrackConfig loaded = apexbench::load_track_json(tmp);
        std::filesystem::remove(tmp);

        expect_true(loaded.schema_version == orig.schema_version, "roundtrip schema_version");
        expect_true(loaded.name == orig.name, "roundtrip name");
        expect_true(loaded.closed_loop == orig.closed_loop, "roundtrip closed_loop");
        expect_near(loaded.air_density_kgpm3, orig.air_density_kgpm3, 1e-9, "roundtrip air_density");
        expect_true(loaded.segments.size() == orig.segments.size(), "roundtrip segment count");

        for (std::size_t i = 0; i < orig.segments.size(); ++i) {
            expect_true(loaded.segments[i].name == orig.segments[i].name, "roundtrip seg name");
            expect_true(loaded.segments[i].type == orig.segments[i].type, "roundtrip seg type");
            expect_near(loaded.segments[i].length_m, orig.segments[i].length_m, 1e-6, "roundtrip seg len");
            expect_near(loaded.segments[i].radius_m, orig.segments[i].radius_m, 1e-6, "roundtrip seg rad");
            expect_near(loaded.segments[i].grip_scale, orig.segments[i].grip_scale, 1e-6, "roundtrip seg grip");
        }
    }

    void test_make_arc_and_append_closing_straight() {
        apexbench::TrackConfig open_track{};
        open_track.schema_version = "1.0";
        open_track.name = "Shortened Oval";
        open_track.closed_loop = true;
        open_track.air_density_kgpm3 = 1.225;
        open_track.segments.push_back({"Main", apexbench::SegmentType::Straight, 70.0, 0.0, 1.0});
        open_track.segments.push_back(apexbench::make_arc_segment("T1", apexbench::SegmentType::LeftCorner, 25.0, 180.0, 1.0));
        open_track.segments.push_back({"Back", apexbench::SegmentType::Straight, 100.0, 0.0, 1.0});
        open_track.segments.push_back(apexbench::make_arc_segment("T2", apexbench::SegmentType::LeftCorner, 25.0, 180.0, 1.0));

        const apexbench::ClosingStraightResult res = apexbench::append_closing_straight(open_track);
        expect_true(res.ok, "debe poder cerrar con recta de 30 m");
        expect_near(res.length_m, 30.0, 1e-4, "closing straight length");

        const apexbench::TrackStats st = apexbench::compute_track_stats(open_track, 1.0);
        expect_true(st.closure_error_m < 1e-4, "closure_error_m tras cerrar debe ser < 1e-4");

        apexbench::TrackConfig overshoot = open_track;
        overshoot.segments[0].length_m = 120.0;
        const apexbench::ClosingStraightResult bad_over = apexbench::append_closing_straight(overshoot);
        expect_true(!bad_over.ok, "debe rechazar overshoot");

        apexbench::TrackConfig bad_heading = open_track;
        bad_heading.segments[3] = apexbench::make_arc_segment("T2_90", apexbench::SegmentType::LeftCorner, 25.0, 90.0, 1.0);
        const apexbench::ClosingStraightResult bad_h = apexbench::append_closing_straight(bad_heading);
        expect_true(!bad_h.ok, "debe rechazar heading desalineado");
    }

    void test_validate_track_rejects_bad_inputs() {
        const apexbench::TrackConfig base = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));

        auto bad = base;
        bad.name.clear();
        expect_throws([&]() { apexbench::validate_track_config(bad, "test"); }, "nombre vacio");

        bad = base;
        bad.schema_version = "2.0";
        expect_throws([&]() { apexbench::validate_track_config(bad, "test"); }, "schema invalido");

        bad = base;
        bad.air_density_kgpm3 = 0.0;
        expect_throws([&]() { apexbench::validate_track_config(bad, "test"); }, "air_density 0");

        bad = base;
        bad.segments.clear();
        expect_throws([&]() { apexbench::validate_track_config(bad, "test"); }, "segments vacio");

        bad = base;
        bad.segments[0].radius_m = 10.0;
        expect_throws([&]() { apexbench::validate_track_config(bad, "test"); }, "recta con radio != 0");

        bad = base;
        bad.segments[1].radius_m = 0.0;
        expect_throws([&]() { apexbench::validate_track_config(bad, "test"); }, "curva con radio 0");

        bad = base;
        bad.segments[0].grip_scale = -1.0;
        expect_throws([&]() { apexbench::validate_track_config(bad, "test"); }, "grip negativo");

        bad = base;
        bad.segments[0].length_m = std::numeric_limits<double>::quiet_NaN();
        expect_throws([&]() { apexbench::validate_track_config(bad, "test"); }, "length NaN");
    }
}

int main() {
    const std::vector<TestCase> cases = {
        {"fsae_autox_demo_geometry_and_solve", test_fsae_autox_demo_geometry_and_solve},
        {"save_track_roundtrip", test_save_track_roundtrip},
        {"make_arc_and_append_closing_straight", test_make_arc_and_append_closing_straight},
        {"validate_track_rejects_bad_inputs", test_validate_track_rejects_bad_inputs}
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

    std::cout << "\nResumen track_editor: "
        << (cases.size() - static_cast<std::size_t>(failed))
        << " passed, " << failed << " failed (total " << cases.size() << ").\n";
    return (failed == 0) ? 0 : 1;
}
