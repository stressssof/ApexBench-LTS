#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "apexbench/io.hpp"
#include "apexbench/solver.hpp"
#include "apexbench/track_import.hpp"
#include "apexbench/track_io.hpp"

namespace {

    constexpr double kDegToRad = std::numbers::pi / 180.0;
    constexpr double kRadToDeg = 180.0 / std::numbers::pi;
    constexpr double kWgs84A = 6378137.0;
    constexpr double kWgs84F = 1.0 / 298.257223563;
    constexpr double kWgs84E2 = kWgs84F * (2.0 - kWgs84F);
    constexpr double kRefLatDeg = 40.0;
    constexpr double kRefLonDeg = -4.0;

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

    void local_xy_to_latlon_wgs84(
        double x_m,
        double y_m,
        double lat0_deg,
        double lon0_deg,
        double& out_lat_deg,
        double& out_lon_deg
    ) {
        const double lat0_rad = lat0_deg * kDegToRad;
        const double sin_lat0 = std::sin(lat0_rad);
        const double cos_lat0 = std::cos(lat0_rad);
        const double denom = std::sqrt(1.0 - kWgs84E2 * sin_lat0 * sin_lat0);
        const double n_rad = kWgs84A / denom;
        const double m_rad = kWgs84A * (1.0 - kWgs84E2) / (denom * denom * denom);
        out_lat_deg = lat0_deg + (y_m / m_rad) * kRadToDeg;
        out_lon_deg = lon0_deg + (x_m / (n_rad * cos_lat0)) * kRadToDeg;
    }

    void write_xy_csv_fixture(
        const std::filesystem::path& path,
        const apexbench::TrackGeometry& geom
    ) {
        std::filesystem::create_directories(path.parent_path());
        std::ofstream out(path);
        out << std::fixed << std::setprecision(6);
        out << "x_m,y_m,grip_scale\n";
        for (const auto& pt : geom.points) {
            out << pt.x_m << ',' << pt.y_m << ',' << 1.0 << '\n';
        }
        out << geom.end_x_m << ',' << geom.end_y_m << ',' << 1.0 << '\n';
    }

    void write_gps_csv_fixture(
        const std::filesystem::path& path,
        const apexbench::TrackGeometry& geom
    ) {
        std::filesystem::create_directories(path.parent_path());
        std::ofstream out(path);
        out << std::fixed << std::setprecision(9);
        out << "lat_deg,lon_deg,grip_scale\n";
        for (const auto& pt : geom.points) {
            double lat = 0.0;
            double lon = 0.0;
            local_xy_to_latlon_wgs84(pt.x_m, pt.y_m, kRefLatDeg, kRefLonDeg, lat, lon);
            const double grip = (pt.segment_index == 3) ? 0.90 : 1.0;
            out << lat << ',' << lon << ',' << std::setprecision(2) << grip << std::setprecision(9) << '\n';
        }
        double lat = 0.0;
        double lon = 0.0;
        local_xy_to_latlon_wgs84(geom.end_x_m, geom.end_y_m, kRefLatDeg, kRefLonDeg, lat, lon);
        out << lat << ',' << lon << ",0.90\n";
    }

    void write_gpx_fixture(
        const std::filesystem::path& path,
        const apexbench::TrackGeometry& geom,
        const std::string& trk_name
    ) {
        std::filesystem::create_directories(path.parent_path());
        std::ofstream out(path);
        out << std::fixed << std::setprecision(9);
        out << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
        out << "<gpx version=\"1.1\" creator=\"ApexBench-LTS\" xmlns=\"http://www.topografix.com/GPX/1/1\">\n";
        out << "  <trk>\n";
        out << "    <name>" << trk_name << "</name>\n";
        out << "    <trkseg>\n";
        for (const auto& pt : geom.points) {
            double lat = 0.0;
            double lon = 0.0;
            local_xy_to_latlon_wgs84(pt.x_m, pt.y_m, kRefLatDeg, kRefLonDeg, lat, lon);
            out << "      <trkpt lat=\"" << lat << "\" lon=\"" << lon << "\"></trkpt>\n";
        }
        double lat = 0.0;
        double lon = 0.0;
        local_xy_to_latlon_wgs84(geom.end_x_m, geom.end_y_m, kRefLatDeg, kRefLonDeg, lat, lon);
        out << "      <trkpt lat=\"" << lat << "\" lon=\"" << lon << "\"></trkpt>\n";
        out << "    </trkseg>\n";
        out << "  </trk>\n";
        out << "</gpx>\n";
    }

    void write_all_fixtures(const std::filesystem::path& dir) {
        const apexbench::TrackConfig oval = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        const apexbench::TrackGeometry oval_geom = apexbench::discretize_track(oval, 1.0);

        const apexbench::TrackConfig autox = apexbench::load_track_json(source_file("data/tracks/fsae_autox_demo.json"));
        const apexbench::TrackGeometry autox_geom = apexbench::discretize_track(autox, 1.0);

        write_xy_csv_fixture(dir / "oval_xy.csv", oval_geom);
        write_gps_csv_fixture(dir / "oval_gps.csv", oval_geom);
        write_gpx_fixture(dir / "autox_demo.gpx", autox_geom, "FSAE Autocross Demo (GPX)");
    }

    void test_import_oval_xy_csv_and_solve() {
        const apexbench::TrackConfig oval = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        const apexbench::TrackGeometry geom = apexbench::discretize_track(oval, 1.0);
        const auto tmp = std::filesystem::temp_directory_path() / "apex_import_oval_xy.csv";
        write_xy_csv_fixture(tmp, geom);

        const apexbench::TrackImportResult imp = apexbench::import_track_file(tmp);
        std::filesystem::remove(tmp);

        expect_true(imp.stats.detected_format == apexbench::ImportFormat::XyCsv, "debe detectar XyCsv");
        expect_true(imp.stats.has_grip_column, "debe detectar columna grip_scale");
        expect_true(imp.track.segments.size() == 4, "oval debe reconstruir 4 segmentos");

        const apexbench::TrackStats st = apexbench::compute_track_stats(imp.track, 1.0);
        expect_near(st.total_length_m, 357.079632, 1.5, "oval total_length_m");
        expect_near(st.min_radius_m, 25.0, 0.8, "oval min_radius_m");
        expect_near(st.net_heading_deg, 360.0, 1.0, "oval net_heading_deg");
        expect_true(st.closure_error_m < 1.0, "oval closure_error_m < 1.0 m");

        const apexbench::VehicleConfig v = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_baseline.json"));
        const apexbench::SimulationResult ref_res = apexbench::solve_lap(v, oval, geom, apexbench::SolverModel::LoadTransfer);
        const apexbench::TrackGeometry imp_geom = apexbench::discretize_track(imp.track, 1.0);
        const apexbench::SimulationResult imp_res = apexbench::solve_lap(v, imp.track, imp_geom, apexbench::SolverModel::LoadTransfer);

        expect_near(imp_res.summary.lap_time_s, ref_res.summary.lap_time_s, 0.30, "oval lap_time_s");
    }

    void test_import_oval_gps_csv_wgs84() {
        const apexbench::TrackConfig oval = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        const apexbench::TrackGeometry geom = apexbench::discretize_track(oval, 1.0);
        const auto tmp = std::filesystem::temp_directory_path() / "apex_import_oval_gps.csv";
        write_gps_csv_fixture(tmp, geom);

        const apexbench::TrackImportResult imp = apexbench::import_track_file(tmp);
        std::filesystem::remove(tmp);

        expect_true(imp.stats.detected_format == apexbench::ImportFormat::GpsCsv, "debe detectar GpsCsv");
        expect_true(imp.stats.has_grip_column, "debe detectar columna grip_scale");
        
        const apexbench::TrackStats st = apexbench::compute_track_stats(imp.track, 1.0);
        expect_near(st.min_radius_m, 25.0, 0.8, "gps min_radius_m");
        expect_near(st.min_grip_scale, 0.90, 0.03, "gps min_grip_scale");
        expect_near(st.net_heading_deg, 360.0, 1.0, "gps net_heading_deg");
        expect_true(st.closure_error_m < 1.0, "gps closure_error_m < 1.0 m");
    }

    void test_import_autox_gpx_with_comments_and_attrs() {
        const apexbench::TrackConfig autox = apexbench::load_track_json(source_file("data/tracks/fsae_autox_demo.json"));
        const apexbench::TrackGeometry geom = apexbench::discretize_track(autox, 1.0);
        const auto tmp = std::filesystem::temp_directory_path() / "apex_import_autox.gpx";

        {
            std::ofstream out(tmp);
            out << std::fixed << std::setprecision(9);
            out << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
            out << "<gpx version=\"1.1\">\n";
            out << "  <!-- <trkpt lat=\"0.0\" lon=\"0.0\"/> -->\n";
            out << "  <trk><name>Autox Test &amp; GPX</name><trkseg>\n";
            for (std::size_t i = 0; i < geom.points.size(); ++i) {
                double lat = 0.0;
                double lon = 0.0;
                local_xy_to_latlon_wgs84(geom.points[i].x_m, geom.points[i].y_m, kRefLatDeg, kRefLonDeg, lat, lon);
                if ((i % 2) == 0) {
                    out << "    <trkpt lat=\"" << lat << "\" lon=\"" << lon << "\"></trkpt>\n";
                } else {
                    out << "    <trkpt lon='" << lon << "' lat='" << lat << "'/>\n";
                }
            }
            out << "  </trkseg></trk>\n</gpx>\n";
        }

        const apexbench::TrackImportResult imp = apexbench::import_track_file(tmp);
        std::filesystem::remove(tmp);

        expect_true(imp.stats.detected_format == apexbench::ImportFormat::Gpx, "debe detectar Gpx");
        expect_true(imp.track.name == "Autox Test & GPX", "debe decodificar <name> XML");

        const apexbench::TrackStats st = apexbench::compute_track_stats(imp.track, 1.0);
        expect_true(st.left_corner_length_m > 0.0, "gpx debe tener curvas izquierda");
        expect_true(st.right_corner_length_m > 0.0, "gpx debe tener curva derecha");
        expect_near(st.total_length_m, 388.513264, 2.0, "gpx total_length_m");
        expect_near(st.min_radius_m, 10.0, 1.5, "gpx min_radius_m");
        expect_true(st.closure_error_m < 6.0, "gpx closure_error_m < 6.0 m");

        const apexbench::VehicleConfig v = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_baseline.json"));
        const apexbench::TrackGeometry imp_geom = apexbench::discretize_track(imp.track, 1.0);
        const apexbench::SimulationResult res = apexbench::solve_lap(v, imp.track, imp_geom, apexbench::SolverModel::LoadTransfer);
        expect_true(res.summary.lap_time_s > 0.0, "gpx solve_lap debe dar tiempo > 0");
    }

    void test_import_open_noisy_track_with_smoothing() {
        apexbench::TrackConfig open_cfg{};
        open_cfg.schema_version = "1.0";
        open_cfg.name = "Open L";
        open_cfg.closed_loop = false;
        open_cfg.air_density_kgpm3 = 1.225;
        open_cfg.segments.push_back({"S1", apexbench::SegmentType::Straight, 60.0, 0.0, 1.0});
        open_cfg.segments.push_back(apexbench::make_arc_segment("R1", apexbench::SegmentType::RightCorner, 20.0, 90.0, 1.0));
        open_cfg.segments.push_back({"S2", apexbench::SegmentType::Straight, 60.0, 0.0, 1.0});

        const apexbench::TrackGeometry geom = apexbench::discretize_track(open_cfg, 1.0);
        std::vector<apexbench::ImportPointXY> noisy;
        noisy.reserve(geom.points.size());
        for (std::size_t i = 0; i < geom.points.size(); ++i) {
            const double noise = 0.05 * std::sin(static_cast<double>(i) * 1.7);
            noisy.push_back({geom.points[i].x_m + noise, geom.points[i].y_m - noise, 1.0});
        }

        apexbench::TrackImportOptions opts{};
        opts.closed_loop = false;
        opts.smoothing_window = 5;
        opts.min_segment_length_m = 6.0;
        opts.curvature_threshold_1pm = 0.008;

        const apexbench::TrackImportResult imp = apexbench::import_track_from_xy(noisy, opts, "Noisy Open");
        expect_true(!imp.track.closed_loop, "debe respetar closed_loop = false");

        const apexbench::TrackStats st = apexbench::compute_track_stats(imp.track, 1.0);
        expect_true(st.right_corner_length_m > 0.0, "open track debe detectar curva derecha");
        expect_near(st.min_radius_m, 20.0, 4.0, "open track min_radius_m");
    }

    void test_import_save_track_roundtrip() {
        const apexbench::TrackConfig oval = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        const apexbench::TrackGeometry geom = apexbench::discretize_track(oval, 1.0);
        const auto tmp_csv = std::filesystem::temp_directory_path() / "apex_import_rt.csv";
        const auto tmp_json = std::filesystem::temp_directory_path() / "apex_import_rt.json";
        write_xy_csv_fixture(tmp_csv, geom);

        const apexbench::TrackImportResult imp = apexbench::import_track_file(tmp_csv);
        apexbench::save_track_json(tmp_json, imp.track);
        const apexbench::TrackConfig loaded = apexbench::load_track_json(tmp_json);

        std::filesystem::remove(tmp_csv);
        std::filesystem::remove(tmp_json);

        expect_true(loaded.segments.size() == imp.track.segments.size(), "roundtrip segment count");
        expect_near(loaded.segments[0].length_m, imp.track.segments[0].length_m, 1e-6, "roundtrip seg0 len");
    }

    void test_import_rejects_bad_inputs() {
        expect_throws([&]() {
            apexbench::import_track_file(std::filesystem::temp_directory_path() / "no_existe_apex.csv");
        }, "archivo inexistente");

        const auto tmp_bad_hdr = std::filesystem::temp_directory_path() / "apex_bad_hdr.csv";
        {
            std::ofstream out(tmp_bad_hdr);
            out << "foo,bar\n1,2\n3,4\n5,6\n";
        }
        expect_throws([&]() { apexbench::import_track_file(tmp_bad_hdr); }, "cabecera desconocida");
        std::filesystem::remove(tmp_bad_hdr);

        const auto tmp_bad_lat = std::filesystem::temp_directory_path() / "apex_bad_lat.csv";
        {
            std::ofstream out(tmp_bad_lat);
            out << "lat_deg,lon_deg\n95.0,0.0\n10.0,1.0\n10.0,2.0\n";
        }
        expect_throws([&]() { apexbench::import_track_file(tmp_bad_lat); }, "latitud > 90");
        std::filesystem::remove(tmp_bad_lat);

        const auto tmp_bad_gpx = std::filesystem::temp_directory_path() / "apex_bad.gpx";
        {
            std::ofstream out(tmp_bad_gpx);
            out << "<gpx><trk><name>Empty</name></trk></gpx>\n";
        }
        expect_throws([&]() { apexbench::import_track_file(tmp_bad_gpx); }, "gpx sin puntos");
        std::filesystem::remove(tmp_bad_gpx);

        const std::vector<apexbench::ImportPointXY> too_few = {{0.0, 0.0, 1.0}, {10.0, 0.0, 1.0}};
        expect_throws([&]() {
            apexbench::import_track_from_xy(too_few, {});
        }, "menos de 3 puntos");
    }
}

int main(int argc, char** argv) {
    if (argc == 3 && std::string(argv[1]) == "--write-fixtures") {
        try {
            const std::filesystem::path dir(argv[2]);
            write_all_fixtures(dir);
            std::cout << "Fixtures sinteticos generados en: " << dir.string() << '\n';
            return 0;
        } catch (const std::exception& ex) {
            std::cerr << "Error generando fixtures: " << ex.what() << '\n';
            return 1;
        }
    }

    const std::vector<TestCase> cases = {
        {"import_oval_xy_csv_and_solve", test_import_oval_xy_csv_and_solve},
        {"import_oval_gps_csv_wgs84", test_import_oval_gps_csv_wgs84},
        {"import_autox_gpx_with_comments_and_attrs", test_import_autox_gpx_with_comments_and_attrs},
        {"import_open_noisy_track_with_smoothing", test_import_open_noisy_track_with_smoothing},
        {"import_save_track_roundtrip", test_import_save_track_roundtrip},
        {"import_rejects_bad_inputs", test_import_rejects_bad_inputs}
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
    std::cout << "\nResumen track_import: "
        << (cases.size() - static_cast<std::size_t>(failed))
        << " passed, " << failed << " failed (total " << cases.size() << ").\n";
    return (failed == 0) ? 0 : 1;
}