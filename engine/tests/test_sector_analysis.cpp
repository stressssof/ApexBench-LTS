#include <algorithm>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "apexbench/io.hpp"
#include "apexbench/sector_analysis.hpp"




namespace {

    struct TestCase {
        const char* name;
        void (*fn)();
    };

    struct SyntheticTrace {
        std::vector<double> s_m;
        std::vector<double> time_s;
        std::vector<double> v_kph;
        std::vector<double> g_long;
        std::vector<double> g_lat;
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

    SyntheticTrace build_synthetic_oval_trace(
        double total_len_m,
        double ds_m,
        double t0_s,
        double straight_boost_kph,
        double turn1_apex_kph
    ) {
        SyntheticTrace tr{};
        const std::size_t n = static_cast<std::size_t>(std::floor(total_len_m / ds_m)) + 1;
        tr.s_m.reserve(n + 1);
        tr.time_s.reserve(n + 1);
        tr.v_kph.reserve(n + 1);
        tr.g_long.reserve(n + 1);
        tr.g_lat.reserve(n + 1);

        auto eval_speed = [&](double s) {
            if (s < 100.0) {
                return 80.0 + 0.05 * s;
            }
            if (s <= 178.539816) {
                const double u = (s - 100.0) / 78.539816;
                const double dip = 4.0 * u * (1.0 - u);
                return 85.0 - (85.0 - turn1_apex_kph) * dip;
            }
            if (s < 278.539816) {
                return 85.0 + straight_boost_kph;
            }
            const double u = (s - 278.539816) / 78.539816;
            const double dip = 4.0 * u * (1.0 - u);
            return 85.0 - 25.0 * dip;
        };

        for (std::size_t i = 0; i < n; ++i) {
            const double s = std::min(total_len_m, static_cast<double>(i) * ds_m);
            tr.s_m.push_back(s);
        }
        if (tr.s_m.back() < total_len_m - 1e-6) {
            tr.s_m.push_back(total_len_m);
        }

        const std::size_t m = tr.s_m.size();
        for (std::size_t i = 0; i < m; ++i) {
            const double s = tr.s_m[i];
            const double v = eval_speed(s);
            tr.v_kph.push_back(v);
            const bool in_turn = (s >= 100.0 && s <= 178.539816) || (s >= 278.539816);
            const double v_mps = v / 3.6;
            tr.g_lat.push_back(in_turn ? (v_mps * v_mps / (25.0 * 9.80665)) : 0.0);
            if (s >= 100.0 && s <= 139.0) {
                tr.g_long.push_back(-1.2);
            } else if (s > 139.0 && s <= 178.539816) {
                tr.g_long.push_back(0.6);
            } else {
                tr.g_long.push_back(0.2);
            }
        }

        tr.time_s.push_back(t0_s);
        for (std::size_t i = 1; i < m; ++i) {
            const double ds = tr.s_m[i] - tr.s_m[i - 1];
            const double v_avg_mps = 0.5 * (tr.v_kph[i - 1] + tr.v_kph[i]) / 3.6;
            tr.time_s.push_back(tr.time_s.back() + ds / v_avg_mps);
        }
        return tr;
    }

    std::size_t count_csv_columns(const std::string& line) {
        return static_cast<std::size_t>(std::count(line.begin(), line.end(), ',')) + 1;
    }

    void test_build_sector_definitions_oval_and_autox() {
        const apexbench::TrackConfig oval = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        const auto oval_defs = apexbench::build_sector_definitions(oval);
        expect_true(oval_defs.size() == 4, "oval debe producir 4 sectores");
        expect_near(oval_defs.front().s_start_m, 0.0, 1e-9, "oval s_start");
        expect_near(oval_defs.back().s_end_m, 357.079632, 1e-4, "oval s_end");
        expect_near(oval_defs[1].radius_m, 25.0, 1e-6, "oval T1 radius");

        const apexbench::TrackConfig autox = apexbench::load_track_json(source_file("data/tracks/fsae_autox_demo.json"));
        const auto autox_defs = apexbench::build_sector_definitions(autox);
        expect_true(autox_defs.size() == 9, "fsae_autox_demo debe producir 9 sectores");
        expect_near(autox_defs.back().s_end_m, 388.513264, 1e-4, "autox s_end");
        expect_near(autox_defs[4].radius_m, 10.0, 1e-6, "autox T3 radius");
        expect_near(autox_defs[4].grip_scale, 0.90, 1e-6, "autox T3 grip_scale");
    }

    void test_analyze_sectors_entry_apex_exit_and_g() {
        const apexbench::TrackConfig oval = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        const SyntheticTrace tr = build_synthetic_oval_trace(357.079632, 1.0, 0.0, 0.0, 45.0);

        const apexbench::SectorTraceView view{tr.s_m, tr.time_s, tr.v_kph, tr.g_long, tr.g_lat};
        const apexbench::SectorAnalysisResult res = apexbench::analyze_track_sectors(oval, view);

        expect_true(res.sectors.size() == 4, "debe devolver 4 sectores");
        expect_true(!res.sectors[0].has_apex, "recta principal no debe marcar apex");
        expect_true(res.sectors[1].has_apex, "Turn 1 debe marcar apex");
        
        expect_near(res.sectors[1].entry_v_kph, 85.0, 0.1, "T1 entry_v_kph");
        expect_near(res.sectors[1].apex_v_kph, 45.0, 0.1, "T1 apex_v_kph");
        expect_near(res.sectors[1].apex_s_m, 139.27, 1.0, "T1 apex_s_m");

        const double u_178 = 78.0 / 78.539816;
        const double v_178 = 85.0 - 40.0 * (4.0 * u_178 * (1.0 - u_178));
        const double expected_t1_exit = v_178 + (res.sectors[1].s_end_m - 178.0) * (85.0 - v_178);
        expect_near(res.sectors[1].exit_v_kph, expected_t1_exit, 1e-4, "T1 exit_v_kph");

        expect_near(res.sectors[1].peak_brake_g, 1.2, 1e-6, "T1 peak_brake_g");
        expect_true(res.sectors[1].peak_abs_g_lat > 1.0, "T1 peak_abs_g_lat debe ser > 1 G");

        double sum_time = 0.0;
        for (const auto& s : res.sectors) {
            sum_time += s.sector_time_s;
        }
        expect_near(sum_time, tr.time_s.back(), 1e-9, "suma sector_time_s == total");
        expect_near(res.total_time_s, tr.time_s.back(), 1e-9, "total_time_s == time_s.back()");
    }

    void test_compare_sectors_cand_minus_ref_and_totals() {
        const apexbench::TrackConfig oval = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));

        const SyntheticTrace ref_tr = build_synthetic_oval_trace(357.079632, 1.0, 0.0, 5.0, 45.0);
        const SyntheticTrace cand_tr = build_synthetic_oval_trace(357.079632, 0.5, 0.0, 0.0, 55.0);

        const auto ref_res = apexbench::analyze_track_sectors(oval, {ref_tr.s_m, ref_tr.time_s, ref_tr.v_kph, ref_tr.g_long, ref_tr.g_lat});
        const auto cand_res = apexbench::analyze_track_sectors(oval, {cand_tr.s_m, cand_tr.time_s, cand_tr.v_kph, cand_tr.g_long, cand_tr.g_lat});

        const auto cmp = apexbench::compare_sector_analyses(cand_res, ref_res, "cand", "ref");
        expect_true(cmp.sectors.size() == 4, "cmp debe tener 4 sectores");
        expect_true(cmp.best_sector_index == 1, "Turn 1 debe ser el sector con mayor ganancia");
        expect_true(cmp.worst_sector_index == 2, "Back Straight debe ser el sector con mayor perdida");
        expect_true(cmp.sectors[1].delta_time_s < 0.0, "Turn 1 delta_time_s negativo");
        expect_true(cmp.sectors[2].delta_time_s > 0.0, "Back Straight delta_time_s positivo");
        expect_near(cmp.sectors[1].delta_apex_kph, 10.0, 0.2, "Turn 1 delta_apex_kph");
        expect_near(
            cmp.straight_delta_s + cmp.corner_delta_s,
            cmp.total_delta_s,
            1e-9,
            "straight_delta + corner_delta == total_delta"
        );
        expect_near(cmp.sectors.back().cum_delta_s, cmp.total_delta_s, 1e-9, "cum_delta final");
    }

    void test_analyze_sectors_coarse_ds_and_nonzero_t0() {
        const apexbench::TrackConfig oval = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        const double t0 = 12.5;
        const SyntheticTrace tr = build_synthetic_oval_trace(357.079632, 5.0, t0, 0.0, 50.0);

        const auto res = apexbench::analyze_track_sectors(oval, {tr.s_m, tr.time_s, tr.v_kph, {}, {}});
        double sum_time = 0.0;
        for (const auto& s : res.sectors) {
            sum_time += s.sector_time_s;
        }
        expect_near(sum_time, tr.time_s.back() - t0, 1e-9, "suma con t0 != 0");
        expect_near(res.total_time_s, tr.time_s.back() - t0, 1e-9, "total_time_s con t0 != 0");
    }

    void test_export_sector_csv_files() {
        apexbench::TrackConfig oval = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        oval.segments[1].name = "Turn 1, \"Hairpin\"";

        const SyntheticTrace ref_tr = build_synthetic_oval_trace(357.079632, 1.0, 0.0, 0.0, 45.0);
        const SyntheticTrace cand_tr = build_synthetic_oval_trace(357.079632, 1.0, 0.0, 2.0, 48.0);
        const auto ref_res = apexbench::analyze_track_sectors(oval, {ref_tr.s_m, ref_tr.time_s, ref_tr.v_kph, ref_tr.g_long, ref_tr.g_lat});
        const auto cand_res = apexbench::analyze_track_sectors(oval, {cand_tr.s_m, cand_tr.time_s, cand_tr.v_kph, cand_tr.g_long, cand_tr.g_lat});
        const auto cmp = apexbench::compare_sector_analyses(cand_res, ref_res, "cand", "ref");

        const auto single_path = std::filesystem::temp_directory_path() / "apex_sector_single.csv";
        const auto cmp_path = std::filesystem::temp_directory_path() / "apex_sector_cmp.csv";
        apexbench::export_sector_analysis_csv(single_path, cand_res);
        apexbench::export_sector_comparison_csv(cmp_path, cmp);

        auto read_lines = [](const std::filesystem::path& p) {
            std::ifstream in(p);
            std::vector<std::string> lines;
            std::string line;
            while (std::getline(in, line)) {
                if (!line.empty()) {
                    lines.push_back(line);
                }
            }
            return lines;
        };

        const auto single_lines = read_lines(single_path);
        const auto cmp_lines = read_lines(cmp_path);
        std::filesystem::remove(single_path);
        std::filesystem::remove(cmp_path);
        
        expect_true(single_lines.size() == 5, "single CSV debe tener header + 4 filas");
        expect_true(count_csv_columns(single_lines[0]) == 24, "single CSV header 24 columnas");
        expect_true(count_csv_columns(single_lines[1]) == 24, "single CSV fila recta 24 columnas");

        expect_true(cmp_lines.size() == 5, "cmp CSV debe tener header + 4 filas");
        expect_true(count_csv_columns(cmp_lines[0]) == 34, "cmp CSV header 34 columnas");
        expect_true(count_csv_columns(cmp_lines[1]) == 34, "cmp CSV fila recta 34 columnas");
        expect_true(cmp_lines[2].find("\"Turn 1, \"\"Hairpin\"\"\"") != std::string::npos, "escape CSV correcto");
    }

    void test_sector_analysis_rejects_bad_inputs() {
        const apexbench::TrackConfig oval = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        const apexbench::TrackConfig autox = apexbench::load_track_json(source_file("data/tracks/fsae_autox_demo.json"));

        const std::vector<double> s_ok = {0.0, 10.0, 20.0};
        const std::vector<double> t_ok = {0.0, 1.0, 2.0};
        const std::vector<double> v_short = {36.0, 36.0};
        expect_throws([&]() {
            apexbench::analyze_track_sectors(oval, {s_ok, t_ok, v_short, {}, {}});
        }, "tamano distinto");

        const std::vector<double> s_bad = {0.0, 20.0, 10.0};
        const std::vector<double> v_ok = {36.0, 36.0, 36.0};
        expect_throws([&]() {
            apexbench::analyze_track_sectors(oval, {s_bad, t_ok, v_ok, {}, {}});
        }, "s_m decreciente");

        const std::vector<double> t_bad = {0.0, 2.0, 1.0};
        expect_throws([&]() {
            apexbench::analyze_track_sectors(oval, {s_ok, t_bad, v_ok, {}, {}});
        }, "time_s decreciente");

        const std::vector<double> v_nan = {36.0, std::numeric_limits<double>::quiet_NaN(), 36.0};
        expect_throws([&]() {
            apexbench::analyze_track_sectors(oval, {s_ok, t_ok, v_nan, {}, {}});
        }, "NaN en v_kph");

        const SyntheticTrace oval_tr = build_synthetic_oval_trace(357.079632, 1.0, 0.0, 0.0, 45.0);
        expect_throws([&]() {
            apexbench::analyze_track_sectors(autox, {oval_tr.s_m, oval_tr.time_s, oval_tr.v_kph, {}, {}});
        }, "longitud de pista no coincide");

        const auto oval_res = apexbench::analyze_track_sectors(oval, {oval_tr.s_m, oval_tr.time_s, oval_tr.v_kph, {}, {}});
        const SyntheticTrace autox_tr = build_synthetic_oval_trace(388.513264, 1.0, 0.0, 0.0, 45.0);
        const auto autox_res = apexbench::analyze_track_sectors(autox, {autox_tr.s_m, autox_tr.time_s, autox_tr.v_kph, {}, {}});
        expect_throws([&]() {
            apexbench::compare_sector_analyses(oval_res, autox_res);
        }, "cantidad de sectores distinta");
    }
}

int main() {
    const std::vector<TestCase> cases = {
        {"build_sector_definitions_oval_and_autox", test_build_sector_definitions_oval_and_autox},
        {"analyze_sectors_entry_apex_exit_and_g", test_analyze_sectors_entry_apex_exit_and_g},
        {"compare_sectors_cand_minus_ref_and_totals", test_compare_sectors_cand_minus_ref_and_totals},
        {"analyze_sectors_coarse_ds_and_nonzero_t0", test_analyze_sectors_coarse_ds_and_nonzero_t0},
        {"export_sector_csv_files", test_export_sector_csv_files},
        {"sector_analysis_rejects_bad_inputs", test_sector_analysis_rejects_bad_inputs}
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
    std::cout << "\nResumen sector_analysis: "
              << (cases.size() - static_cast<std::size_t>(failed))
              << " passed, " << failed << " failed (total " << cases.size() << ").\n";
    return (failed == 0) ? 0 : 1;
}