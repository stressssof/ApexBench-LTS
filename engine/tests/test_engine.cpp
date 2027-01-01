#include <algorithm>
#include <cmath>
#include <cstddef>
#include <exception>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

#include "apexbench/io.hpp"
#include "apexbench/solver.hpp"
#include "apexbench/types.hpp"
#include "apexbench/tire_model.hpp"
#include "apexbench/drivetrain.hpp"


namespace {

    namespace fs = std::filesystem;

    struct TestCase {
        std::string name;
        std::function<void()> fn;
    };

    class TestFailure final  : public std::runtime_error {
        public: 
            explicit TestFailure(const std::string& msg) : std::runtime_error(msg) {}
    };

    void expect_true(bool condition, const std::string& msg) {
        if (!condition) {
            throw TestFailure(msg);
        }
    }

    void expect_near(double actual, double expected, double tol, const std::string& label) {
        const double diff = std::abs(actual - expected);
        if (!std::isfinite(actual) || diff > tol) {
            std::ostringstream oss;
            oss << std::fixed << std::setprecision(6) << label << ": obtenido=" << actual << ", esperado=" << expected << ", diff=" << diff << ", tol=" << tol;
            throw TestFailure(oss.str());  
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
            throw TestFailure(label + ": se esperaba excepcion y no se lanzo");
        }
    }

    class ScopedTempFile {
        public:
            explicit ScopedTempFile(const std::string& filename) : path_(fs::temp_directory_path() / filename) {}

            ~ScopedTempFile() noexcept {
                std::error_code ec;
                fs::remove(path_, ec);
            }

            ScopedTempFile(const ScopedTempFile&) = delete;
            ScopedTempFile& operator=(const ScopedTempFile&) = delete;

            void write_text(const std::string& content) const {
                std::ofstream out(path_, std::ios::trunc);
                if (!out.is_open()) {
                    throw TestFailure("No se pudo crear el archivo temporal: " + path_.string());
                }
                out << content;
                out.flush();
                if (!out.good()) {
                    throw TestFailure("Error al escribir el archivo temporal: " + path_.string());
                }
            }

            const fs::path& path() const noexcept { return path_; }

        private:
            fs::path path_;

    };

    fs::path source_file(const char* relative_path) {
        return fs::path(APEXBENCH_SOURCE_DIR) / relative_path;
    }

    std::size_t count_csv_fields(const std::string& line) {
        if (line.empty()) {
            return 0;
        }
        std::size_t count = 1;
        for (char c : line) {
            if (c == ',') {
                ++count;
            }
        }
        return count;
    }

    std::string minimal_vehicle_json(
        const std::string& schema_version,
        const std::string& susp_block,
        const std::string& aero_extra
    ) {
        return R"json({
        "schema_version": ")json" + schema_version + R"json(",
        "name": "Test Vehicle",
        "mass_kg": 280.0, 
        "wheelbase_m": 1.55, 
        "cg_height_m": 0.28,
        "front_weight_dist": 0.45,
        "track_front_m": 1.22,
        "track_rear_m": 1.18,
        "chassis": {
            "lltd_front": 0.48,
            "brake_bias_front": 0.66
        }, )json" + susp_block + R"json(
        "aero": {
            "frontal_area_m2": 1.10,
            "cl": 1.80,
            "cd": 1.05,
            "aero_balance_front": 0.42)json" + aero_extra + R"json(
        },
        "tires": {
            "mu_lat": 1.45,
            "mu_long_accel": 1.25,
            "mu_long_brake": 1.45,
            "load_sensitivity": 0.00015
        },
        "powertrain": {
        "max_power_W": 60000.0,
        "drivetrain_efficiency": 0.90,
        "max_speed_mps": 35.0,
        "rolling_resistance_coeff": 0.015,
        "drive_layout": "rwd"
        }
        })json";
    }

    void test_track_discretization_oval() {
        const apexbench::TrackConfig track = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        const apexbench::TrackGeometry geom = apexbench::discretize_track(track, 1.0);
        expect_true(geom.points.size() == 358, "Oval Test Track debe tener 358 puntos con ds=1.0");
        expect_near(geom.total_length_m, 357.079632, 1e-4, "total_lenght_m");
        expect_true(geom.closure_error_m < 1e-5, "closure_error_m debe ser < 1e-5");
    }

    void test_regression_point_mass_baseline() {
        const apexbench::VehicleConfig vehicle = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_baseline.json"));
        const apexbench::TrackConfig track = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        const apexbench::TrackGeometry geom = apexbench::discretize_track(track, 1.0);

        const apexbench::SimulationResult via_enum = apexbench::solve_lap(vehicle, track, geom, apexbench::SolverModel::PointMass);
        const apexbench::SimulationResult via_wrapper = apexbench::solve_point_mass_3pass(vehicle, track, geom);

        expect_true(via_enum.summary.solver_model == "point_mass_3pass", "solver_model point_mass");
        expect_true(via_wrapper.summary.solver_model == "point_mass_3pass", "wrapper point_mass debe usar PointMass");
        expect_near(via_enum.summary.lap_time_s, 14.763, 1e-3, "PM lap_time_s");
        expect_near(via_wrapper.summary.lap_time_s, via_enum.summary.lap_time_s, 1e-12, "PM wrapper parity");
        expect_near(via_enum.summary.min_speed_mps, 20.49, 0.02, "PM min_speed_mps");
        expect_near(via_enum.summary.max_speed_mps, 33.86, 0.02, "PM max_speed_mps");
        expect_near(via_enum.summary.peak_lat_g, 1.71, 0.02, "PM peak_lat_g");
        expect_near(via_enum.summary.peak_accel_g, 0.82, 0.02, "PM peak_accel_g");
        expect_near(via_enum.summary.peak_brake_g, 2.47, 0.02, "PM peak_brake_g");
        expect_near(via_enum.summary.min_wheel_load_N, 724.76, 0.05, "PM min_wheel_load_N");
        expect_near(via_enum.summary.max_wheel_load_N, 1158.44, 0.05, "PM max_wheel_load_N");
        expect_true(via_enum.summary.wheel_lift_events == 0, "PM wheel_lift_events debe ser 0");
    }

    void test_regression_load_transfer_baseline() {
        const apexbench::VehicleConfig vehicle = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_baseline.json"));
        const apexbench::TrackConfig track = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        const apexbench::TrackGeometry geom = apexbench::discretize_track(track, 1.0);

        const apexbench::SimulationResult via_enum = apexbench::solve_lap(vehicle, track, geom, apexbench::SolverModel::LoadTransfer);
        const apexbench::SimulationResult via_wrapper = apexbench::solve_load_transfer_3pass(vehicle, track, geom);

        expect_true(via_enum.summary.solver_model == "load_transfer_3pass", "solver_model load_transfer");
        expect_true(via_wrapper.summary.solver_model == "load_transfer_3pass", "wrapper load_transfer");
        expect_near(via_enum.summary.lap_time_s, 15.311022, 1e-4, "LT baseline lap_time_s");
        expect_near(via_wrapper.summary.lap_time_s, via_enum.summary.lap_time_s, 1e-12, "LT wrapper parity");
        expect_near(via_enum.summary.min_speed_mps, 19.54, 0.02, "LT min_speed_mps");
        expect_near(via_enum.summary.max_speed_mps, 33.52, 0.02, "LT max_speed_mps");
        expect_near(via_enum.summary.peak_lat_g, 1.56, 0.02, "LT peak_lat_g");
        expect_near(via_enum.summary.peak_accel_g, 0.82, 0.02, "LT peak_accel_g");
        expect_near(via_enum.summary.peak_brake_g, 2.17, 0.02, "LT peak_brake_g");
        expect_near(via_enum.summary.min_wheel_load_N, 244.15, 0.05, "LT min_wheel_load_N");
        expect_near(via_enum.summary.max_wheel_load_N, 1433.65, 0.05, "LT max_wheel_load_N");
        expect_near(via_enum.summary.oversteer_limit_fraction, 0.4399, 1e-3, "LT oversteer_limit_fraction");
        expect_true(via_enum.summary.wheel_lift_events == 0, "LT wheel_lift_events debe ser 0");
        expect_true(via_enum.summary.aero_non_converged_events == 0, "LT aero_non_converged_events debe ser 0");
    }

    void test_regression_dynamic_aero() {
        const apexbench::VehicleConfig base_v = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_baseline.json"));
        const apexbench::VehicleConfig aero_v = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_aero_dynamic.json"));
        const apexbench::TrackConfig track = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        const apexbench::TrackGeometry geom = apexbench::discretize_track(track, 1.0);

        const apexbench::SimulationResult base_res = apexbench::solve_load_transfer_3pass(base_v, track, geom);
        const apexbench::SimulationResult aero_res = apexbench::solve_load_transfer_3pass(aero_v, track, geom);

        expect_near(aero_res.summary.lap_time_s, 15.297844, 1e-4, "Aero lap_time_s");
        expect_true(aero_res.summary.lap_time_s < base_res.summary.lap_time_s, "Aero dinamica debe mejorar vuelta vs base");
        expect_near(aero_res.summary.max_speed_mps, 33.467691, 1e-3, "Aero max_speed_mps");
        expect_near(aero_res.summary.min_speed_mps, 19.558562, 1e-3, "Aero min_speed_mps");
        expect_near(aero_res.summary.peak_brake_g, 2.216183, 1e-3, "Aero peak_brake_g");
        expect_near(aero_res.summary.min_wheel_load_N, 246.153507, 0.05, "Aero min_wheel_load_N");
        expect_near(aero_res.summary.max_wheel_load_N, 1538.620476, 0.05, "Aero max_wheel_load_N");
        expect_true(aero_res.summary.aero_non_converged_events == 0, "Aero debe converger en todos los nodos");
        expect_true(aero_res.summary.max_aero_iterations > 1 && aero_res.summary.max_aero_iterations <= 50, "Rango de iteraciones aero");
    }

    void test_static_equilibrium_and_lateral_symmetry() {
        const apexbench::VehicleConfig v = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_baseline.json"));
        const apexbench::TrackConfig t = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));

        const apexbench::WheelLoads eq = apexbench::compute_wheel_loads(v, t, 0.0, 0.0, 0.0);
        const double weight_N = v.mass_kg * apexbench::kGravityMps2;
        const double total_4w = eq.fz_fl_N + eq.fz_fr_N + eq.fz_rl_N + eq.fz_rr_N;
        expect_near(total_4w, weight_N, 1e-9, "Suma estatica 4 ruedas");
        expect_near(eq.fz_front_axle_N, weight_N * v.front_weight_dist, 1e-9, "Eje delantero estatico");
        expect_near(eq.fz_fl_N, eq.fz_fr_N, 1e-9, "Simetria FL/FR estatica");
        expect_near(eq.fz_rl_N, eq.fz_rr_N, 1e-9, "Simetria RL/RR estatica");

        const apexbench::WheelLoads pos = apexbench::compute_wheel_loads(v, t, 20.0, 0.0, 10.0);
        const apexbench::WheelLoads neg = apexbench::compute_wheel_loads(v, t, 20.0, 0.0, -10.0);
        expect_true(pos.fz_fr_N > pos.fz_fl_N, "ay > 0 debe cargar ruedas derechas delanteras");
        expect_true(neg.fz_fl_N > neg.fz_fr_N, "ay < 0 debe cargar ruedas izquierdas delanteras");
        expect_near(pos.fz_fl_N, neg.fz_fr_N, 1e-9, "Simetria lateral delantera");
        expect_near(pos.fz_rl_N, neg.fz_rr_N, 1e-9, "Simetria lateral trasera");
        expect_near(pos.dfz_lat_front_N, -neg.dfz_lat_front_N, 1e-9, "Signo dfz_lat_front");
        expect_near(pos.dfz_lat_rear_N, -neg.dfz_lat_rear_N, 1e-9, "Signo dfz_lat_rear");
    }

    void test_longitudinal_load_transfer_conservation() {
        const apexbench::VehicleConfig v = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_baseline.json"));
        const apexbench::TrackConfig t = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));

        const apexbench::WheelLoads steady = apexbench::compute_wheel_loads(v, t, 25.0, 0.0, 0.0);
        const apexbench::WheelLoads brake = apexbench::compute_wheel_loads(v, t, 25.0, -15.0, 0.0);
        const apexbench::WheelLoads accel = apexbench::compute_wheel_loads(v, t, 25.0, 8.0, 0.0);

        expect_true(brake.fz_front_axle_N > steady.fz_front_axle_N, "Frenada debe cargar el eje delantero");
        expect_true(brake.fz_rear_axle_N < steady.fz_rear_axle_N, "Frenada debe descargar el eje trasero");
        expect_true(accel.fz_rear_axle_N > steady.fz_rear_axle_N, "Aceleracion debe cargar el eje trasero");
        expect_near(brake.fz_front_axle_N + brake.fz_rear_axle_N, steady.fz_front_axle_N + steady.fz_rear_axle_N, 1e-9, "Conservacion de fz en frenada");

    }

    void test_dynamic_aero_response_and_consistency() {
        const apexbench::VehicleConfig v = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_aero_dynamic.json"));
        const apexbench::TrackConfig t = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        
        const apexbench::WheelLoads wl = apexbench::compute_wheel_loads(v, t, 33.2, -21.7, 0.0);    
        expect_true(wl.aero_converged, "Punto fijo aero debe converger");
        expect_near(wl.ride_height_front_m, v.min_ride_height_m, 1e-9, "Tope inferior frontal en frenada");
        expect_true(wl.ride_height_rear_m > v.ride_height_rear_static_m, "Eje trasero debe subir en frenada");
        expect_true(wl.pitch_deg > 0.0, "Cabeceo positivo en frenada");

        const double dh_f = wl.ride_height_front_m - v.ride_height_front_static_m;
        const double dh_r = wl.ride_height_rear_m - v.ride_height_rear_static_m;
        const double exp_cl = std::clamp(
            v.cl + v.dcl_dh_front_1pm * dh_f + v.dcl_dh_rear_1pm * dh_r + v.dcl_dpitch_1pdeg * wl.pitch_deg,
            v.cl_min,
            v.cl_max
        );

        const double exp_cd = std::clamp(
            v.cd + v.dcd_dh_front_1pm * dh_f + v.dcd_dh_rear_1pm * dh_r + v.dcd_dpitch_1pdeg * wl.pitch_deg,
            v.cd_min,
            v.cd_max
        );

        const double exp_bal = std::clamp(
            v.aero_balance_front + v.dbal_dh_front_1pm * dh_f + v.dbal_dh_rear_1pm * dh_r + v.dbal_dpitch_1pdeg * wl.pitch_deg,
            v.aero_balance_front_min,
            v.aero_balance_front_max
        );

        expect_near(wl.cl_eff, exp_cl, 1e-4, "Consistencia cl_eff");
        expect_near(wl.cd_eff, exp_cd, 1e-4, "Consistencia cd_eff");
        expect_near(wl.aero_balance_front_eff, exp_bal, 1e-4, "Consistencia aero_balance_front_eff");
        expect_true(std::abs((wl.cl_eff - wl.cd_eff) - (v.cl - v.cd)) > 0.05, "cl_eff y cd_eff deben responder con sensibilidades independientes");
    
    }

    void test_dynamic_aero_saturation_clamps() {
        apexbench::VehicleConfig v = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_aero_dynamic.json"));
        const apexbench::TrackConfig t = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        v.dcl_dh_front_1pm = -500.0;
        v.dcd_dh_front_1pm = -500.0;
        v.dbal_dh_front_1pm = -500.0;

        const apexbench::WheelLoads wl = apexbench::compute_wheel_loads(v, t, 33.0, -20.0, 0.0);
        expect_near(wl.cl_eff, v.cl_max, 1e-12, "Saturacion cl_max");
        expect_near(wl.cd_eff, v.cd_max, 1e-12, "Saturacion cd_max");
        expect_near(wl.aero_balance_front_eff, v.aero_balance_front_max, 1e-12, "Saturacion aero_balance_front_max");

    }

    void test_wheel_lift_and_rollover_flags() {
        apexbench::VehicleConfig v = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_baseline.json"));
        const apexbench::TrackConfig t = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));

        v.lltd_front = 0.75;
        const apexbench::WheelLoads lift_only = apexbench::compute_wheel_loads(v, t, 10.0, 0.0, 16.0);
        expect_true(lift_only.wheel_lift, "Debe detectar wheel_lift con lltd alto");
        expect_true(!lift_only.rollover, "No debe marcar rollover antes del limite total");
        expect_near(lift_only.fz_fl_N, 0.0, 1e-12, "Rueda interior descargada a 0");

        const apexbench::WheelLoads roll = apexbench::compute_wheel_loads(v, t, 10.0, 0.0, 40.0);
        expect_true(roll.wheel_lift && roll.rollover, "Debe detectar rollover con ay extremo");

    }

    void test_analytical_skidpad_point_mass() {
        apexbench::VehicleConfig v{};
        v.schema_version = "1.0";
        v.name = "Analytical Skidpad Car";
        v.mass_kg = 280.0;
        v.wheelbase_m = 1.55;
        v.cg_height_m = 0.28;
        v.front_weight_dist = 0.50;
        v.track_front_m = 1.20;
        v.track_rear_m = 1.20;
        v.lltd_front = 0.50;
        v.brake_bias_front = 0.60;
        v.frontal_area_m2 = 0.0;
        v.cl = 0.0;
        v.cd = 0.0;
        v.aero_balance_front = 0.50;
        v.mu_lat = 1.50;
        v.mu_long_accel = 1.50;
        v.mu_long_brake = 1.50;
        v.load_sensitivity = 0.0;
        v.max_power_W = 1.0e-7;
        v.drivetrain_efficiency = 1.0;
        v.max_speed_mps = 100.0;
        v.rolling_resistance_coeff = 0.0;
        v.drive_layout = apexbench::DriveLayout::Rwd;

        constexpr double kRadiusM = 25.0;
        apexbench::TrackSegment circle{};
        circle.name = "Skidpad 25m";
        circle.type = apexbench::SegmentType::LeftCorner;
        circle.length_m = 2.0 * std::numbers::pi * kRadiusM;
        circle.radius_m = kRadiusM;
        circle.grip_scale = 1.0;

        apexbench::TrackConfig t{};
        t.schema_version = "1.0";
        t.name = "Analytical Skidpad";
        t.closed_loop = true;
        t.segments.push_back(circle);

        const apexbench::TrackGeometry geom = apexbench::discretize_track(t, 1.0);
        const apexbench::SimulationResult res = apexbench::solve_point_mass_3pass(v, t, geom);
        const double v_exact = std::sqrt(v.mu_lat * apexbench::kGravityMps2 * kRadiusM);
        const double t_exact = circle.length_m / v_exact;
        expect_near(res.summary.avg_speed_mps, v_exact, 1e-4, "Velocidad analitica skidpad");
        expect_near(res.summary.lap_time_s, t_exact, 1e-4, "Tiempo analitico skidpad");
    
    }

    void test_telemetry_csv_column_alignment() {
        const apexbench::VehicleConfig v = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_aero_dynamic.json"));
        const apexbench::TrackConfig t = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        const apexbench::TrackGeometry geom = apexbench::discretize_track(t, 1.0);
        const apexbench::SimulationResult res = apexbench::solve_load_transfer_3pass(v, t, geom);

        ScopedTempFile csv_file("apexbench_test_telemetry.csv");
        apexbench::write_telemetry_csv(csv_file.path(), res);

        std::ifstream in(csv_file.path());
        expect_true(in.is_open(), "Debe abrir CSV generado");

        std::string header;
        std::getline(in, header);
        expect_true(count_csv_fields(header) == 63, "Cabecera telemetry.csv debe tener 63 columnas");

        std::size_t data_rows = 0;
        std::string row;
        while (std::getline(in, row)) {
            if (!row.empty()) {
                expect_true(count_csv_fields(row) == 63, "Cada fila CSV debe tener 63 columnas");
                ++data_rows;
            }
        }
        expect_true(data_rows == res.samples.size(), "Numero de filas CSV debe coincidir con samples");
    
    }

    void test_io_validation_rejects_bad_inputs() {
        ScopedTempFile tmp_file("apexbench_test_invalid.json");

        tmp_file.write_text("{ invalid json");
        expect_throws([&]() { (void)apexbench::load_vehicle_json(tmp_file.path()); }, "JSON malformado");

        tmp_file.write_text(minimal_vehicle_json("2.0", "", ""));
        expect_throws([&]() { (void)apexbench::load_vehicle_json(tmp_file.path()); }, "schema_version 2.0");

        tmp_file.write_text(minimal_vehicle_json("1.0", "", R"json(,"cl_min": 2.5, "cl_max": 1.5)json"));
        expect_throws([&]() { (void)apexbench::load_vehicle_json(tmp_file.path()); }, "cl_min > cl_max");

        const std::string bad_susp = R"json(
        "suspension": {
            "ride_height_front_static_m": 0.005,
            "ride_height_rear_static_m": 0.040,
            "min_ride_height_m": 0.010,
            "heave_stiffness_front_Npm": 90000.0,
            "heave_stiffness_rear_Npm": 100000.0
        };)json";
            tmp_file.write_text(minimal_vehicle_json("1.0", bad_susp, ""));
        expect_throws([&]() { (void)apexbench::load_vehicle_json(tmp_file.path()); }, "ride_height_front < min_ride_height");

        const std::string bad_track = R"json(
        "schema_version": "1.0",
        "name": "Bad Track",
        "closed_loop": false,
        "air_density_kgpm3": 1.225,
        "segments": [
            { "name": "Bad Straight", "type": "straight", "length_m": 50.0, "radius_m": 10.0, "grip_scale": 1.0 }
        ]
        })json";
            tmp_file.write_text(bad_track);
        expect_throws([&]() { (void)apexbench::load_track_json(tmp_file.path()); }, "Recta con radius_m != 0");
        
    }

    void test_pacejka_magic_formula_odd_symmetry_and_peak() {
        const apexbench::VehicleConfig v = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_pacejka.json"));
        const double fz_ref = 0.25 * v.mass_kg * apexbench::kGravityMps2;
        const apexbench::PacejkaAxleModel front = apexbench::build_pacejka_axle_model(v.pacejka_front, fz_ref);

        const double alpha_p = front.alpha_peak_rad;
        const apexbench::TireForceResult at_peak = apexbench::evaluate_pacejka_combined(front, fz_ref, alpha_p, 0.0);
        const apexbench::TireForceResult at_neg = apexbench::evaluate_pacejka_combined(front, fz_ref, -alpha_p, 0.0);
        const apexbench::TireForceResult past_peak = apexbench::evaluate_pacejka_combined(front, fz_ref, 2.5 * alpha_p, 0.0);

        expect_near(at_peak.fy_N, front.params.mu_lat * fz_ref, 1e-6, "Pico lateral a Fz ref");
        expect_near(at_peak.fx_N, 0.0, 1e-12, "Fx cero en deriva pura");
        expect_near(at_neg.fy_N, -at_peak.fy_N, 1e-9, "Simetria impar Fy(-alpha)");
        expect_true(past_peak.fy_N < at_peak.fy_N && past_peak.fy_N > 0.0, "Caida post-pico lateral");

        const double kappa_p = front.kappa_peak;
        const apexbench::TireForceResult brake_p = apexbench::evaluate_pacejka_combined(front, fz_ref, 0.0, -kappa_p);
        const apexbench::TireForceResult accel_p = apexbench::evaluate_pacejka_combined(front, fz_ref, 0.0, kappa_p);
        expect_near(accel_p.fx_N, front.params.mu_long_accel * fz_ref, 1e-6, "Pico traccion");
        expect_near(brake_p.fx_N, -front.params.mu_long_brake * fz_ref, 1e-6, "Pico frenada");
    }

    void test_pacejka_combined_slip_coupling() {
        const apexbench::VehicleConfig v = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_pacejka.json"));
        const double fz_ref = 0.25 * v.mass_kg * apexbench::kGravityMps2;
        const apexbench::PacejkaAxleModel model = apexbench::build_pacejka_axle_model(v.pacejka_front, fz_ref);

        const apexbench::TireForceResult pure = apexbench::evaluate_pacejka_combined(
            model, fz_ref, 0.7 * model.alpha_peak_rad, 0.0
        );
        const apexbench::TireForceResult comb = apexbench::evaluate_pacejka_combined(
            model, fz_ref, 0.7 * model.alpha_peak_rad, -0.5 * model.kappa_peak
        );
        expect_true(std::abs(comb.fy_N) < std::abs(pure.fy_N), "Frenada debe reducir Fy disponible");
        expect_true(comb.fx_N < 0.0, "Frenada combinada debe producir Fx negativa");

        const double dx_max = apexbench::pacejka_axle_peak_fx_N(model, fz_ref, fz_ref, true);
        const double dy_max = apexbench::pacejka_axle_peak_fy_N(model, fz_ref, fz_ref);
        const double fx_req = 0.40 * dx_max;
        const double fy_req = 0.50 * dy_max;
        const apexbench::AxleSlipState slip = apexbench::invert_pacejka_axle_slip(
            model, fz_ref, fz_ref, fx_req, fy_req
        );
        const apexbench::TireForceResult round_trip = apexbench::evaluate_pacejka_combined(
            model, fz_ref, slip.alpha_rad, slip.kappa
        );
        expect_near(2.0 * round_trip.fx_N, fx_req, 1e-4, "Round-trip Fx combinado");
        expect_near(2.0 * round_trip.fy_N, fy_req, 1e-4, "Round-trip Fy combinado");
        expect_true(!slip.saturated, "Punto interior no debe saturar");
    }

    void test_pacejka_load_sensitivity_monotonic_mu() {
        const apexbench::VehicleConfig v = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_pacejka.json"));
        const double fz_ref = 0.25 * v.mass_kg * apexbench::kGravityMps2;
        const apexbench::PacejkaAxleModel model = apexbench::build_pacejka_axle_model(v.pacejka_front, fz_ref);

        const apexbench::TireForceResult low = apexbench::evaluate_pacejka_combined(model, 400.0, model.alpha_peak_rad, 0.0);
        const apexbench::TireForceResult high = apexbench::evaluate_pacejka_combined(model, 1200.0, model.alpha_peak_rad, 0.0);

        expect_true(high.mu_y_eff < low.mu_y_eff, "Sensibilidad a la carga debe reducir mu efectivo");
        expect_true(high.fy_N > low.fy_N, "Mayor carga debe seguir generando mas fuerza total");
    }

    void test_regression_pacejka_vehicle() {
        const apexbench::VehicleConfig v = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_pacejka.json"));
        const apexbench::TrackConfig t = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        const apexbench::TrackGeometry geom = apexbench::discretize_track(t, 1.0);
        const apexbench::SimulationResult res = apexbench::solve_load_transfer_3pass(v, t, geom);

        expect_true(v.tire_model == apexbench::TireModelType::PacejkaCombined, "Modelo Pacejka cargado");
        expect_near(res.summary.lap_time_s, 15.237061, 1e-4, "Pacejka lap_time_s");
        expect_true(res.summary.aero_non_converged_events == 0, "Aero debe converger con Pacejka");
        expect_near(res.summary.max_abs_alpha_front_deg, 10.028970, 1e-3, "Pacejka max_abs_alpha_front_deg");
        expect_near(res.summary.max_abs_alpha_rear_deg, 5.782441, 1e-3, "Pacejka max_abs_alpha_rear_deg");
        expect_near(res.summary.max_abs_kappa, 0.118674, 1e-3, "Pacejka max_abs_kappa");
        expect_true(res.summary.tire_saturated_events == 158, "Pacejka tire_saturated_events debe ser 158");

        ScopedTempFile curve_csv("apexbench_test_tire_curves.csv");
        apexbench::export_tire_curves_csv(curve_csv.path(), v);
        std::ifstream in(curve_csv.path());
        expect_true(in.is_open(), "Debe abrir CSV de curvas Pacejka");
        std::string header;
        std::getline(in, header);
        expect_true(count_csv_fields(header) == 11, "Cabecera de curvas Pacejka debe tener 11 columnas");
        std::size_t rows = 0;
        std::string line;
        while (std::getline(in, line)) {
            if (!line.empty()) {
                expect_true(count_csv_fields(line) == 11, "Cada fila de curvas Pacejka debe tener 11 columnas");
                ++rows;
            }
        }
        expect_true(rows == 2330, "Exportacion de curvas Pacejka debe generar 2330 filas");
    }

    void test_io_validation_rejects_bad_pacejka() {
        ScopedTempFile tmp("apexbench_test_bad_pacejka.json");
        const auto make_json = [](const std::string& model, const std::string& pacejka_body) {
            return R"json({
                "schema_version": "1.0",
                "name": "Bad Pacejka",
                "mass_kg": 280.0,
                "wheelbase_m": 1.55,
                "cg_height_m": 0.28,
                "front_weight_dist": 0.45,
                "track_front_m": 1.22,
                "track_rear_m": 1.18,
                "aero": { "frontal_area_m2": 1.1, "cl": 1.8, "cd": 1.05, "aero_balance_front": 0.42 },
                "tires": {
                    "model": ")json" + model + R"json(",
                    "mu_lat": 1.45,
                    "mu_long_accel": 1.25,
                    "mu_long_brake": 1.45,
                    "load_sensitivity": 0.00015,
                    "pacejka": { )json" + pacejka_body + R"json( }
                },
                "powertrain": {
                    "max_power_W": 60000.0,
                    "drivetrain_efficiency": 0.90,
                    "max_speed_mps": 35.0,
                    "rolling_resistance_coeff": 0.015,
                    "drive_layout": "rwd"
                }
            })json";
        };

        tmp.write_text(make_json("modelo_inexistente", R"json("B_lat": 13.5)json"));
        expect_throws([&]() { (void)apexbench::load_vehicle_json(tmp.path()); }, "tires.model invalido");

        tmp.write_text(make_json("pacejka_combined", R"json("C_lat": 2.5)json"));
        expect_throws([&]() { (void)apexbench::load_vehicle_json(tmp.path()); }, "C_lat fuera de (1, 2)");

        tmp.write_text(make_json("pacejka_combined", R"json("E_lat": 1.2)json"));
        expect_throws([&]() { (void)apexbench::load_vehicle_json(tmp.path()); }, "E_lat >= 1");

        tmp.write_text(make_json("pacejka_combined", R"json("B_long": 0.0)json"));
        expect_throws([&]() { (void)apexbench::load_vehicle_json(tmp.path()); }, "B_long <= 0");
    }

    void test_drivetrain_torque_curve_and_save_roundtrip() {
        const apexbench::VehicleConfig v = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_drivetrain.json"));
        const apexbench::TrackConfig track = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        const apexbench::TrackGeometry geom = apexbench::discretize_track(track, 1.0);
        const apexbench::SimulationResult res = apexbench::solve_lap(v, track, geom, apexbench::SolverModel::LoadTransfer);

        expect_true(v.powertrain_mode == apexbench::PowertrainMode::TorqueCurve, "mode torque_curve");
        expect_true(res.summary.max_gear_used >= 3 && res.summary.max_gear_used <= 5, "rango de marchas");
        expect_true(res.summary.peak_rpm > 6000.0 && res.summary.peak_rpm <= 12000.5, "rango RPM");
        expect_true(res.summary.total_energy_kWh > 0.0, "energia > 0");
        expect_true(res.summary.fuel_used_L > 0.0, "fuel_used_L > 0");

        const auto tmp_path = std::filesystem::temp_directory_path() / "apexbench_roundtrip_veh.json";
        apexbench::save_vehicle_json(tmp_path, v);
        const apexbench::VehicleConfig v2 = apexbench::load_vehicle_json(tmp_path);
        std::filesystem::remove(tmp_path);

        expect_true(v2.powertrain_mode == v.powertrain_mode, "roundtrip powertrain_mode");
        expect_true(v2.diff_type == v.diff_type, "roundtrip diff_type");
        expect_true(v2.gear_ratios.size() == v.gear_ratios.size(), "roundtrip gear_ratios");
        expect_true(v2.torque_curve.size() == v.torque_curve.size(), "roundtrip torque_curve");
    }

    void test_simple_g_keeps_downforce_without_load_sensitivity() {
        apexbench::VehicleConfig v = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_baseline.json"));
        v.tire_model = apexbench::TireModelType::SimpleG;
        v.load_sensitivity = 0.0005;  // debe ser ignorado en SimpleG

        const apexbench::WheelLoads wl = apexbench::compute_wheel_loads(v, apexbench::load_track_json(source_file("data/tracks/oval_test.json")), 25.0, 0.0, 0.0);
        expect_true(wl.downforce_N > 0.0, "SimpleG debe mantener downforce");

        const apexbench::TrackConfig track = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        const apexbench::TrackGeometry geom = apexbench::discretize_track(track, 1.0);
        const apexbench::SimulationResult r1 =
        apexbench::solve_lap(v, track, geom, apexbench::SolverModel::LoadTransfer);

        v.load_sensitivity = 0.0;
        const apexbench::SimulationResult r2 = apexbench::solve_lap(v, track, geom, apexbench::SolverModel::LoadTransfer);
        expect_near(r1.summary.lap_time_s, r2.summary.lap_time_s, 1e-12, "SimpleG ignora load_sensitivity");
    }

    void test_diff_ordering_open_lsd_locked() {
        apexbench::VehicleConfig v = apexbench::load_vehicle_json(source_file("data/vehicles/fsae_drivetrain.json"));
        const apexbench::TrackConfig track = apexbench::load_track_json(source_file("data/tracks/oval_test.json"));
        const apexbench::TrackGeometry geom = apexbench::discretize_track(track, 1.0);

        v.diff_type = apexbench::DiffType::Open;
        const auto r_open = apexbench::solve_lap(v, track, geom, apexbench::SolverModel::LoadTransfer);

        v.diff_type = apexbench::DiffType::Lsd;
        const auto r_lsd = apexbench::solve_lap(v, track, geom, apexbench::SolverModel::LoadTransfer);

        v.diff_type = apexbench::DiffType::Locked;
        const auto r_locked = apexbench::solve_lap(v, track, geom, apexbench::SolverModel::LoadTransfer);

        expect_true(r_locked.summary.lap_time_s <= r_lsd.summary.lap_time_s + 1e-6, "Locked <= LSD");
        expect_true(r_lsd.summary.lap_time_s <= r_open.summary.lap_time_s + 1e-6, "LSD <= Open");
    }


}

int main() {
    const std::vector<TestCase> cases = {   
        {"track_discretization_oval", test_track_discretization_oval},
        {"regression_point_mass_baseline", test_regression_point_mass_baseline},
        {"regression_load_transfer_baseline", test_regression_load_transfer_baseline},
        {"regression_dynamic_aero", test_regression_dynamic_aero},
        {"static_equilibrium_and_lateral_symmetry", test_static_equilibrium_and_lateral_symmetry},
        {"longitudinal_load_transfer_conservation", test_longitudinal_load_transfer_conservation},
        {"dynamic_aero_response_and_consistency", test_dynamic_aero_response_and_consistency},
        {"dynamic_aero_saturation_clamps", test_dynamic_aero_saturation_clamps},
        {"wheel_lift_and_rollover_flags", test_wheel_lift_and_rollover_flags},
        {"analytical_skidpad_point_mass", test_analytical_skidpad_point_mass},
        {"telemetry_csv_column_alignment", test_telemetry_csv_column_alignment},
        {"io_validation_rejects_bad_inputs", test_io_validation_rejects_bad_inputs},
        {"pacejka_magic_formula_odd_symmetry_and_peak", test_pacejka_magic_formula_odd_symmetry_and_peak},
        {"pacejka_combined_slip_coupling", test_pacejka_combined_slip_coupling},
        {"pacejka_load_sensitivity_monotonic_mu", test_pacejka_load_sensitivity_monotonic_mu},
        {"regression_pacejka_vehicle", test_regression_pacejka_vehicle},
        {"io_validation_rejects_bad_pacejka", test_io_validation_rejects_bad_pacejka},
        {"drivetrain_torque_curve_and_save_roundtrip", test_drivetrain_torque_curve_and_save_roundtrip},
        {"simple_g_keeps_downforce_without_load_sensitivity", test_simple_g_keeps_downforce_without_load_sensitivity},
        {"diff_ordering_open_lsd_locked", test_diff_ordering_open_lsd_locked}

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
     std::cout << "\nResumen: " << (cases.size() - static_cast<std::size_t>(failed))
              << " passed, " << failed << " failed (total " << cases.size() << ").\n";
    return (failed == 0) ? 0 : 1;
}



   

