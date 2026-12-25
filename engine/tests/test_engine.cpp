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
        expect_true(count_csv_fields(header) == 46, "Cabecera telemetry.csv debe tener 46 columnas");

        std::size_t data_rows = 0;
        std::string row;
        while (std::getline(in, row)) {
            if (!row.empty()) {
                expect_true(count_csv_fields(row) == 46, "Cada fila CSV debe tener 46 columnas");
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
        {"io_validation_rejects_bad_inputs", test_io_validation_rejects_bad_inputs}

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



   

