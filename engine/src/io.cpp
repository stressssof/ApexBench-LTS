#include "apexbench/io.hpp"
#include "apexbench/tire_model.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <string>

#include <nlohmann/json.hpp>

namespace apexbench {
    namespace {

        using Json = nlohmann::json;
        using OrderedJson = nlohmann::ordered_json;

        Json read_json_file(const std::filesystem::path& path) {
            std::ifstream file(path);
            if (!file.is_open()) {
                throw std::runtime_error("No se pudo abrir el archivo JSON: " + path.string());
            }
            try {
                return Json::parse(file);
            } catch (const Json::parse_error& err) {
                throw std::runtime_error(
                    "Error de sintaxis JSON en " + path.string() + ": " + err.what()
                );
            }
        }

        const Json& require_object(
            const Json& parent,
            const char* key,
            const std::string& context
        ) {
            const std::string key_str(key);
            if (!parent.contains(key_str) || !parent.at(key_str).is_object()) {
                throw std::runtime_error(context + ": falta objeto requerido '" + key_str + "'");
            }
            return parent.at(key_str);
        }

        const Json& require_array(
            const Json& parent,
            const char* key,
            const std::string& context
        ) {
            const std::string key_str(key);
            if (!parent.contains(key_str) || !parent.at(key_str).is_array()) {
                throw std::runtime_error(context + ": falta arreglo requerido '" + key_str + "'");
            }
            return parent.at(key_str);
        }

        std::string require_string(
            const Json& parent,
            const std::string& key,
            const std::string& context
        ) {
            if (!parent.contains(key) || !parent.at(key).is_string()) {
                throw std::runtime_error(context + ": falta texto requerido '" + key + "'");
            }
            return parent.at(key).get<std::string>();
        }

        std::string optional_string(
            const Json& parent,
            const std::string& key,
            const std::string& default_value,
            const std::string& context
        ) {
            if (!parent.contains(key)) {
                return default_value;
            }
            if (!parent.at(key).is_string()) {
                throw std::runtime_error(context + ": el campo opcional '" + key + "' debe ser texto");
            }
            return parent.at(key).get<std::string>();
        }

        double require_double(
            const Json& parent,
            const std::string& key,
            const std::string& context
        ) {
            if (!parent.contains(key) || !parent.at(key).is_number()) {
                throw std::runtime_error(context + ": falta numero requerido '" + key + "'");
            }
            const double value = parent.at(key).get<double>();
            if (!std::isfinite(value)) {
                throw std::runtime_error(context + ": valor no finito en '" + key + "'");
            }
            return value;
        }

        double optional_double(
            const Json& parent,
            const std::string& key,
            double default_value,
            const std::string& context
        ) {
            if (!parent.contains(key)) {
                return default_value;
            }
            if (!parent.at(key).is_number()) {
                throw std::runtime_error(context + ": el campo opcional '" + key + "' debe ser numerico");
            }
            const double value = parent.at(key).get<double>();
            if (!std::isfinite(value)) {
                throw std::runtime_error(context + ": valor no finito en '" + key + "'");
            }
            return value;
        }

        bool require_bool(
            const Json& parent,
            const std::string& key,
            const std::string& context
        ) {
            if (!parent.contains(key) || !parent.at(key).is_boolean()) {
                throw std::runtime_error(context + ": falta booleano requerido '" + key + "'");
            }
            return parent.at(key).get<bool>();
        }

        SegmentType parse_segment_type(const std::string& raw, const std::string& context) {
            if (raw == "straight") {
                return SegmentType::Straight;
            }
            if (raw == "left_corner") {
                return SegmentType::LeftCorner;
            }
            if (raw == "right_corner") {
                return SegmentType::RightCorner;
            }
            throw std::runtime_error(
                context + ": tipo de segmento invalido '" + raw +
                "' (usa straight, left_corner o right_corner)"
            );
        }

        DriveLayout parse_drive_layout(const std::string& raw, const std::string& context) {
            if (raw == "rwd") {
                return DriveLayout::Rwd;
            }
            if (raw == "fwd") {
                return DriveLayout::Fwd;
            }
            if (raw == "awd") {
                return DriveLayout::Awd;
            }
            throw std::runtime_error(context + ":drive_layout invalido'" + raw + "' (usa rwd, fwd o awd)");
        }

        std::string drive_layout_to_string(DriveLayout layout) {
            if (layout == DriveLayout::Fwd) {
                return "fwd";
            }
            if (layout == DriveLayout::Awd) {
                return "awd";
            }
            return "rwd";
        }

        void ensure_parent_dir(const std::filesystem::path& path) {
            if (!path.parent_path().empty()) {
                std::filesystem::create_directories(path.parent_path());
            }
        }

        TireModelType parse_tire_model(const std::string& raw, const std::string& context) {
            if (raw == "linear_load_sensitive") {
                return TireModelType::LinearLoadSensitive;
            }
            if (raw == "pacejka_combined") {
                return TireModelType::PacejkaCombined;
            }
            throw std::runtime_error(
                context + ": model de neumatico invalido '" + raw +
                "' (usa linear_load_sensitive o pacejka_combined)"
            );
        }

         std::string tire_model_to_string(TireModelType model) {
            if (model == TireModelType::PacejkaCombined) {
                return "pacejka_combined";
            }
            return "linear_load_sensitive";
        }

        void apply_pacejka_overrides(
            const Json& obj,
            PacejkaAxleConfig& cfg,
            const std::string& context
        ) {
            cfg.mu_lat = optional_double(obj, "mu_lat", cfg.mu_lat, context);
            cfg.mu_long_accel = optional_double(obj, "mu_long_accel", cfg.mu_long_accel, context);
            cfg.mu_long_brake = optional_double(obj, "mu_long_brake", cfg.mu_long_brake, context);
            cfg.load_sensitivity = optional_double(obj, "load_sensitivity", cfg.load_sensitivity, context);
            cfg.reference_load_N = optional_double(obj, "reference_load_N", cfg.reference_load_N, context);
            cfg.B_lat = optional_double(obj, "B_lat", cfg.B_lat, context);
            cfg.C_lat = optional_double(obj, "C_lat", cfg.C_lat, context);
            cfg.E_lat = optional_double(obj, "E_lat", cfg.E_lat, context);
            cfg.B_long = optional_double(obj, "B_long", cfg.B_long, context);
            cfg.C_long = optional_double(obj, "C_long", cfg.C_long, context);
            cfg.E_long = optional_double(obj, "E_long", cfg.E_long, context);
        }

        void validate_vehicle(const VehicleConfig& v, const std::string& context) {
            if (v.schema_version != "1.0") {
                throw std::runtime_error(context + ": schema_version no soportada: " + v.schema_version);
            }
            if (v.name.empty()) {
                throw std::runtime_error(context + ": name no puede estar vacio");
            }
            if (v.mass_kg <= 0.0 || v.wheelbase_m <= 0.0 || v.cg_height_m <= 0.0) {
                throw std::runtime_error(context + ": mass_kg, wheelbase_m y cg_height_m deben ser mayores que 0");
            }
            if (v.front_weight_dist <= 0.0 || v.front_weight_dist >= 1.0) {
                throw std::runtime_error(context + ": front_weight_dist debe estar entre 0 y 1");
            }
            if (v.track_front_m <= 0.0 || v.track_rear_m <= 0.0) {
                throw std::runtime_error(context + ": track_front_m y track_rear_m deben ser mayores que 0");
            }
            if (v.lltd_front <= 0.0 || v.lltd_front >= 1.0) {
                throw std::runtime_error(context + ": lltd_front debe estar entre 0 y 1");
            }
            if (v.brake_bias_front <= 0.0 || v.brake_bias_front >= 1.0) {
                throw std::runtime_error(context + ": brake_bias_front debe estar entre 0 y 1");
            }
            if (v.frontal_area_m2 < 0.0 || v.cl < 0.0 || v.cd < 0.0) {
                throw std::runtime_error(context + ": parametros aero frontal_area_m2, cl y cd deben ser >= 0");
            }
            if (v.aero_balance_front < 0.0 || v.aero_balance_front > 1.0) {
                throw std::runtime_error(context + ": aero_balance_front debe estar entre 0 y 1");
            }
            if (v.ride_height_front_static_m < 0.0 || v.ride_height_rear_static_m < 0.0 || v.min_ride_height_m < 0.0) {
                throw std::runtime_error(context + ": alturas de suspension deben ser >= 0");
            }
            if (v.heave_stiffness_front_Npm < 0.0 || v.heave_stiffness_rear_Npm < 0.0) {
                throw std::runtime_error(context + ": rigideces de suspension deben ser >= 0");
            }
            if (v.heave_stiffness_front_Npm > 0.0 && v.ride_height_front_static_m < v.min_ride_height_m) {
                throw std::runtime_error(context + ": ride_height_front_static_m debe ser >= min_ride_height_m");
            }
            if (v.heave_stiffness_rear_Npm > 0.0 && v.ride_height_rear_static_m < v.min_ride_height_m) {
                throw std::runtime_error(context + ": ride_height_rear_static_m debe ser >= min_ride_height_m");
            }
            if (v.cl_min < 0.0 || v.cl_min > v.cl_max || v.cl < v.cl_min || v.cl > v.cl_max) {
                throw std::runtime_error(context + ": limites [cl_min, cl_max] invalidos o cl fuera de rango");
            }
            if (v.cd_min < 0.0 || v.cd_min > v.cd_max || v.cd < v.cd_min || v.cd > v.cd_max) {
                throw std::runtime_error(context + ": limites [cd_min, cd_max] invalidos o cd fuera de rango");
            }
            if (v.aero_balance_front_min < 0.0 || v.aero_balance_front_max > 1.0 ||
                v.aero_balance_front_min > v.aero_balance_front_max ||
                v.aero_balance_front < v.aero_balance_front_min ||
                v.aero_balance_front > v.aero_balance_front_max) {
                throw std::runtime_error(context + ": limites de aero_balance_front invalidos o fuera de rango");
            }
            if (v.mu_lat <= 0.0 || v.mu_long_accel <= 0.0 || v.mu_long_brake <= 0.0) {
                throw std::runtime_error(context + ": coeficientes mu de neumatico deben ser mayores que 0");
            }
            if (v.load_sensitivity < 0.0) {
                throw std::runtime_error(context + ": load_sensitivity debe ser >= 0");
            }
            if (v.tire_model == TireModelType::PacejkaCombined) {
                validate_pacejka_axle_config(v.pacejka_front, context + " [tires.pacejka.front]");
                validate_pacejka_axle_config(v.pacejka_rear, context + " [tires.pacejka.rear]");
            }
            if (v.max_power_W <= 0.0 || v.max_speed_mps <= 0.0) {
                throw std::runtime_error(context + ": max_power_W y max_speed_mps deben ser mayores que 0");
            }
            if (v.drivetrain_efficiency <= 0.0 || v.drivetrain_efficiency > 1.0) {
                throw std::runtime_error(context + ": drivetrain_efficiency debe estar en (0, 1]");
            }
            if (v.rolling_resistance_coeff < 0.0) {
                throw std::runtime_error(context + ": rolling_resistance_coeff debe ser >= 0");
            }
        }

        void validate_track(const TrackConfig& t, const std::string& context) {
            if (t.schema_version != "1.0") {
                throw std::runtime_error(context + ": schema_version no soportada: " + t.schema_version);
            }
            if (t.name.empty()) {
                throw std::runtime_error(context + ": name no puede estar vacio");
            }
            if (t.air_density_kgpm3 <= 0.0) {
                throw std::runtime_error(context + ": air_density_kgpm3 debe ser mayor que 0");
            }
            if (t.segments.empty()) {
                throw std::runtime_error(context + ": segments no puede estar vacio");
            }
        }

    } 

    VehicleConfig load_vehicle_json(const std::filesystem::path& path) {
        const Json j = read_json_file(path);
        const std::string context = path.string();

        if (!j.is_object()) {
            throw std::runtime_error(context + ": la raiz del JSON debe ser un objeto");
        }

        const Json& aero = require_object(j, "aero", context);
        const Json& tires = require_object(j, "tires", context);
        const Json& powertrain = require_object(j, "powertrain", context);

        VehicleConfig v{};
        v.schema_version = require_string(j, "schema_version", context);
        v.name = require_string(j, "name", context);
        v.mass_kg = require_double(j, "mass_kg", context);
        v.wheelbase_m = require_double(j, "wheelbase_m", context);
        v.cg_height_m = require_double(j, "cg_height_m", context);
        v.front_weight_dist = require_double(j, "front_weight_dist", context);
        v.track_front_m = require_double(j, "track_front_m", context);
        v.track_rear_m = require_double(j, "track_rear_m", context);

        v.lltd_front = v.front_weight_dist;
        v.brake_bias_front = 0.66;
        if (j.contains("chassis")) {
            if (!j.at("chassis").is_object()) {
                throw std::runtime_error(context + ": el campo opcional 'chassis' debe ser un objeto");
            }
            const Json& chassis = j.at("chassis");
            const std::string chassis_ctx = context + "[chassis]";
            v.lltd_front = optional_double(chassis, "lltd_front", v.front_weight_dist, chassis_ctx);
            v.brake_bias_front = optional_double(chassis, "brake_bias_front", 0.66, chassis_ctx);
        }

        if (j.contains("suspension")) {
            if (!j.at("suspension").is_object()) {
                throw std::runtime_error(context + ": el campo opcional 'suspension' debe ser un objeto");
            }
            const Json& susp = j.at("suspension");
            const std::string susp_ctx = context + " [suspension]";
            v.ride_height_front_static_m = optional_double(susp, "ride_height_front_static_m", 0.0, susp_ctx);
            v.ride_height_rear_static_m = optional_double(susp, "ride_height_rear_static_m", 0.0, susp_ctx);
            v.min_ride_height_m = optional_double(susp, "min_ride_height_m", 0.0, susp_ctx);
            v.heave_stiffness_front_Npm = optional_double(susp, "heave_stiffness_front_Npm", 0.0, susp_ctx);
            v.heave_stiffness_rear_Npm = optional_double(susp, "heave_stiffness_rear_Npm", 0.0, susp_ctx);
        }

        const std::string aero_ctx = context + " [aero]";
        v.frontal_area_m2 = require_double(aero, "frontal_area_m2", aero_ctx);
        v.cl = require_double(aero, "cl", aero_ctx);
        v.cd = require_double(aero, "cd", aero_ctx);
        v.aero_balance_front = require_double(aero, "aero_balance_front", aero_ctx);
        v.dcl_dh_front_1pm = optional_double(aero, "dcl_dh_front_1pm", 0.0, aero_ctx);
        v.dcl_dh_rear_1pm = optional_double(aero, "dcl_dh_rear_1pm", 0.0, aero_ctx);
        v.dcl_dpitch_1pdeg = optional_double(aero, "dcl_dpitch_1pdeg", 0.0, aero_ctx);
        v.dcd_dh_front_1pm = optional_double(aero, "dcd_dh_front_1pm", 0.0, aero_ctx);
        v.dcd_dh_rear_1pm = optional_double(aero, "dcd_dh_rear_1pm", 0.0, aero_ctx);
        v.dcd_dpitch_1pdeg = optional_double(aero, "dcd_dpitch_1pdeg", 0.0, aero_ctx);
        v.dbal_dh_front_1pm = optional_double(aero, "dbal_dh_front_1pm", 0.0, aero_ctx);
        v.dbal_dh_rear_1pm = optional_double(aero, "dbal_dh_rear_1pm", 0.0, aero_ctx);
        v.dbal_dpitch_1pdeg = optional_double(aero, "dbal_dpitch_1pdeg", 0.0, aero_ctx);
        v.cl_min = optional_double(aero, "cl_min", 0.0, aero_ctx);
        v.cl_max = optional_double(aero, "cl_max", std::max(10.0, v.cl), aero_ctx);
        v.cd_min = optional_double(aero, "cd_min", 0.0, aero_ctx);
        v.cd_max = optional_double(aero, "cd_max", std::max(10.0, v.cd), aero_ctx);
        v.aero_balance_front_min = optional_double(aero, "aero_balance_front_min", 0.0, aero_ctx);
        v.aero_balance_front_max = optional_double(aero, "aero_balance_front_max", 1.0, aero_ctx);

        const std::string tires_ctx = context + "[tires]";
        v.tire_model = parse_tire_model(
            optional_string(tires, "model", "linear_load_sensitive", tires_ctx),
            tires_ctx
        );
        v.mu_lat = require_double(tires, "mu_lat", tires_ctx);
        v.mu_long_accel = require_double(tires, "mu_long_accel", tires_ctx);
        v.mu_long_brake = require_double(tires, "mu_long_brake", tires_ctx);
        v.load_sensitivity = optional_double(tires, "load_sensitivity", 0.00015, tires_ctx);

        const double fallback_fz_ref = 0.25 * v.mass_kg * kGravityMps2;
        PacejkaAxleConfig base_pacejka{};
        base_pacejka.mu_lat = v.mu_lat;
        base_pacejka.mu_long_accel = v.mu_long_accel;
        base_pacejka.mu_long_brake = v.mu_long_brake;
        base_pacejka.load_sensitivity = v.load_sensitivity;
        base_pacejka.reference_load_N = fallback_fz_ref;

        v.pacejka_front = base_pacejka;
        v.pacejka_rear = base_pacejka;

        if (tires.contains("pacejka")) {
            if (!tires.at("pacejka").is_object()) {
                throw std::runtime_error(tires_ctx + ": el campo opcional 'pacejka' debe ser un objeto");
            }

            const Json& p_json = tires.at("pacejka");
            const std::string p_ctx = tires_ctx + "[pacejka]";
            apply_pacejka_overrides(p_json, base_pacejka, p_ctx);
            v.pacejka_front = base_pacejka;
            v.pacejka_rear = base_pacejka;

            if (p_json.contains("front")) {
                if (!p_json.at("front").is_object()) {
                    throw std::runtime_error(p_ctx + ": el campo opcional 'front' debe ser un objeto");
                }
                apply_pacejka_overrides(p_json.at("front"), v.pacejka_front, p_ctx + "[front]");
            }
            if (p_json.contains("rear")) {
                if (!p_json.at("rear").is_object()) {
                    throw std::runtime_error(p_ctx + ": el campo opcional 'rear' debe ser un objeto");
                }
                apply_pacejka_overrides(p_json.at("rear"), v.pacejka_rear, p_ctx + "[rear]");
            }
        }

        const std::string pt_ctx = context + "[powertrain]";
        v.max_power_W = require_double(powertrain, "max_power_W", pt_ctx);
        v.drivetrain_efficiency = require_double(powertrain, "drivetrain_efficiency", pt_ctx);
        v.max_speed_mps = require_double(powertrain, "max_speed_mps", pt_ctx);
        v.rolling_resistance_coeff = require_double(powertrain, "rolling_resistance_coeff", pt_ctx);
        v.drive_layout = parse_drive_layout(optional_string(powertrain, "drive_layout", "rwd", pt_ctx), pt_ctx);

        validate_vehicle(v, context);
        return v;
    }

    TrackConfig load_track_json(const std::filesystem::path& path) {
        const Json j = read_json_file(path);
        const std::string context = path.string();

        if (!j.is_object()) {
            throw std::runtime_error(context + ": la raiz del JSON debe ser un objeto");
        }

        TrackConfig t{};
        t.schema_version = require_string(j, "schema_version", context);
        t.name = require_string(j, "name", context);
        t.closed_loop = require_bool(j, "closed_loop", context);
        t.air_density_kgpm3 = require_double(j, "air_density_kgpm3", context);

        const Json& segments_json = require_array(j, "segments", context);
        t.segments.reserve(segments_json.size());

        for (std::size_t i = 0; i < segments_json.size(); ++i) {
            const std::string seg_ctx = context + " [segments[" + std::to_string(i) + "]]";
            const Json& item = segments_json.at(i);
            if (!item.is_object()) {
                throw std::runtime_error(seg_ctx + ": cada segmento debe ser un objeto");
            }

            TrackSegment seg{};
            seg.name = require_string(item, "name", seg_ctx);
            seg.type = parse_segment_type(require_string(item, "type", seg_ctx), seg_ctx);
            seg.length_m = require_double(item, "length_m", seg_ctx);
            seg.radius_m = require_double(item, "radius_m", seg_ctx);
            seg.grip_scale = require_double(item, "grip_scale", seg_ctx);

            if (seg.length_m <= 0.0) {
                throw std::runtime_error(seg_ctx + ": length_m debe ser mayor que 0");
            }
            if (seg.grip_scale <= 0.0) {
                throw std::runtime_error(seg_ctx + ": grip_scale debe ser mayor que 0");
            }
            if (seg.type == SegmentType::Straight && std::abs(seg.radius_m) > 1e-12) {
                throw std::runtime_error(seg_ctx + ": un segmento straight debe tener radius_m igual a 0");
            }
            if (seg.type != SegmentType::Straight && seg.radius_m <= 0.0) {
                throw std::runtime_error(seg_ctx + ": una curva debe tener radius_m mayor que 0");
            }

            t.segments.push_back(seg);
        }

        validate_track(t, context);
        return t;
    }

    TrackGeometry discretize_track(const TrackConfig& track, double target_ds_m) {
        if (!std::isfinite(target_ds_m) || target_ds_m <= 0.0) {
            throw std::runtime_error("El paso de discretizacion target_ds_m debe ser mayor que 0");
        }

        TrackGeometry geom{};
        double s = 0.0;
        double x = 0.0;
        double y = 0.0;
        double heading = 0.0;

        for (std::size_t seg_idx = 0; seg_idx < track.segments.size(); ++seg_idx) {
            const TrackSegment& seg = track.segments.at(seg_idx);
            const std::size_t steps = std::max<std::size_t>(
                1,
                static_cast<std::size_t>(std::ceil(seg.length_m / target_ds_m))
            );
            const double ds = seg.length_m / static_cast<double>(steps);

            double curvature = 0.0;
            if (seg.type == SegmentType::LeftCorner) {
                curvature = 1.0 / seg.radius_m;
            } else if (seg.type == SegmentType::RightCorner) {
                curvature = -1.0 / seg.radius_m;
            }

            for (std::size_t step = 0; step < steps; ++step) {
                TrackPoint pt{};
                pt.index = geom.points.size();
                pt.segment_index = seg_idx;
                pt.s_m = s;
                pt.ds_m = ds;
                pt.curvature_1pm = curvature;
                pt.x_m = x;
                pt.y_m = y;
                pt.heading_rad = heading;
                pt.grip_scale = seg.grip_scale;
                geom.points.push_back(pt);

                if (std::abs(curvature) < 1e-12) {
                    x += ds * std::cos(heading);
                    y += ds * std::sin(heading);
                } else {
                    const double dtheta = curvature * ds;
                    const double signed_radius = 1.0 / curvature;
                    x += signed_radius * (std::sin(heading + dtheta) - std::sin(heading));
                    y -= signed_radius * (std::cos(heading + dtheta) - std::cos(heading));
                    heading += dtheta;
                }
                s += ds;
            }
        }

        geom.total_length_m = s;
        geom.end_x_m = x;
        geom.end_y_m = y;
        geom.end_heading_rad = heading;
        geom.closure_error_m = std::hypot(x, y);
        return geom;
    }

    void write_track_csv(
        const std::filesystem::path& path,
        const TrackGeometry& geometry
    ) {
        ensure_parent_dir(path);
        std::ofstream out(path);
        if (!out.is_open()) {
            throw std::runtime_error("No se pudo crear el archivo CSV: " + path.string());
        }

        out << "index,segment_index,s_m,ds_m,curvature_1pm,x_m,y_m,heading_rad,grip_scale\n";
        out << std::fixed << std::setprecision(6);

        for (const TrackPoint& pt : geometry.points) {
            out << pt.index << ','
                << pt.segment_index << ','
                << pt.s_m << ','
                << pt.ds_m << ','
                << pt.curvature_1pm << ','
                << pt.x_m << ','
                << pt.y_m << ','
                << pt.heading_rad << ','
                << pt.grip_scale << '\n';
        }

        out.flush();
        if (!out.good()) {
            throw std::runtime_error("Error al escribir el archivo CSV: " + path.string());
        }
    }

    void write_telemetry_csv(
        const std::filesystem::path& path,
        const SimulationResult& result
    ) {
        ensure_parent_dir(path);
        std::ofstream out(path);
        if (!out.is_open()) {
            throw std::runtime_error("No se pudo crear el archivo CSV de telemetria: " + path.string());
        }

        out << "index,segment_index,s_m,ds_m,time_s,dt_s,x_m,y_m,heading_rad,"
            << "curvature_1pm,grip_scale,v_apex_mps,v_fwd_mps,v_bwd_mps,v_mps,v_kph,"
            << "ax_mps2,ay_mps2,g_long,g_lat,g_total,downforce_N,drag_N,normal_load_N,"
            << "fx_tire_N,fz_fl_N,fz_fr_N,fz_rl_N,fz_rr_N,dfz_long_N,dfz_lat_front_N,"
            << "dfz_lat_rear_N,rho_y_front,rho_y_rear,wheel_lift,ride_height_front_m,"
            << "ride_height_rear_m,pitch_deg,cl_eff,cd_eff,aero_balance_front_eff,"
            << "aero_iterations,aero_converged,alpha_front_deg,alpha_rear_deg,"
            << "kappa_front,kappa_rear,understeer_angle_deg,tire_saturated,"
            << "throttle,brake,phase\n";
        out << std::fixed << std::setprecision(6);

        for (const TelemetrySample& s : result.samples) {
            out << s.index << ','
                << s.segment_index << ','
                << s.s_m << ','
                << s.ds_m << ','
                << s.time_s << ','
                << s.dt_s << ','
                << s.x_m << ','
                << s.y_m << ','
                << s.heading_rad << ','
                << s.curvature_1pm << ','
                << s.grip_scale << ','
                << s.v_apex_mps << ','
                << s.v_fwd_mps << ','
                << s.v_bwd_mps << ','
                << s.v_mps << ','
                << s.v_kph << ','
                << s.ax_mps2 << ','
                << s.ay_mps2 << ','
                << s.g_long << ','
                << s.g_lat << ','
                << s.g_total << ','
                << s.downforce_N << ','
                << s.drag_N << ','
                << s.normal_load_N << ','
                << s.fx_tire_N << ','
                << s.fz_fl_N << ','
                << s.fz_fr_N << ','
                << s.fz_rl_N << ','
                << s.fz_rr_N << ','
                << s.dfz_long_N << ','
                << s.dfz_lat_front_N << ','
                << s.dfz_lat_rear_N << ','
                << s.rho_y_front << ','
                << s.rho_y_rear << ','
                << (s.wheel_lift ? 1 : 0) << ','
                << s.ride_height_front_m << ','
                << s.ride_height_rear_m << ','
                << s.pitch_deg << ','
                << s.cl_eff << ','
                << s.cd_eff << ','
                << s.aero_balance_front_eff << ','
                << s.aero_iterations << ','
                << (s.aero_converged ? 1 : 0) << ','
                << s.alpha_front_deg << ','
                << s.alpha_rear_deg << ','
                << s.kappa_front << ','
                << s.kappa_rear << ','
                << s.understeer_angle_deg << ','
                << (s.tire_saturated ? 1 : 0) << ','
                << s.throttle << ','
                << s.brake << ','
                << s.phase << '\n';
        }

        out.flush();
        if (!out.good()) {
            throw std::runtime_error("Error al escribir el archivo CSV de telemetria: " + path.string());
        }
    }

    void write_summary_json(
        const std::filesystem::path& path,
        const VehicleConfig& vehicle,
        const TrackConfig& track,
        const TrackGeometry& geometry,
        const SimulationResult& result,
        double target_ds_m
    ) {
        ensure_parent_dir(path);
        std::ofstream out(path);
        if (!out.is_open()) {
            throw std::runtime_error("No se pudo crear el archivo JSON de salida: " + path.string());
        }

        const SimulationSummary& sim = result.summary;
        OrderedJson summary = {
            {"schema_version", "1.0"},
            {"stage", sim.solver_model},
            {"vehicle", {
                {"name", vehicle.name},
                {"mass_kg", vehicle.mass_kg},
                {"max_power_W", vehicle.max_power_W},
                {"drive_layout", drive_layout_to_string(vehicle.drive_layout)},
                {"lltd_front", vehicle.lltd_front},
                {"brake_bias_front", vehicle.brake_bias_front},
                {"mu_lat", vehicle.mu_lat},
                {"mu_long_accel", vehicle.mu_long_accel},
                {"mu_long_brake", vehicle.mu_long_brake},
                {"load_sensitivity", vehicle.load_sensitivity},
                {"tire_model", tire_model_to_string(vehicle.tire_model)}
            }},
            {"track", {
                {"name", track.name},
                {"closed_loop", track.closed_loop},
                {"air_density_kgpm3", track.air_density_kgpm3},
                {"segment_count", track.segments.size()},
                {"total_length_m", geometry.total_length_m}
            }},
            {"discretization", {
                {"target_ds_m", target_ds_m},
                {"point_count", geometry.points.size()},
                {"end_x_m", geometry.end_x_m},
                {"end_y_m", geometry.end_y_m},
                {"end_heading_rad", geometry.end_heading_rad},
                {"closure_error_m", geometry.closure_error_m}
            }},
            {"simulation", {
                {"solver_model", sim.solver_model},
                {"lap_time_s", sim.lap_time_s},
                {"avg_speed_mps", sim.avg_speed_mps},
                {"avg_speed_kph", sim.avg_speed_kph},
                {"max_speed_mps", sim.max_speed_mps},
                {"max_speed_kph", sim.max_speed_kph},
                {"min_speed_mps", sim.min_speed_mps},
                {"min_speed_kph", sim.min_speed_kph},
                {"peak_lat_g", sim.peak_lat_g},
                {"peak_accel_g", sim.peak_accel_g},
                {"peak_brake_g", sim.peak_brake_g},
                {"min_wheel_load_N", sim.min_wheel_load_N},
                {"max_wheel_load_N", sim.max_wheel_load_N},
                {"wheel_lift_events", sim.wheel_lift_events},
                {"max_aero_iterations", sim.max_aero_iterations},
                {"aero_non_converged_events", sim.aero_non_converged_events},
                {"max_abs_alpha_front_deg", sim.max_abs_alpha_front_deg},
                {"max_abs_alpha_rear_deg", sim.max_abs_alpha_rear_deg},
                {"max_abs_kappa", sim.max_abs_kappa},
                {"tire_saturated_events", sim.tire_saturated_events},
                {"accel_fraction", sim.accel_fraction},
                {"braking_fraction", sim.braking_fraction},
                {"corner_limit_fraction", sim.corner_limit_fraction},
                {"understeer_limit_fraction", sim.understeer_limit_fraction},
                {"oversteer_limit_fraction", sim.oversteer_limit_fraction},
                {"top_speed_fraction", sim.top_speed_fraction}
            }}
        };

        out << summary.dump(2) << '\n';
        out.flush();
        if (!out.good()) {
            throw std::runtime_error("Error al escribir el archivo JSON de salida: " + path.string());
        }
    }

} 