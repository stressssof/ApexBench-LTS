#include "apexbench/json_io.hpp"

#include <nlohmann/json.hpp>

#include <fstream>
#include <iomanip>
#include <ios>
#include <stdexcept>
#include <string>

namespace apexbench {
namespace {

using json = nlohmann::json;

json read_json_file(const std::filesystem::path& path) {
    std::ifstream in(path);
    if (!in.is_open()) {
        throw std::runtime_error("No se pudo abrir el archivo JSON: " + path.string());
    }
    json data;
    in >> data;
    return data;
}

void ensure_parent_dir(const std::filesystem::path& path) {
    const std::filesystem::path parent = path.parent_path();
    if (!parent.empty()) {
        std::filesystem::create_directories(parent);
    }
}

SegmentType parse_segment_type(const std::string& raw) {
    if (raw == "straight") {
        return SegmentType::Straight;
    }
    if (raw == "left") {
        return SegmentType::Left;
    }
    if (raw == "right") {
        return SegmentType::Right;
    }
    throw std::runtime_error("Tipo de segmento desconocido en pista: " + raw);
}

} // namespace

VehicleParams load_vehicle_json(const std::filesystem::path& path) {
    const json data = read_json_file(path);

    VehicleParams v;
    v.schema_version = data.at("schema_version").get<std::string>();
    v.id = data.at("id").get<std::string>();
    v.name = data.at("name").get<std::string>();
    v.mass_kg = data.at("mass_kg").get<double>();
    v.weight_distribution_front = data.at("weight_distribution_front").get<double>();
    v.cg_height_m = data.at("cg_height_m").get<double>();
    v.wheelbase_m = data.at("wheelbase_m").get<double>();
    v.track_front_m = data.at("track_front_m").get<double>();
    v.track_rear_m = data.at("track_rear_m").get<double>();

    const json& pt = data.at("powertrain");
    v.powertrain.max_power_w = pt.at("max_power_w").get<double>();
    v.powertrain.drivetrain_efficiency = pt.at("drivetrain_efficiency").get<double>();
    v.powertrain.max_speed_mps = pt.at("max_speed_mps").get<double>();

    const json& br = data.at("brakes");
    v.brakes.max_decel_g = br.at("max_decel_g").get<double>();

    const json& ar = data.at("aero");
    v.aero.frontal_area_m2 = ar.at("frontal_area_m2").get<double>();
    v.aero.drag_coeff = ar.at("drag_coeff").get<double>();
    v.aero.downforce_coeff = ar.at("downforce_coeff").get<double>();
    v.aero.air_density_kg_m3 = ar.at("air_density_kg_m3").get<double>();

    const json& tr = data.at("tires");
    v.tires.mu_longitudinal = tr.at("mu_longitudinal").get<double>();
    v.tires.mu_lateral = tr.at("mu_lateral").get<double>();

    if (v.mass_kg <= 0.0) {
        throw std::invalid_argument("mass_kg debe ser mayor que 0.");
    }
    if (v.powertrain.max_speed_mps <= 0.0) {
        throw std::invalid_argument("max_speed_mps debe ser mayor que 0.");
    }
    if (v.tires.mu_longitudinal <= 0.0 || v.tires.mu_lateral <= 0.0) {
        throw std::invalid_argument("Los coeficientes mu de neumaticos deben ser mayores que 0.");
    }

    return v;
}

Track load_track_json(const std::filesystem::path& path) {
    const json data = read_json_file(path);

    Track track;
    track.schema_version = data.at("schema_version").get<std::string>();
    track.id = data.at("id").get<std::string>();
    track.name = data.at("name").get<std::string>();
    track.closed_loop = data.at("closed_loop").get<bool>();

    const json& segs = data.at("segments");
    if (!segs.is_array() || segs.empty()) {
        throw std::invalid_argument("El campo 'segments' debe ser un arreglo no vacio.");
    }

    track.segments.reserve(segs.size());
    for (const json& item : segs) {
        TrackSegment seg;
        seg.type = parse_segment_type(item.at("type").get<std::string>());
        seg.length_m = item.at("length_m").get<double>();
        seg.radius_m = item.at("radius_m").get<double>();

        if (seg.length_m <= 0.0) {
            throw std::invalid_argument("Cada segmento requiere length_m mayor que 0.");
        }
        if (seg.type == SegmentType::Straight) {
            seg.radius_m = 0.0;
        } else if (seg.radius_m <= 0.0) {
            throw std::invalid_argument("Los segmentos de curva requieren radius_m mayor que 0.");
        }

        track.segments.push_back(seg);
    }

    return track;
}

void export_result_csv(
    const SimulationResult& result,
    const std::filesystem::path& path
) {
    ensure_parent_dir(path);

    std::ofstream out(path);
    if (!out.is_open()) {
        throw std::runtime_error("No se pudo escribir el archivo CSV: " + path.string());
    }

    out << "distance_m,segment_index,radius_m,curvature_inv_m,"
           "speed_mps,accel_long_mps2,accel_lat_mps2,time_s\n";
    out << std::fixed << std::setprecision(6);

    for (const TelemetryPoint& s : result.samples) {
        out << s.distance_m << ','
            << s.segment_index << ','
            << s.radius_m << ','
            << s.curvature_inv_m << ','
            << s.speed_mps << ','
            << s.accel_long_mps2 << ','
            << s.accel_lat_mps2 << ','
            << s.time_s << '\n';
    }

    if (!out.good()) {
        throw std::runtime_error("Error durante la escritura del archivo CSV: " + path.string());
    }
}

void export_result_json(
    const SimulationResult& result,
    const std::filesystem::path& path
) {
    ensure_parent_dir(path);

    json samples = json::array();
    for (const TelemetryPoint& s : result.samples) {
        samples.push_back({
            {"distance_m", s.distance_m},
            {"segment_index", s.segment_index},
            {"radius_m", s.radius_m},
            {"curvature_inv_m", s.curvature_inv_m},
            {"speed_mps", s.speed_mps},
            {"accel_long_mps2", s.accel_long_mps2},
            {"accel_lat_mps2", s.accel_lat_mps2},
            {"time_s", s.time_s}
        });
    }

    const json root = {
        {"vehicle_id", result.vehicle_id},
        {"track_id", result.track_id},
        {"total_distance_m", result.total_distance_m},
        {"lap_time_s", result.lap_time_s},
        {"samples", samples}
    };

    std::ofstream out(path);
    if (!out.is_open()) {
        throw std::runtime_error("No se pudo escribir el archivo JSON: " + path.string());
    }

    out << root.dump(2) << '\n';

    if (!out.good()) {
        throw std::runtime_error("Error durante la escritura del archivo JSON: " + path.string());
    }
}

} // namespace apexbench