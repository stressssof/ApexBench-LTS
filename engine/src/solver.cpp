#include "apexbench/solver.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <vector>

namespace apexbench {
namespace {

double signed_curvature(const TrackSegment& segment) {
    switch (segment.type) {
        case SegmentType::Straight:
            return 0.0;
        case SegmentType::Left:
            if (segment.radius_m <= 0.0) {
                throw std::invalid_argument("Radio invalido en curva izquierda.");
            }
            return 1.0 / segment.radius_m;
        case SegmentType::Right:
            if (segment.radius_m <= 0.0) {
                throw std::invalid_argument("Radio invalido en curva derecha.");
            }
            return -1.0 / segment.radius_m;
    }
    throw std::invalid_argument("Tipo de segmento no valido.");
}

} // namespace

double compute_track_length(const Track& track) {
    double total = 0.0;
    for (const TrackSegment& seg : track.segments) {
        total += seg.length_m;
    }
    return total;
}

std::vector<TelemetryPoint> discretize_track(
    const Track& track,
    double step_m
) {
    if (step_m <= 0.0) {
        throw std::invalid_argument("step_m debe ser mayor que 0.");
    }
    if (track.segments.empty()) {
        throw std::invalid_argument("La pista no contiene segmentos.");
    }

    std::vector<TelemetryPoint> points;
    double cumulative_s = 0.0;

    for (std::size_t idx = 0; idx < track.segments.size(); ++idx) {
        const TrackSegment& seg = track.segments[idx];
        const double kappa = signed_curvature(seg);
        const int num_steps = std::max(1, static_cast<int>(std::ceil(seg.length_m / step_m)));
        const double ds = seg.length_m / static_cast<double>(num_steps);

        for (int k = 0; k < num_steps; ++k) {
            TelemetryPoint p;
            p.distance_m = cumulative_s + (static_cast<double>(k) * ds);
            p.segment_index = idx;
            p.radius_m = seg.radius_m;
            p.curvature_inv_m = kappa;
            points.push_back(p);
        }

        cumulative_s += seg.length_m;
    }

    const TrackSegment& last = track.segments.back();
    TelemetryPoint end_point;
    end_point.distance_m = cumulative_s;
    end_point.segment_index = track.segments.size() - 1;
    end_point.radius_m = last.radius_m;
    end_point.curvature_inv_m = signed_curvature(last);
    points.push_back(end_point);

    return points;
}

SimulationResult run_baseline_check(
    const VehicleParams& vehicle,
    const Track& track,
    const SimulationConfig& config
) {
    if (config.step_m <= 0.0) {
        throw std::invalid_argument("SimulationConfig.step_m debe ser mayor que 0.");
    }
    if (config.gravity_mps2 <= 0.0) {
        throw std::invalid_argument("SimulationConfig.gravity_mps2 debe ser mayor que 0.");
    }

    SimulationResult result;
    result.vehicle_id = vehicle.id;
    result.track_id = track.id;
    result.total_distance_m = compute_track_length(track);
    result.lap_time_s = 0.0;
    result.samples = discretize_track(track, config.step_m);

    // Base lista para acoplar el solver punto-masa de 3 pasadas en el siguiente paso.
    return result;
}

} // namespace apexbench