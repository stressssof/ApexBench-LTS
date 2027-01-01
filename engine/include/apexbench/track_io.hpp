#pragma once
#include <filesystem>
#include <string>

#include "apexbench/types.hpp"



namespace apexbench {

    struct TrackStats {
        double total_length_m = 0.0;
        double straight_length_m = 0.0;
        double left_corner_length_m = 0.0;
        double right_corner_length_m = 0.0;
        double min_radius_m = 0.0;
        double min_grip_scale = 0.0;
        double max_grip_scale = 0.0;
        double end_x_m = 0.0;
        double end_y_m = 0.0;
        double end_heading_deg = 0.0;
        double net_heading_deg = 0.0;
        double closure_error_m = 0.0;
    };

    struct ClosingStraightResult {
        bool ok = false;
        double length_m = 0.0;
        std::string reason;
    };

    std::string segment_type_to_string(SegmentType type);

    void validate_track_config(const TrackConfig& track, const std::string& context);

    void save_track_json(
        const std::filesystem::path& path,
        const TrackConfig& track
    );

    TrackSegment make_arc_segment(
        const std::string& name,
        SegmentType type,
        double radius_m,
        double angle_deg,
        double grip_scale = 1.0,
        double banking_deg = 0.0,
        double grade_deg = 0.0
    );

    TrackStats compute_track_stats(const TrackConfig& track, double preview_ds_m = 1.0);

    ClosingStraightResult append_closing_straight(
        TrackConfig& track,
        const std::string& name = "Closing Straight",
        double grip_scale = 1.0,
        double heading_tol_deg = 1.0,
        double lateral_tol_m = 0.05
    );
}