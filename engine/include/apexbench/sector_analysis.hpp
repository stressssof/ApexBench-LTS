#pragma once

#include <cstddef>
#include <filesystem>
#include <span>
#include <string>
#include <vector>

#include "apexbench/types.hpp"



namespace apexbench {

    struct SectorDefinition {
        std::size_t index = 0;
        std::string name;
        SegmentType type = SegmentType::Straight;
        double s_start_m = 0.0;
        double s_end_m = 0.0;
        double length_m = 0.0;
        double radius_m = 0.0;
        double grip_scale = 1.0;
    };

    struct SectorTraceView {
        std::span<const double> s_m;
        std::span<const double> time_s;
        std::span<const double> v_kph;
        std::span<const double> g_long{};
        std::span<const double> g_lat{};
    };

    struct SectorMetrics {
        std::size_t index = 0;
        std::string name;
        SegmentType type = SegmentType::Straight;
        double s_start_m = 0.0;
        double s_end_m = 0.0;
        double length_m = 0.0;
        double radius_m = 0.0;
        double grip_scale = 1.0;

        double t_start_s = 0.0;
        double t_end_s = 0.0;
        double sector_time_s = 0.0;
        double cum_time_s = 0.0;

        double entry_v_kph = 0.0;
        double exit_v_kph = 0.0;
        double min_v_kph = 0.0;
        double min_v_s_m = 0.0;
        double max_v_kph = 0.0;
        double max_v_s_m = 0.0;
        double avg_v_kph = 0.0;
        
        bool has_apex = false;
        double apex_v_kph = 0.0;
        double apex_s_m = 0.0;

        double peak_abs_g_lat = 0.0;
        double peak_accel_g = 0.0;
        double peak_brake_g = 0.0;
    };

    struct SectorAnalysisResult {
        std::string track_name;
        double total_length_m = 0.0;
        double total_time_s = 0.0;
        std::vector<SectorMetrics> sectors;
    };

    struct SectorDelta {
        std::size_t index = 0;
        std::string name;
        SegmentType type = SegmentType::Straight;
        double s_start_m = 0.0;
        double s_end_m = 0.0;
        double length_m = 0.0;
        double radius_m = 0.0;
        double grip_scale = 1.0;

        double cand_time_s = 0.0;
        double ref_time_s = 0.0;
        double delta_time_s = 0.0;
        double cum_delta_s = 0.0;

        double cand_entry_kph = 0.0;
        double ref_entry_kph = 0.0;
        double delta_entry_kph = 0.0;

        bool has_apex = false;
        double cand_apex_kph = 0.0;
        double ref_apex_kph = 0.0;
        double delta_apex_kph = 0.0;
        double cand_apex_s_m = 0.0;
        double ref_apex_s_m = 0.0;
        double delta_apex_s_m = 0.0;

        double cand_exit_kph = 0.0;
        double ref_exit_kph = 0.0;
        double delta_exit_kph = 0.0;

        double cand_min_kph = 0.0;
        double ref_min_kph = 0.0;
        double cand_max_kph = 0.0;
        double ref_max_kph = 0.0;
        double cand_avg_kph = 0.0;
        double ref_avg_kph = 0.0;

        double cand_peak_g_lat = 0.0;
        double ref_peak_g_lat = 0.0;
        double cand_peak_brake_g = 0.0;
        double ref_peak_brake_g = 0.0;
    };

    struct SectorComparisonResult {
        std::string track_name;
        std::string cand_label;
        std::string ref_label;
        double total_delta_s = 0.0;
        double straight_delta_s = 0.0;
        double corner_delta_s = 0.0;
        std::size_t best_sector_index = 0;
        std::size_t worst_sector_index = 0;
        std::vector<SectorDelta> sectors;
    };

    std::vector<SectorDefinition> build_sector_definitions(const TrackConfig& track);

    SectorAnalysisResult analyze_sectors(
        const std::vector<SectorDefinition>& sectors,
        const SectorTraceView& trace,
        const std::string& track_name = "",
        double length_tol_m = 1.0
    );

    SectorAnalysisResult analyze_track_sectors(
        const TrackConfig& track,
        const SectorTraceView& trace,
        double length_tol_m = 1.0
    );

    SectorComparisonResult compare_sector_analyses(
        const SectorAnalysisResult& cand,
        const SectorAnalysisResult& ref,
        const std::string& cand_label = "cand",
        const std::string& ref_label = "ref"
    );

    void export_sector_analysis_csv(
        const std::filesystem::path& path,
        const SectorAnalysisResult& analysis
    );

    void export_sector_comparison_csv(
        const std::filesystem::path& path,
        const SectorComparisonResult& comparison
    );
    
}