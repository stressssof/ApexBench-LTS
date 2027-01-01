#pragma once

#include <filesystem>
#include <string>
#include <vector>
#include <atomic>
#include <memory>
#include <mutex>
#include <thread>

#include "imgui.h"

#include "core_bridge.hpp"
#include "apexbench/types.hpp"
#include "apexbench/track_import.hpp"
#include "apexbench/sweep.hpp"
#include "apexbench/sweep_2d.hpp"
#include "apexbench/stint.hpp"
#include "data_loader.hpp"
#include "theme.hpp"


namespace apex {

    enum class TrackColorMode {
        Phase,
        Speed,
        GTotal,
        DeltaT,
        Grade,
        Elevation,
        TireTemp
    };

    struct TrackImportUiState {
        bool request_open = false;
        bool modal_open = false;
        bool has_preview = false;
        bool has_error = false;
        bool align_raw_overlay = true;
        bool has_applied_overlay = false;
        bool overlay_on_editor = false;
        std::filesystem::path source_path;
        apexbench::TrackImportResult preview{};
        apexbench::TrackImportOptions options{};
        std::string status;
    };

    struct SectorAnalysisUiState {
        bool auto_match_track = true;
        bool use_editor_track = false;
        std::filesystem::path selected_track_path;
        int selected_sector_idx = -1;
        int chart_mode_idx = 0;  // 0 = Delta/Time per sector, 1 = Cumulative delta
        double length_tol_m = 1.5;
        std::string status;
        bool status_is_error = false;
    };

    struct SweepUiState {
        bool use_editor_vehicle = false;
        bool use_editor_track = false;
        std::filesystem::path vehicle_path;
        std::filesystem::path track_path;
        int param_idx = 0;
        int model_idx = 1;            // 0 = PointMass, 1 = LoadTransfer
        int steps = 9;
        double min_value = 0.35;
        double max_value = 0.65;
        double target_ds_m = 1.0;
        int secondary_metric_idx = 0; // 0 = |gLat|, 1 = Max Speed, 2 = Brake G, 3 = Understeer %, 4 = Oversteer %
        int selected_row_idx = -1;
        bool range_initialized = false;
        bool has_result = false;
        apexbench::VehicleConfig base_vehicle{};
        apexbench::Sweep1DResult result{};
        std::string status;
        bool status_is_error = false;
    };

    struct Sweep2DAsyncJob {
        std::atomic<bool> cancel{false};
        std::atomic<std::size_t> completed{0};
        std::atomic<bool> finished{false};
        std::size_t total = 0;

        std::mutex mtx;
        bool succeeded = false;
        apexbench::Sweep2DResult result{};
        std::string error{};

        std::thread worker;

        ~Sweep2DAsyncJob() {
            cancel.store(true, std::memory_order_relaxed);
            if (worker.joinable()) {
                worker.join();
            }
        }
    };

    struct Sweep2DUiState {
        int x_param_idx = 0;
        int y_param_idx = 7;
        double x_min = 0.35;
        double x_max = 0.65;
        int x_steps = 7;
        double y_min = 0.30;
        double y_max = 0.55;
        int y_steps = 7;
        int pareto_obj_idx = 0;
        int threads = 0;
        int heatmap_metric_idx = 0;
        bool show_pareto_overlay = true;
        bool show_cell_values = true;
        bool pareto_only_table = false;
        bool x_range_initialized = false;
        bool y_range_initialized = false;
        bool reset_plot_limits = true;
        int selected_flat_idx = -1;
        bool has_result = false;
        apexbench::VehicleConfig base_vehicle{};
        apexbench::VehicleConfig pending_base_vehicle{};
        apexbench::Sweep2DResult result{};
        std::unique_ptr<Sweep2DAsyncJob> active_job{};
        std::string status;
        bool status_is_error = false;
    };

    struct StintUiState {
        bool use_editor_vehicle = false;
        bool use_editor_track = false;
        std::filesystem::path vehicle_path;
        std::filesystem::path track_path;
        int model_idx = 1;
        double target_ds_m = 1.0;
        int laps = 10;
        double grip_drop_per_lap = 0.02;
        double grip_drop_per_kWh = 0.0;
        double min_grip_scale = 0.75;
        bool update_fuel_mass = true;
        double initial_fuel_L = 0.0;
        double min_soc_cutoff = 0.15;
        int chart_mode_idx = 0;
        bool reset_plot_limits = true;
        bool has_result = false;
        bool tracked_soc = false;
        bool is_fuel = false;
        bool tracked_thermal = false;
        apexbench::StintResult result{};
        std::string status;
        bool status_is_error = false;
    };

    struct AppState {
        SessionData session;
        std::string output_dir;
        WorkspaceTheme theme = WorkspaceTheme::Hybrid;
        Palette palette{};

        int cand_idx = 0;
        int ref_idx = 0;
        TrackColorMode color_mode = TrackColorMode::Phase;

        double cursor_s_m = 0.0;
        double x_min = 0.0;
        double x_max = 100.0;
        bool reset_x_limits = true;
        bool reset_track_limits = true;
        bool reset_gg_limits = true;
        bool reset_dock_layout = true;

        int tire_axle_idx = 0;
        int tire_mode_idx = 0;

        LapComparison comparison;
        ImFont* mono_font = nullptr;

        std::vector<std::filesystem::path> vehicle_files;
        std::vector<std::filesystem::path> track_files;
        std::filesystem::path selected_vehicle_path;
        std::filesystem::path selected_track_path;
        int solver_model_idx = 1;  // 0 = PointMass, 1 = LoadTransfer
        double target_ds_m = 1.0;
        bool append_live_run = false;
        int live_run_counter = 0;
        LiveRunArtifact last_artifact{};
        std::string solver_status;
        bool solver_status_is_error = false;
        bool vehicle_editor_loaded = false;
        bool vehicle_editor_dirty = false;
        std::filesystem::path editor_vehicle_path;
        apexbench::VehicleConfig editor_vehicle{};
        std::string editor_status;
        bool editor_status_is_error = false;
        bool track_editor_loaded = false;
        bool track_editor_dirty = false;
        std::filesystem::path editor_track_path;
        apexbench::TrackConfig editor_track{};
        double track_preview_ds_m = 1.0;
        double track_add_length_m = 50.0;
        double track_add_radius_m = 15.0;
        double track_add_angle_deg = 90.0;
        double track_add_grip_scale = 1.0;
        double track_add_banking_deg = 0.0;
        double track_add_grade_deg = 0.0;
        int track_add_type_idx = 0;       
        int track_preview_color_idx = 0;  
        std::string track_editor_status;
        bool track_editor_status_is_error = false;
        TrackImportUiState track_import{};
        SectorAnalysisUiState sector_ui{};
        SweepUiState sweep_ui{};
        Sweep2DUiState sweep2d_ui{};
        StintUiState stint_ui{};
    };
}