#pragma once

#include <filesystem>
#include <string>
#include <vector>

#include "imgui.h"

#include "core_bridge.hpp"
#include "apexbench/types.hpp"
#include "data_loader.hpp"
#include "theme.hpp"

namespace apex {

    enum class TrackColorMode {
        Phase,
        Speed,
        GTotal,
        DeltaT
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
    };
}