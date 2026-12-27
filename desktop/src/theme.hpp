#pragma once

#include "imgui.h"

namespace apex {

    enum class WorkspaceTheme {
        Hybrid,
        Dark,
        Light
    };

    struct Palette {
        ImVec4 clear_bg;
        ImVec4 phase_accel;
        ImVec4 phase_brake;
        ImVec4 phase_corner;
        ImVec4 phase_top_speed;
        ImVec4 trace_primary;
        ImVec4 trace_ref;
        ImVec4 trace_delta;
        ImVec4 trace_long;
        ImVec4 trace_lat;
        ImVec4 trace_df;
        ImVec4 trace_drag;
        ImVec4 trace_fz_fl;
        ImVec4 trace_fz_fr;
        ImVec4 trace_fz_rl;
        ImVec4 trace_fz_rr;
        ImVec4 trace_alpha_f;
        ImVec4 trace_alpha_r;
        ImVec4 cursor;
        ImVec4 track_casing;
        ImVec4 gain_text;
        ImVec4 loss_text;
        ImVec4 muted_text;
        bool dark_plots = false;
    };

    Palette apply_theme(WorkspaceTheme theme);
    ImVec4 heat_color(double t, bool dark_plots);
    ImVec4 delta_color(double delta_s, double max_abs_s, bool dark_plots);
}