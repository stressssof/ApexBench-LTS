#pragma once

#include "app_state.hpp"

struct GLFWwindow;

namespace apex {

    void render_menu_and_toolbar(AppState& state, GLFWwindow* window);
    void render_session_window(AppState& state);
    void render_solver_window(AppState& state);
    void render_track_window(AppState& state);
    void render_gg_window(AppState& state);
    void render_channels_window(AppState& state);
    void render_tire_curves_window(AppState& state);
    void render_vehicle_editor_window(AppState& state);
    void render_track_editor_window(AppState& state);
    void render_sector_analysis_window(AppState& state);
    void render_sweep_window(AppState& state);
    void render_stint_window(AppState& state);
}

