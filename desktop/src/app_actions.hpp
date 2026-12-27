#pragma once

#include "app_state.hpp"

namespace apex {

    void refresh_comparison(AppState& state);
    void reload_session(AppState& state);
    void refresh_asset_lists(AppState& state);
    void save_live_telemetry_dialog(AppState& state);
    void run_solver_from_ui(AppState& state);
}