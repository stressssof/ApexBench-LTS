#pragma once

#include "app_state.hpp"

namespace apex {

    void open_track_import_workflow(AppState& state);

    void render_track_import_modal(AppState& state);

    void draw_track_import_raw_overlay(const AppState& state);

}