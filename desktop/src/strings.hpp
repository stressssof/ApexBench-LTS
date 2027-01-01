#pragma once
namespace apex {
    struct UiStrings {
        const char* app_title = "ApexBench-LTS";

        const char* menu_file = "File";
        const char* menu_reload = "Reload output folder";
        const char* menu_exit = "Exit";

        const char* menu_view = "View";
        const char* menu_theme = "Theme";
        const char* theme_hybrid = "Hybrid (Graphite + White plots)";
        const char* theme_dark = "Dark (Graphite)";
        const char* theme_light = "Light";
        const char* menu_reset_zoom = "Reset plot zoom";
        const char* menu_reset_layout = "Reset dock layout";

        const char* menu_open_vehicle = "Open vehicle JSON...";
        const char* menu_open_track = "Open track JSON...";
        const char* menu_save_live_csv = "Save live telemetry CSV...";
        const char* menu_save_vehicle = "Save vehicle JSON...";

        const char* menu_solver = "Solver";
        const char* menu_run_solver = "Run simulation";
        const char* menu_rescan_data = "Rescan data folders";

        const char* win_session = "Session";
        const char* win_solver = "Solver";
        const char* win_track = "Track Map";
        const char* win_gg = "G-G Diagram";
        const char* win_channels = "Telemetry Channels";
        const char* win_tires = "Tire Curves";
        const char* win_vehicle_editor = "Vehicle Editor";
        const char* win_track_editor = "Track Editor";
        const char* win_sectors = "Sector Analysis";
        const char* win_sweep = "Sweep Lab";
        const char* win_stint = "Stint Lab";

        const char* lbl_candidate = "Candidate";
        const char* lbl_reference = "Reference";
        const char* lbl_track_color = "Color by";
        const char* mode_phase = "Phase";
        const char* mode_speed = "Speed";
        const char* mode_g = "|G|";
        const char* mode_delta = "Delta t";
        const char* mode_grade = "Grade";
        const char* mode_elev = "Elev";
        const char* mode_tire_temp = "T tire";
        const char* btn_reset_zoom = "Reset Zoom";
        const char* btn_reload = "Reload";
    };

    inline const UiStrings& ui_text() {
        static const UiStrings kEn{};
        return kEn;
    }
}

