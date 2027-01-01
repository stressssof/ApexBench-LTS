#include "panels/panels.hpp"
#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <string>
#include <GLFW/glfw3.h>
#include "imgui.h"
#include "app_actions.hpp"
#include "file_dialog.hpp"
#include "strings.hpp"
#include "theme.hpp"
#include "ui_helpers.hpp"

namespace apex {

    void render_menu_and_toolbar(AppState& state, GLFWwindow* window) {
        const auto& txt = apex::ui_text();

        if (ImGui::BeginMenuBar()) {
            if (ImGui::BeginMenu(txt.menu_file)) {
                if (ImGui::MenuItem(txt.menu_reload, "F5")) {
                    reload_session(state);
                }
                ImGui::Separator();
                if (ImGui::MenuItem(txt.menu_exit)) {
                    glfwSetWindowShouldClose(window, GLFW_TRUE);
                }
                ImGui::EndMenu();
            }
            if (ImGui::BeginMenu(txt.menu_view)) {
                if (ImGui::BeginMenu(txt.menu_theme)) {
                    if (ImGui::MenuItem(txt.theme_hybrid, nullptr, state.theme == apex::WorkspaceTheme::Hybrid)) {
                        state.theme = apex::WorkspaceTheme::Hybrid;
                        state.palette = apex::apply_theme(state.theme);
                    }
                    if (ImGui::MenuItem(txt.theme_dark, nullptr, state.theme == apex::WorkspaceTheme::Dark)) {
                        state.theme = apex::WorkspaceTheme::Dark;
                        state.palette = apex::apply_theme(state.theme);
                    }
                    if (ImGui::MenuItem(txt.theme_light, nullptr, state.theme == apex::WorkspaceTheme::Light)) {
                        state.theme = apex::WorkspaceTheme::Light;
                        state.palette = apex::apply_theme(state.theme);
                    }
                    ImGui::EndMenu();
                }
                ImGui::Separator();
                if (ImGui::MenuItem(txt.menu_reset_zoom)) {
                    state.reset_x_limits = true;
                    state.reset_track_limits = true;
                    state.reset_gg_limits = true;
                }
                if (ImGui::MenuItem(txt.menu_reset_layout)) {
                    state.reset_dock_layout = true;
                }
                ImGui::EndMenu();
            }
            if (ImGui::MenuItem(txt.menu_open_vehicle)) {
                const auto p = apex::open_json_dialog(
                    "Open vehicle JSON",
                    std::filesystem::path(APEXBENCH_REPO_DIR) / "engine" / "data" / "vehicles"
                );
                if (p) state.selected_vehicle_path = *p;
            }
            if (ImGui::MenuItem(txt.menu_open_track)) {
                const auto p = apex::open_json_dialog(
                    "Open track JSON",
                    std::filesystem::path(APEXBENCH_REPO_DIR) / "engine" / "data" / "tracks"
                );
                if (p) state.selected_track_path = *p;
            }
            if (ImGui::MenuItem(txt.menu_save_live_csv, nullptr, false, state.last_artifact.valid)) {
                save_live_telemetry_dialog(state);
            }
            ImGui::Separator();

            if (ImGui::BeginMenu(txt.menu_solver)) {
                if (ImGui::MenuItem(txt.menu_run_solver, "F6")) {
                    run_solver_from_ui(state);
                }
                if (ImGui::MenuItem(txt.menu_rescan_data)) {
                    refresh_asset_lists(state);
                }
                ImGui::EndMenu();
            }
            ImGui::EndMenuBar();
        }

        if (!state.session.runs.empty()) {
            const auto& runs = state.session.runs;
            ImGui::AlignTextToFramePadding();
            ImGui::TextUnformatted(txt.lbl_candidate);
            ImGui::SameLine();
            ImGui::SetNextItemWidth(220.0f);
            if (ImGui::BeginCombo("##cand", runs[static_cast<std::size_t>(state.cand_idx)].label.c_str())) {
                for (std::size_t i = 0; i < runs.size(); ++i) {
                    char buf[128];
                    std::snprintf(buf, sizeof(buf), "%s (%.3f s)", runs[i].label.c_str(), runs[i].telemetry.lap_time_s);
                    const bool selected = (static_cast<int>(i) == state.cand_idx);
                    if (ImGui::Selectable(buf, selected)) {
                        state.cand_idx = static_cast<int>(i);
                        if (state.ref_idx == state.cand_idx && runs.size() >= 2) {
                            state.ref_idx = (state.cand_idx == 0) ? 1 : 0;
                        }
                        state.reset_x_limits = true;
                        state.reset_track_limits = true;
                        refresh_comparison(state);
                    }
                }
                ImGui::EndCombo();
            }

            ImGui::SameLine(0.0f, 16.0f);
            ImGui::TextUnformatted(txt.lbl_reference);
            ImGui::SameLine();
            ImGui::SetNextItemWidth(220.0f);
            const bool has_ref = (runs.size() >= 2);
            ImGui::BeginDisabled(!has_ref);
            const char* ref_preview = has_ref ? runs[static_cast<std::size_t>(state.ref_idx)].label.c_str() : "None";
            if (ImGui::BeginCombo("##ref", ref_preview)) {
                for (std::size_t i = 0; i < runs.size(); ++i) {
                    if (static_cast<int>(i) == state.cand_idx) continue;
                    char buf[128];
                    std::snprintf(buf, sizeof(buf), "%s (%.3f s)", runs[i].label.c_str(), runs[i].telemetry.lap_time_s);
                    const bool selected = (static_cast<int>(i) == state.ref_idx);
                    if (ImGui::Selectable(buf, selected)) {
                        state.ref_idx = static_cast<int>(i);
                        refresh_comparison(state);
                    }
                }
                ImGui::EndCombo();
            }
            ImGui::EndDisabled();

            auto est_btn_w = [](const char* lbl) {
                return ImGui::CalcTextSize(lbl).x + ImGui::GetStyle().FramePadding.x * 2.0f;
            };
            const float win_right = ImGui::GetCursorScreenPos().x + ImGui::GetContentRegionAvail().x;
            auto same_line_if_fits = [&](float needed_w, float spacing) {
                if (ImGui::GetItemRectMax().x + spacing + needed_w <= win_right) {
                    ImGui::SameLine(0.0f, spacing);
                }
            };

            const float modes_group_w = ImGui::CalcTextSize(txt.lbl_track_color).x + ImGui::GetStyle().ItemSpacing.x + est_btn_w(txt.mode_phase) + 3.0f + est_btn_w(txt.mode_speed) + 3.0f +
                est_btn_w(txt.mode_g) + 3.0f + est_btn_w(txt.mode_delta) + 3.0f + est_btn_w(txt.mode_grade) + 3.0f + est_btn_w(txt.mode_elev) + 3.0f + est_btn_w(txt.mode_tire_temp);
            same_line_if_fits(modes_group_w, 16.0f);

            ImGui::TextUnformatted(txt.lbl_track_color);
            ImGui::SameLine();
            const bool can_delta = state.comparison.valid();
            bool can_grade = false;
            bool can_elev = false;
            bool can_thermal = false;
            if (!state.session.runs.empty() && state.cand_idx >= 0 && static_cast<std::size_t>(state.cand_idx) < state.session.runs.size()) {
                const auto& cand_tel = state.session.runs[static_cast<std::size_t>(state.cand_idx)].telemetry; 
                can_elev = cand_tel.has_elevation && cand_tel.elevation_m.size() == cand_tel.size();
                can_grade = cand_tel.has_elevation && cand_tel.grade_deg.size() == cand_tel.size();
                can_thermal = cand_tel.has_tire_thermal && cand_tel.tire_thermal_active && cand_tel.tire_temp_front_C.size() == cand_tel.size() && cand_tel.tire_temp_rear_C.size() == cand_tel.size();
            }

            auto mode_btn = [&](const char* label, TrackColorMode mode, bool enabled = true, const char* disabled_tip = nullptr) {
                const bool active = (state.color_mode == mode);
                ImGui::BeginDisabled(!enabled);
                if (active) {
                    const ImVec4 active_text = state.palette.dark_plots
                        ? ImVec4(0.07f, 0.08f, 0.09f, 1.0f)
                        : ImVec4(1.0f, 1.0f, 1.0f, 1.0f);
                    ImGui::PushStyleColor(ImGuiCol_Button, state.palette.phase_corner);
                    ImGui::PushStyleColor(ImGuiCol_Text, active_text);
                }
                if (ImGui::Button(label)) {
                    state.color_mode = mode;
                }
                if (active) {
                    ImGui::PopStyleColor(2);
                }
                ImGui::EndDisabled();
                if (!enabled && disabled_tip && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
                    ImGui::SetTooltip("%s", disabled_tip);
                }
            };
            mode_btn(txt.mode_phase, TrackColorMode::Phase);
            ImGui::SameLine(0.0f, 3.0f);
            mode_btn(txt.mode_speed, TrackColorMode::Speed);
            ImGui::SameLine(0.0f, 3.0f);
            mode_btn(txt.mode_g, TrackColorMode::GTotal);
            ImGui::SameLine(0.0f, 3.0f);
            mode_btn(txt.mode_delta, TrackColorMode::DeltaT, can_delta, "Select a Reference run (2+ runs loaded) to enable Delta t.");
            ImGui::SameLine(0.0f, 3.0f);
            mode_btn(txt.mode_grade, TrackColorMode::Grade, can_grade, "Active run has no grade/elevation data.");
            ImGui::SameLine(0.0f, 3.0f);
            mode_btn(txt.mode_elev, TrackColorMode::Elevation, can_elev, "Active run has no elevation profile.");
            ImGui::SameLine(0.0f, 3.0f);
            mode_btn(txt.mode_tire_temp, TrackColorMode::TireTemp, can_thermal, "Tire thermal model is inactive in the active run.");

            const float actions_group_w = est_btn_w(txt.btn_reset_zoom) + 6.0f + est_btn_w(txt.btn_reload);
            same_line_if_fits(actions_group_w, 16.0f);
            if (ImGui::Button(txt.btn_reset_zoom)) {
                state.reset_x_limits = true;
                state.reset_track_limits = true;
                state.reset_gg_limits = true;
            }
            ImGui::SameLine(0.0f, 6.0f);
            if (ImGui::Button(txt.btn_reload)) {
                reload_session(state);
            }
            ImGui::Separator();
        }
    }

}  
