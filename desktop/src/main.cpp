#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <filesystem>
#include <map>
#include <set>
#include <string>
#include <vector>

#include <GLFW/glfw3.h>

#include "imgui.h"
#include "imgui_internal.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "implot.h"

#include "data_loader.hpp"
#include "strings.hpp"
#include "theme.hpp"
#include "apexbench/io.hpp"
#include "apexbench/tire_model.hpp"
#include "core_bridge.hpp"
#include "file_dialog.hpp"

namespace {
    enum class TrackColorMode {
        Phase,
        Speed,
        GTotal,
        DeltaT
    };

    struct AppState {
        apex::SessionData session;
        std::string output_dir;
        apex::WorkspaceTheme theme = apex::WorkspaceTheme::Hybrid;
        apex::Palette palette{};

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

        apex::LapComparison comparison;
        ImFont* mono_font = nullptr;

        std::vector<std::filesystem::path> vehicle_files;
        std::vector<std::filesystem::path> track_files;
        std::filesystem::path selected_vehicle_path;
        std::filesystem::path selected_track_path;
        int solver_model_idx = 1;  // 0 = PointMass, 1 = LoadTransfer
        double target_ds_m = 1.0;
        bool append_live_run = false;
        int live_run_counter = 0;
        apex::LiveRunArtifact last_artifact{};
        std::string solver_status;
        bool solver_status_is_error = false;
    };

    void refresh_comparison(AppState& state) {
        state.comparison = {};
        const auto n = static_cast<int>(state.session.runs.size());
        if (n >= 2 && state.cand_idx >= 0 && state.cand_idx < n && state.ref_idx >= 0 && state.ref_idx < n && state.cand_idx != state.ref_idx) {
            state.comparison = apex::compare_laps(state.session.runs[static_cast<std::size_t>(state.ref_idx)].telemetry,state.session.runs[static_cast<std::size_t>(state.cand_idx)].telemetry);
        }
        if (!state.comparison.valid() && state.color_mode == TrackColorMode::DeltaT) {
            state.color_mode = TrackColorMode::Phase;
        }
    }

    void reload_session(AppState& state) {
        state.session = apex::load_session_from_dir(state.output_dir);
        state.cand_idx = 0;
        state.ref_idx = 0;

        const auto& runs = state.session.runs;
        if (!runs.empty()) {
            state.cand_idx = static_cast<int>(runs.size() - 1);
            for (std::size_t i = 0; i < runs.size(); ++i) {
                if (runs[i].key == "pacejka") state.cand_idx = static_cast<int>(i);
                if (runs[i].key == "baseline") state.ref_idx = static_cast<int>(i);
            }
            if (state.ref_idx == state.cand_idx && runs.size() >= 2) {
                state.ref_idx = (state.cand_idx == 0) ? 1 : 0;
            }
            const auto& tel = runs[static_cast<std::size_t>(state.cand_idx)].telemetry;
            state.x_min = 0.0;
            state.x_max = std::max(1.0, tel.total_length_m);
            state.cursor_s_m = 0.0;
        }

        state.reset_x_limits = true;
        state.reset_track_limits = true;
        state.reset_gg_limits = true;
        refresh_comparison(state);
    }

    void refresh_asset_lists(AppState& state) {
        const std::filesystem::path repo_dir(APEXBENCH_REPO_DIR);
        state.vehicle_files = apex::scan_json_files({
            repo_dir / "data" / "vehicles",
            repo_dir / "engine" / "data" / "vehicles"
        });
        state.track_files = apex::scan_json_files({
            repo_dir / "data" / "tracks",
            repo_dir / "engine" / "data" / "tracks"
        });

        if (state.selected_vehicle_path.empty() && !state.vehicle_files.empty()) {
            state.selected_vehicle_path = state.vehicle_files.front();
            for (const auto& p : state.vehicle_files) {
                if (apex::path_to_utf8(p.filename()) == "fsae_pacejka.json") {
                    state.selected_vehicle_path = p;
                    break;
                }
            }
        }
        if (state.selected_track_path.empty() && !state.track_files.empty()) {
            state.selected_track_path = state.track_files.front();
        }
    }

    void save_live_telemetry_dialog(AppState& state) {
        if (!state.last_artifact.valid) {
            return;
        }
        const auto out_path = apex::save_csv_dialog(
            "Save telemetry CSV",
            state.output_dir,
            "telemetry_live.csv"
        );
        if (!out_path) {
            return;
        }
        try {
            apexbench::write_telemetry_csv(*out_path, state.last_artifact.result);
            state.solver_status = "Saved telemetry: " + apex::path_to_utf8(out_path->filename());
            state.solver_status_is_error = false;
        } catch (const std::exception& ex) {
            state.solver_status = std::string("Save failed: ") + ex.what();
            state.solver_status_is_error = true;
        }
    }

    void run_solver_from_ui(AppState& state) {
        const auto model = (state.solver_model_idx == 0)
        ? apexbench::SolverModel::PointMass
        : apexbench::SolverModel::LoadTransfer;

        const char* model_tag = (model == apexbench::SolverModel::PointMass) ? "pm" : "lt";
        const char* model_short = (model == apexbench::SolverModel::PointMass) ? "PM" : "LT";

        const std::string veh_stem = apex::path_to_utf8(state.selected_vehicle_path.stem());
        std::string key = "live_" + veh_stem + "_" + model_tag;
        std::string label = "[Live] " + veh_stem + " (" + model_short + ")";
        if (state.append_live_run) {
            ++state.live_run_counter;
            key += "_" + std::to_string(state.live_run_counter);
            label += " #" + std::to_string(state.live_run_counter);
        }

        apex::LiveRunArtifact artifact{};
        apex::RunEntry run{};
        std::string err;
        if (!apex::execute_live_simulation(
            state.selected_vehicle_path,
            state.selected_track_path,
            model,
            state.target_ds_m,
            key,
            label,
            artifact,
            run,
            err
        )) {
            state.solver_status = err;
            state.solver_status_is_error = true;
            return;
        }

        std::string prev_ref_key;
        if (!state.session.runs.empty() && state.ref_idx >= 0 && state.ref_idx < static_cast<int>(state.session.runs.size())) {
            prev_ref_key = state.session.runs[static_cast<std::size_t>(state.ref_idx)].key;
        }

        int target_idx = -1;
        if (!state.append_live_run) {
            for (std::size_t i = 0; i < state.session.runs.size(); ++i) {
                if (state.session.runs[i].key == key) {
                    state.session.runs[i] = std::move(run);
                    target_idx = static_cast<int>(i);
                    break;
                }
            }
        }
        if (target_idx < 0) {
            state.session.runs.push_back(std::move(run));
            target_idx = static_cast<int>(state.session.runs.size() - 1);
        }

        state.cand_idx = target_idx;
        if (state.session.runs.size() >= 2) {
            int restored_ref = -1;
            for (std::size_t i = 0; i < state.session.runs.size(); ++i) {
                if (state.session.runs[i].key == prev_ref_key && static_cast<int>(i) != state.cand_idx) {
                    restored_ref = static_cast<int>(i);
                    break;
                }
            }
            state.ref_idx = (restored_ref >= 0) ? restored_ref : ((state.cand_idx == 0) ? 1 : 0);
        } else {
            state.ref_idx = 0;
        }

        state.last_artifact = std::move(artifact);
        const auto& tel = state.session.runs[static_cast<std::size_t>(state.cand_idx)].telemetry;
        state.cursor_s_m = std::clamp(state.cursor_s_m, 0.0, std::max(0.0, tel.total_length_m));
        state.reset_x_limits = true;
        state.reset_track_limits = true;
        state.reset_gg_limits = true;
        refresh_comparison(state);

        char msg[192];
        std::snprintf(
            msg,
            sizeof(msg),
            "Done in %.1f ms | Lap %.3f s | %zu pts",
            state.last_artifact.elapsed_ms,
            state.last_artifact.result.summary.lap_time_s,
            state.last_artifact.result.samples.size()
        );
        state.solver_status = msg;
        state.solver_status_is_error = false;
    }

    ImVec4 phase_color(const std::string& phase, const apex::Palette& pal) {
        if (phase == "accelerating") return pal.phase_accel;
        if (phase == "braking") return pal.phase_brake;
        if (phase == "top_speed") return pal.phase_top_speed;
        return pal.phase_corner;
    }

    const char* phase_label(const std::string& phase) {
        if (phase == "accelerating") return "Accel";
        if (phase == "braking") return "Brake";
        if (phase == "top_speed") return "Top speed";
        return "Corner limit";
    }

    void draw_swatch(const char* label, const ImVec4& col) {
        const ImVec2 p = ImGui::GetCursorScreenPos();
        const float h = ImGui::GetTextLineHeight();
        ImGui::GetWindowDrawList()->AddRectFilled(
            ImVec2(p.x, p.y + h * 0.28f),
            ImVec2(p.x + 12.0f, p.y + h * 0.72f),
            ImGui::ColorConvertFloat4ToU32(col)
        );
        ImGui::Dummy(ImVec2(16.0f, h));
        ImGui::SameLine(0.0f, 3.0f);
        ImGui::TextUnformatted(label);
    }

    void mono_text(ImFont* mono, const char* fmt, ...) {
        if (mono) ImGui::PushFont(mono);
        va_list args;
        va_start(args, fmt);
        ImGui::TextV(fmt, args);
        va_end(args);
        if (mono) ImGui::PopFont();
    }

    ImPlotSpec line_spec(const ImVec4& col, float weight) {
        ImPlotSpec spec;
        spec.LineColor = col;
        spec.LineWeight = weight;
        return spec;
    }

    ImPlotSpec marker_spec(
        ImPlotMarker marker,
        float size,
        const ImVec4& fill,
        float weight,
        const ImVec4& outline
    ) {
        ImPlotSpec spec;
        spec.Marker = marker;
        spec.MarkerSize = size;
        spec.MarkerFillColor = fill;
        spec.LineWeight = weight;
        spec.MarkerLineColor = outline;
        return spec;
    }

    void build_default_layout(ImGuiID dockspace_id, const ImVec2& size) {
        const auto& txt = apex::ui_text();
        ImGui::DockBuilderRemoveNode(dockspace_id);
        ImGui::DockBuilderAddNode(dockspace_id, ImGuiDockNodeFlags_DockSpace);
        ImGui::DockBuilderSetNodeSize(dockspace_id, size);
        
        ImGuiID left = 0;
        ImGuiID right = 0;
        ImGui::DockBuilderSplitNode(dockspace_id, ImGuiDir_Left, 0.23f, &left, &right);

        ImGuiID top = 0;
        ImGuiID bottom = 0;
        ImGui::DockBuilderSplitNode(right, ImGuiDir_Up, 0.45f, &top, &bottom);

        ImGuiID top_left = 0;
        ImGuiID top_right = 0;
        ImGui::DockBuilderSplitNode(top, ImGuiDir_Left, 0.60f, &top_left, &top_right);

        ImGui::DockBuilderDockWindow(txt.win_session, left);
        ImGui::DockBuilderDockWindow(txt.win_track, top_left);
        ImGui::DockBuilderDockWindow(txt.win_gg, top_right);
        ImGui::DockBuilderDockWindow(txt.win_channels, bottom);
        ImGui::DockBuilderDockWindow(txt.win_tires, bottom);
        ImGui::DockBuilderDockWindow(txt.win_solver, left);
        ImGui::DockBuilderDockWindow(txt.win_session, left);
        ImGui::DockBuilderFinish(dockspace_id);
    }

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

            ImGui::SameLine(0.0f, 16.0f);
            ImGui::TextUnformatted(txt.lbl_track_color);
            ImGui::SameLine();
            const bool can_delta = state.comparison.valid();
            auto mode_btn = [&](const char* label, TrackColorMode mode, bool enabled = true) {
                const bool active = (state.color_mode == mode);
                ImGui::BeginDisabled(!enabled);
                if (active) {
                    ImGui::PushStyleColor(ImGuiCol_Button, state.palette.phase_corner);
                    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 1.0f, 1.0f, 1.0f));
                }
                if (ImGui::Button(label)) {
                    state.color_mode = mode;
                }
                if (active) {
                    ImGui::PopStyleColor(2);
                }
                ImGui::EndDisabled();
            };
            mode_btn(txt.mode_phase, TrackColorMode::Phase);
            ImGui::SameLine(0.0f, 3.0f);
            mode_btn(txt.mode_speed, TrackColorMode::Speed);
            ImGui::SameLine(0.0f, 3.0f);
            mode_btn(txt.mode_g, TrackColorMode::GTotal);
            ImGui::SameLine(0.0f, 3.0f);
            mode_btn(txt.mode_delta, TrackColorMode::DeltaT, can_delta);

            ImGui::SameLine(0.0f, 16.0f);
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

    void render_session_window(AppState& state) {
        const auto& txt = apex::ui_text();
        if (!ImGui::Begin(txt.win_session)) {
            ImGui::End();
            return;
        }

        ImGui::TextColored(state.palette.muted_text, "Source folder");
        ImGui::TextWrapped("%s", state.output_dir.c_str());

        if (!state.session.errors.empty()) {
            ImGui::Spacing();
            ImGui::TextColored(state.palette.loss_text, "Load warnings (%zu)", state.session.errors.size());
            for (const auto& e : state.session.errors) {
                ImGui::Bullet();
                ImGui::TextWrapped("%s", e.c_str());
            }
        }

        if (state.session.runs.empty()) {
            ImGui::Spacing();
            ImGui::TextUnformatted("No telemetry CSV files found.");
            if (ImGui::Button("Retry reload")) {
                reload_session(state);
            }
            ImGui::End();
            return;
        }

        const auto& cand = state.session.runs[static_cast<std::size_t>(state.cand_idx)];
        const auto& tel = cand.telemetry;
        const auto& sum = cand.summary;
        const std::size_t cidx = apex::find_nearest_index(tel.s_m, state.cursor_s_m);

        ImGui::Spacing();
        ImGui::SeparatorText("Loaded runs");
        if (ImGui::BeginTable("runs_tbl", 3, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_SizingStretchProp)) {
            ImGui::TableSetupColumn("Model");
            ImGui::TableSetupColumn("Lap [s]", ImGuiTableColumnFlags_WidthFixed, 76.0f);
            ImGui::TableSetupColumn("Cols", ImGuiTableColumnFlags_WidthFixed, 42.0f);
            ImGui::TableHeadersRow();
            for (std::size_t i = 0; i < state.session.runs.size(); ++i) {
                const auto& r = state.session.runs[i];
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                const bool selected = (static_cast<int>(i) == state.cand_idx);
                if (ImGui::Selectable(r.label.c_str(), selected, ImGuiSelectableFlags_SpanAllColumns)) {
                    state.cand_idx = static_cast<int>(i);
                    if (state.ref_idx == state.cand_idx && state.session.runs.size() >= 2) {
                        state.ref_idx = (state.cand_idx == 0) ? 1 : 0;
                    }
                    state.reset_x_limits = true;
                    state.reset_track_limits = true;
                    refresh_comparison(state);
                }
                ImGui::TableSetColumnIndex(1);
                mono_text(state.mono_font, "%.3f", r.telemetry.lap_time_s);
                ImGui::TableSetColumnIndex(2);
                if (r.telemetry.column_count > 0) {
                    mono_text(state.mono_font, "%zu", r.telemetry.column_count);
                } else {
                    mono_text(state.mono_font, "mem");
                }
            }
            ImGui::EndTable();
        }

        ImGui::Spacing();
        ImGui::SeparatorText("Candidate summary");
        if (ImGui::BeginTable("kpi_tbl", 2, ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_SizingStretchProp)) {
            auto row = [&](const char* label, const char* fmt, auto... args) {
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                ImGui::TextColored(state.palette.muted_text, "%s", label);
                ImGui::TableSetColumnIndex(1);
                mono_text(state.mono_font, fmt, args...);
            };

            row("Lap time", "%.3f s", tel.lap_time_s);
            if (state.comparison.valid()) {
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                ImGui::TextColored(state.palette.muted_text, "Delta vs ref");
                ImGui::TableSetColumnIndex(1);
                const double dt = state.comparison.total_delta_s;
                ImGui::PushStyleColor(ImGuiCol_Text, dt <= 0.0 ? state.palette.gain_text : state.palette.loss_text);
                mono_text(state.mono_font, "%+.3f s", dt);
                ImGui::PopStyleColor();
            }
            if (sum.loaded) {
                row("Speed min/avg/max", "%.1f / %.1f / %.1f", sum.min_speed_kph, sum.avg_speed_kph, sum.max_speed_kph);
                row("Peak G lat", "%.2f G", sum.peak_lat_g);
                row("Peak G acc / brk", "+%.2f / -%.2f", sum.peak_accel_g, sum.peak_brake_g);
                row("Under / Oversteer", "%.1f%% / %.1f%%", sum.understeer_limit_fraction * 100.0, sum.oversteer_limit_fraction * 100.0);
                row("Wheel lift nodes", "%d", sum.wheel_lift_events);
                row("Aero iter / fail", "%d / %d", sum.max_aero_iterations, sum.aero_non_converged_events);
                if (tel.has_pacejka) {
                    row("Max |alpha| F/R", "%.2f / %.2f deg", sum.max_abs_alpha_front_deg, sum.max_abs_alpha_rear_deg);
                    row("Max |kappa|", "%.3f", sum.max_abs_kappa);
                    row("Tire sat. nodes", "%d", sum.tire_saturated_events);
                }
            }
            ImGui::EndTable();
        }

        ImGui::Spacing();
        ImGui::SeparatorText("Cursor readout");
        if (ImGui::BeginTable("cur_tbl", 2, ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_SizingStretchProp)) {
            auto row = [&](const char* label, const char* fmt, auto... args) {
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                ImGui::TextColored(state.palette.muted_text, "%s", label);
                ImGui::TableSetColumnIndex(1);
                mono_text(state.mono_font, fmt, args...);
            };
            row("Distance (s)", "%.2f m", tel.s_m[cidx]);
            row("Time (t)", "%.3f s", tel.time_s[cidx]);
            row("Speed", "%.1f km/h", tel.v_kph[cidx]);

            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0);
            ImGui::TextColored(state.palette.muted_text, "Phase");
            ImGui::TableSetColumnIndex(1);
            ImGui::TextColored(phase_color(tel.phase[cidx], state.palette), "%s", phase_label(tel.phase[cidx]));

            row("g_lat / g_long", "%.2f / %.2f G", tel.g_lat[cidx], tel.g_long[cidx]);
            if (tel.has_wheel_loads) {
                row("Fz FL / FR", "%.0f / %.0f N", tel.fz_fl_N[cidx], tel.fz_fr_N[cidx]);
                row("Fz RL / RR", "%.0f / %.0f N", tel.fz_rl_N[cidx], tel.fz_rr_N[cidx]);
            }
            if (tel.has_aero) {
                row("Downforce / Drag", "%.0f / %.0f N", tel.downforce_N[cidx], tel.drag_N[cidx]);
            }
            if (tel.has_pacejka) {
                row("alpha F / R", "%.2f / %.2f deg", tel.alpha_front_deg[cidx], tel.alpha_rear_deg[cidx]);
                row("kappa rear", "%.3f", tel.kappa_rear[cidx]);
            }
            if (state.comparison.valid()) {
                const double dt = apex::interpolate_at_distance(
                    state.comparison.s_m, state.comparison.delta_t_s, state.cursor_s_m
                );
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                ImGui::TextColored(state.palette.muted_text, "Delta t at s");
                ImGui::TableSetColumnIndex(1);
                ImGui::PushStyleColor(ImGuiCol_Text, dt <= 0.0 ? state.palette.gain_text : state.palette.loss_text);
                mono_text(state.mono_font, "%+.3f s", dt);
                ImGui::PopStyleColor();
            }
            ImGui::EndTable();
        }

        if (!state.session.tire_curves.empty()) {
            ImGui::Spacing();
            ImGui::TextColored(
                state.palette.muted_text,
                "Tire curves: %zu pts (%s)",
                state.session.tire_curves.size(),
                state.session.tire_curves_file.c_str()
            );
        }
        ImGui::End();
    }

    template <typename ColorFn>
    void draw_inline_gradient_legend(
        const char* left_label,
        const char* right_label,
        const char* suffix_label,
        const ImVec4& text_col,
        bool dark_plots,
        ColorFn color_at,
        float bar_width = 180.0f
    ) {
        ImGui::TextColored(text_col, "%s", left_label);
        ImGui::SameLine(0.0f, 8.0f);

        const float line_h = ImGui::GetTextLineHeight();
        const float bar_h = std::max(8.0f, line_h - 4.0f);
        const float y_off = (line_h - bar_h) * 0.5f;
        const ImVec2 base = ImGui::GetCursorScreenPos();
        const ImVec2 p0(base.x, base.y + y_off);
        const ImVec2 p1(base.x + bar_width, p0.y + bar_h);

        ImDrawList* dl = ImGui::GetWindowDrawList();
        constexpr int kSteps = 32;
        for (int i = 0; i < kSteps; ++i) {
            const float t0 = static_cast<float>(i) / static_cast<float>(kSteps);
            const float t1 = static_cast<float>(i + 1) / static_cast<float>(kSteps);
            const ImVec2 a(p0.x + t0 * bar_width, p0.y);
            const ImVec2 b(p0.x + t1 * bar_width, p1.y);
            const ImU32 c0 = ImGui::ColorConvertFloat4ToU32(color_at(static_cast<double>(t0)));
            const ImU32 c1 = ImGui::ColorConvertFloat4ToU32(color_at(static_cast<double>(t1)));
            dl->AddRectFilledMultiColor(a, b, c0, c1, c1, c0);
        }

        const ImU32 border_col = dark_plots ? IM_COL32(255, 255, 255, 70) : IM_COL32(30, 35, 45, 100);
        dl->AddRect(p0, p1, border_col, 1.0f, 0, 1.0f);

        ImGui::Dummy(ImVec2(bar_width, line_h));
        ImGui::SameLine(0.0f, 8.0f);
        ImGui::TextColored(text_col, "%s", right_label);
        if (suffix_label != nullptr && suffix_label[0] != '\0') {
            ImGui::SameLine(0.0f, 10.0f);
            ImGui::TextColored(text_col, "%s", suffix_label);
        }
    }

    void render_track_window(AppState& state) {
        const auto& txt = apex::ui_text();
        if (!ImGui::Begin(txt.win_track)) {
            ImGui::End();
            return;
        }
        if (state.session.runs.empty()) {
            ImGui::TextUnformatted("No track loaded.");
            ImGui::End();
            return;
        }

        const auto& tel = state.session.runs[static_cast<std::size_t>(state.cand_idx)].telemetry;
        double min_v = 0.0;
        double max_v = 0.0;
        double v_span = 1.0;
        if (!tel.v_kph.empty()) {
            const auto [min_v_it, max_v_it] = std::minmax_element(tel.v_kph.begin(), tel.v_kph.end());
            min_v = *min_v_it;
            max_v = *max_v_it;
            v_span = std::max(1e-6, max_v - min_v);
        }

        double min_g = 0.0;
        double max_g = 0.0;
        double g_span = 1.0;
        if (!tel.g_total.empty()) {
            const auto [min_g_it, max_g_it] = std::minmax_element(tel.g_total.begin(), tel.g_total.end());
            min_g = *min_g_it;
            max_g = *max_g_it;
            g_span = std::max(1e-6, max_g - min_g);
        }

        if (state.color_mode == TrackColorMode::Phase) {
            draw_swatch("Accel", state.palette.phase_accel);
            ImGui::SameLine(0.0f, 12.0f);
            draw_swatch("Brake", state.palette.phase_brake);
            ImGui::SameLine(0.0f, 12.0f);
            draw_swatch("Corner limit", state.palette.phase_corner);
            ImGui::SameLine(0.0f, 12.0f);
            draw_swatch("Top speed", state.palette.phase_top_speed);
        } else if (state.color_mode == TrackColorMode::GTotal) {
            char left_buf[48], right_buf[48], mid_buf[48];
            std::snprintf(left_buf, sizeof(left_buf), "%.2f G", min_g);
            std::snprintf(right_buf, sizeof(right_buf), "%.2f G", max_g);
            std::snprintf(mid_buf, sizeof(mid_buf), "(mid %.2f)", 0.5 * (min_g + max_g));
            draw_inline_gradient_legend(
                left_buf,
                right_buf,
                mid_buf,
                state.palette.muted_text,
                state.palette.dark_plots,
                [&](double t) { return apex::heat_color(t, state.palette.dark_plots); }
            );
        } else if (state.comparison.valid()) {
            const double max_abs = state.comparison.max_abs_delta_s;
            const double color_span = std::max(1e-6, max_abs);
            char left_buf[48], right_buf[48];
            std::snprintf(left_buf, sizeof(left_buf), "faster -%.3f s", max_abs);
            std::snprintf(right_buf, sizeof(right_buf), "+%.3f s slower", max_abs);
            draw_inline_gradient_legend(
                left_buf,
                right_buf,
                "(0.000 s mid)",
                state.palette.muted_text,
                state.palette.dark_plots,
                [&](double t) {
                    const double dt = (2.0 * t - 1.0) * max_abs;
                    return apex::delta_color(dt, color_span, state.palette.dark_plots);
                }
            );
        } else {
            ImGui::TextColored(
                state.palette.muted_text,
                "No reference run selected for Delta t (showing Phase)"
            );
        }

        if (state.reset_track_limits && tel.size() >= 2) {
            const auto [min_x_it, max_x_it] = std::minmax_element(tel.x_m.begin(), tel.x_m.end());
            const auto [min_y_it, max_y_it] = std::minmax_element(tel.y_m.begin(), tel.y_m.end());
            const double pad_x = std::max(5.0, (*max_x_it - *min_x_it) * 0.08);
            const double pad_y = std::max(5.0, (*max_y_it - *min_y_it) * 0.08);
            ImPlot::SetNextAxisLimits(ImAxis_X1, *min_x_it - pad_x, *max_x_it + pad_x, ImPlotCond_Always);
            ImPlot::SetNextAxisLimits(ImAxis_Y1, *min_y_it - pad_y, *max_y_it + pad_y, ImPlotCond_Always);
            state.reset_track_limits = false;
        }

        if (ImPlot::BeginPlot("##track_plot", ImVec2(-1.0f, -1.0f), ImPlotFlags_Equal | ImPlotFlags_NoLegend)) {
            ImPlot::SetupAxes("X [m]", "Y [m]");

            ImPlot::PushPlotClipRect();
            ImDrawList* dl = ImPlot::GetPlotDrawList();
            const ImU32 casing_col = ImGui::ColorConvertFloat4ToU32(state.palette.track_casing);

            for (std::size_t i = 0; i + 1 < tel.size(); ++i) {
                const ImVec2 p0 = ImPlot::PlotToPixels(tel.x_m[i], tel.y_m[i]);
                const ImVec2 p1 = ImPlot::PlotToPixels(tel.x_m[i + 1], tel.y_m[i + 1]);
                dl->AddLine(p0, p1, casing_col, 7.0f);
            }
            for (std::size_t i = 0; i + 1 < tel.size(); ++i) {
                ImVec4 col = phase_color(tel.phase[i], state.palette);
                if (state.color_mode == TrackColorMode::Speed) {
                    col = apex::heat_color((tel.v_kph[i] - min_v) / v_span, state.palette.dark_plots);
                } else if (state.color_mode == TrackColorMode::GTotal) {
                    col = apex::heat_color((tel.g_total[i] - min_g) / g_span, state.palette.dark_plots);
                } else if (state.color_mode == TrackColorMode::DeltaT && state.comparison.valid()) {
                    const double dt = apex::interpolate_at_distance(
                        state.comparison.s_m, state.comparison.delta_t_s, tel.s_m[i]
                    );
                    col = apex::delta_color(dt, state.comparison.max_abs_delta_s, state.palette.dark_plots);
                }
                const ImVec2 p0 = ImPlot::PlotToPixels(tel.x_m[i], tel.y_m[i]);
                const ImVec2 p1 = ImPlot::PlotToPixels(tel.x_m[i + 1], tel.y_m[i + 1]);
                dl->AddLine(p0, p1, ImGui::ColorConvertFloat4ToU32(col), 4.0f);
            }

            const ImVec2 sf = ImPlot::PlotToPixels(tel.x_m.front(), tel.y_m.front());
            dl->AddRectFilled(
                ImVec2(sf.x - 5.0f, sf.y - 5.0f),
                ImVec2(sf.x + 5.0f, sf.y + 5.0f),
                IM_COL32(255, 255, 255, 255)
            );
            dl->AddRect(
                ImVec2(sf.x - 5.0f, sf.y - 5.0f),
                ImVec2(sf.x + 5.0f, sf.y + 5.0f),
                casing_col,
                0.0f,
                0,
                2.0f
            );

            const std::size_t cidx = apex::find_nearest_index(tel.s_m, state.cursor_s_m);
            const ImVec2 cp = ImPlot::PlotToPixels(tel.x_m[cidx], tel.y_m[cidx]);
            dl->AddCircle(cp, 8.0f, ImGui::ColorConvertFloat4ToU32(state.palette.cursor), 0, 2.5f);
            dl->AddCircleFilled(cp, 3.5f, ImGui::ColorConvertFloat4ToU32(state.palette.cursor));
            ImPlot::PopPlotClipRect();

            if (ImPlot::IsPlotHovered() && ImGui::IsMouseDown(ImGuiMouseButton_Left) && !ImGui::IsMouseDragging(ImGuiMouseButton_Left, 4.0f)) {
                const ImPlotPoint mp = ImPlot::GetPlotMousePos();
                const std::size_t nearest = apex::find_nearest_2d(tel.x_m, tel.y_m, mp.x, mp.y);
                state.cursor_s_m = tel.s_m[nearest];
            }
            ImPlot::EndPlot();
        }

        ImGui::End();
    }

    void render_gg_window(AppState& state) {
        const auto& txt = apex::ui_text();
        if (!ImGui::Begin(txt.win_gg)) {
            ImGui::End();
            return;
        }
        if (state.session.runs.empty()) {
            ImGui::TextUnformatted("No data loaded.");
            ImGui::End();
            return;
        }

        const auto& tel = state.session.runs[static_cast<std::size_t>(state.cand_idx)].telemetry;
        const bool has_ref = state.comparison.valid();

        if (state.reset_gg_limits) {
            double max_g = 2.0;
            for (std::size_t i = 0; i < tel.size(); ++i) {
                max_g = std::max(max_g, std::max(std::abs(tel.g_lat[i]), std::abs(tel.g_long[i])));
            }
            if (has_ref) {
                const auto& rtel = state.session.runs[static_cast<std::size_t>(state.ref_idx)].telemetry;
                for (std::size_t i = 0; i < rtel.size(); ++i) {
                    max_g = std::max(max_g, std::max(std::abs(rtel.g_lat[i]), std::abs(rtel.g_long[i])));
                }
            }
            const double lim = std::ceil(max_g * 2.0) * 0.5 + 0.15;
            ImPlot::SetNextAxisLimits(ImAxis_X1, -lim, lim, ImPlotCond_Always);
            ImPlot::SetNextAxisLimits(ImAxis_Y1, -lim, lim, ImPlotCond_Always);
            state.reset_gg_limits = false;
        }

        if (ImPlot::BeginPlot("##gg_plot", ImVec2(-1.0f, -1.0f), ImPlotFlags_Equal)) {
            ImPlot::SetupAxes("Lateral G", "Longitudinal G");

            ImPlot::PushPlotClipRect();
            ImDrawList* dl = ImPlot::GetPlotDrawList();
            const ImVec2 center = ImPlot::PlotToPixels(0.0, 0.0);
            const ImU32 ring_col = state.palette.dark_plots ? IM_COL32(72, 77, 86, 150) : IM_COL32(180, 186, 196, 180);
            for (double r_g = 0.5; r_g <= 4.0; r_g += 0.5) {
                const ImVec2 edge = ImPlot::PlotToPixels(r_g, 0.0);
                const float px_r = std::abs(edge.x - center.x);
                dl->AddCircle(center, px_r, ring_col, 64, 1.0f);
            }
            ImPlot::PopPlotClipRect();

            if (has_ref) {
                const auto& rtel = state.session.runs[static_cast<std::size_t>(state.ref_idx)].telemetry;
                ImPlot::PlotScatter(
                    "Reference",
                    rtel.g_lat.data(),
                    static_cast<int>(rtel.size())
                );
            }

            ImPlot::PlotScatter(
                "Candidate",
                tel.g_lat.data(),
                tel.g_long.data(),
                static_cast<int>(tel.size())
            );

            const std::size_t cidx = apex::find_nearest_index(tel.s_m, state.cursor_s_m);
            ImPlot::PushPlotClipRect();
            const ImVec2 cp = ImPlot::PlotToPixels(tel.g_lat[cidx], tel.g_long[cidx]);
            dl->AddCircleFilled(cp, 5.5f, ImGui::ColorConvertFloat4ToU32(state.palette.cursor));
            dl->AddCircle(cp, 6.5f, IM_COL32(255, 255, 255, 220), 0, 1.5f);
            ImPlot::PopPlotClipRect();

            if (ImPlot::IsPlotHovered() && ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
                const ImPlotPoint mp = ImPlot::GetPlotMousePos();
                const std::size_t nearest = apex::find_nearest_2d(tel.g_lat, tel.g_long, mp.x, mp.y);
                state.cursor_s_m = tel.s_m[nearest];
            }
            ImPlot::EndPlot();
        }

        ImGui::End();
    }

    void sync_cursor_from_plot(AppState& state, double max_s) {
        if (ImPlot::IsPlotHovered() && !ImGui::IsMouseDragging(ImGuiMouseButton_Left, 3.0f)) {
            const ImPlotPoint mp = ImPlot::GetPlotMousePos();
            state.cursor_s_m = std::clamp(mp.x, 0.0, max_s);
        }
    }

    void render_channels_window(AppState& state) {
        const auto& txt = apex::ui_text();
        if (!ImGui::Begin(txt.win_channels)) {
            ImGui::End();
            return;
        }
        if (state.session.runs.empty()) {
            ImGui::TextUnformatted("No channels loaded.");
            ImGui::End();
            return;
        }

        const auto& cand = state.session.runs[static_cast<std::size_t>(state.cand_idx)];
        const auto& tel = cand.telemetry;
        const double max_s = std::max(1.0, tel.total_length_m);

        if (state.reset_x_limits) {
            state.x_min = 0.0;
            state.x_max = max_s;
            state.reset_x_limits = false;
        }

        if (ImPlot::BeginPlot("Speed##ch_speed", ImVec2(-1.0f, 195.0f))) {
            ImPlot::SetupAxes("Distance [m]", "Speed [km/h]");
            ImPlot::SetupAxisLinks(ImAxis_X1, &state.x_min, &state.x_max);
            ImPlot::SetupLegend(ImPlotLocation_NorthEast);
            ImPlot::PlotLine(
                cand.label.c_str(),
                tel.s_m.data(),
                tel.v_kph.data(),
                static_cast<int>(tel.size()),
                line_spec(state.palette.trace_primary, 2.2f)
            );
                if (state.comparison.valid()) {
                    const auto& ref = state.session.runs[static_cast<std::size_t>(state.ref_idx)];
                    ImPlot::PlotLine(
                        (ref.label + " (ref)").c_str(),
                        state.comparison.s_m.data(),
                        state.comparison.ref_v_kph.data(),
                        static_cast<int>(state.comparison.s_m.size()),
                        line_spec(state.palette.trace_ref, 1.6f)
                    );
            }
            ImPlot::DragLineX(0, &state.cursor_s_m, state.palette.cursor, 1.5f);
            sync_cursor_from_plot(state, max_s);
            ImPlot::EndPlot();
        }

        if (state.comparison.valid()) {
            if (ImPlot::BeginPlot("Cumulative Delta t (cand - ref)##ch_dt", ImVec2(-1.0f, 165.0f))) {
                ImPlot::SetupAxes("Distance [m]", "Delta t [s]");
                ImPlot::SetupAxisLinks(ImAxis_X1, &state.x_min, &state.x_max);
                 ImPlot::PlotLine(
                    "Delta t",
                    state.comparison.s_m.data(),
                    state.comparison.delta_t_s.data(),
                    static_cast<int>(state.comparison.s_m.size()),
                    line_spec(state.palette.trace_delta, 2.0f)
                );
                ImPlot::DragLineX(1, &state.cursor_s_m, state.palette.cursor, 1.5f);
                sync_cursor_from_plot(state, max_s);
                ImPlot::EndPlot();
            }
        }

        if (ImPlot::BeginPlot("Accelerations##ch_g", ImVec2(-1.0f, 175.0f))) {
            ImPlot::SetupAxes("Distance [m]", "Accel [G]");
            ImPlot::SetupAxisLinks(ImAxis_X1, &state.x_min, &state.x_max);
            ImPlot::SetupLegend(ImPlotLocation_NorthEast);
            ImPlot::PlotLine("g_long", tel.s_m.data(), tel.g_long.data(), static_cast<int>(tel.size()), line_spec(state.palette.trace_long, 1.8f));
            ImPlot::PlotLine("g_lat", tel.s_m.data(), tel.g_lat.data(), static_cast<int>(tel.size()), line_spec(state.palette.trace_lat, 1.8f));
            ImPlot::DragLineX(2, &state.cursor_s_m, state.palette.cursor, 1.5f);
            sync_cursor_from_plot(state, max_s);
            ImPlot::EndPlot();
        }

        if (tel.has_wheel_loads) {
            if (ImPlot::BeginPlot("Wheel vertical loads (Fz)##ch_fz", ImVec2(-1.0f, 185.0f))) {
                ImPlot::SetupAxes("Distance [m]", "Force [N]");
                ImPlot::SetupAxisLinks(ImAxis_X1, &state.x_min, &state.x_max);
                ImPlot::SetupLegend(ImPlotLocation_NorthEast);
                ImPlot::PlotLine("FL", tel.s_m.data(), tel.fz_fl_N.data(), static_cast<int>(tel.size()), line_spec(state.palette.trace_fz_fl, 1.6f));
                ImPlot::PlotLine("FR", tel.s_m.data(), tel.fz_fr_N.data(), static_cast<int>(tel.size()), line_spec(state.palette.trace_fz_fr, 1.6f));
                ImPlot::PlotLine("RL", tel.s_m.data(), tel.fz_rl_N.data(), static_cast<int>(tel.size()), line_spec(state.palette.trace_fz_rl, 1.6f));
                ImPlot::PlotLine("RR", tel.s_m.data(), tel.fz_rr_N.data(), static_cast<int>(tel.size()), line_spec(state.palette.trace_fz_rr, 1.6f));
                ImPlot::DragLineX(3, &state.cursor_s_m, state.palette.cursor, 1.5f);
                sync_cursor_from_plot(state, max_s);
                ImPlot::EndPlot();
            }
        }

        if (tel.has_aero) {
            if (ImPlot::BeginPlot("Aerodynamic loads##ch_aero", ImVec2(-1.0f, 170.0f))) {
                ImPlot::SetupAxes("Distance [m]", "Force [N]");
                ImPlot::SetupAxisLinks(ImAxis_X1, &state.x_min, &state.x_max);
                ImPlot::SetupLegend(ImPlotLocation_NorthEast);
                ImPlot::PlotLine("Downforce", tel.s_m.data(), tel.downforce_N.data(), static_cast<int>(tel.size()), line_spec(state.palette.trace_df, 1.9f));
                ImPlot::PlotLine("Drag", tel.s_m.data(), tel.drag_N.data(), static_cast<int>(tel.size()), line_spec(state.palette.trace_drag, 1.9f));
                ImPlot::DragLineX(4, &state.cursor_s_m, state.palette.cursor, 1.5f);
                sync_cursor_from_plot(state, max_s);
                ImPlot::EndPlot();
            }
        }

        if (tel.has_pacejka) {
            if (ImPlot::BeginPlot("Pacejka slip angles##ch_slip", ImVec2(-1.0f, 170.0f))) {
                ImPlot::SetupAxes("Distance [m]", "Angle [deg]");
                ImPlot::SetupAxisLinks(ImAxis_X1, &state.x_min, &state.x_max);
                ImPlot::SetupLegend(ImPlotLocation_NorthEast);
                ImPlot::PlotLine("alpha_front", tel.s_m.data(), tel.alpha_front_deg.data(), static_cast<int>(tel.size()), line_spec(state.palette.trace_alpha_f, 1.8f));
                ImPlot::PlotLine("alpha_rear", tel.s_m.data(), tel.alpha_rear_deg.data(), static_cast<int>(tel.size()), line_spec(state.palette.trace_alpha_r, 1.8f));
                ImPlot::DragLineX(5, &state.cursor_s_m, state.palette.cursor, 1.5f);
                sync_cursor_from_plot(state, max_s);
                ImPlot::EndPlot();
            }
        }

        ImGui::End();
    }

    void render_tire_curves_window(AppState& state) {
        const auto& txt = apex::ui_text();
        if (!ImGui::Begin(txt.win_tires)) {
            ImGui::End();
            return;
        }

        if (state.session.tire_curves.empty()) {
            ImGui::TextUnformatted("No tire_curves_*.csv loaded from engine/output/.");
            ImGui::End();
            return;
        }

        std::set<std::string> axle_set;
        std::set<std::string> mode_set;
        for (const auto& pt : state.session.tire_curves) {
            axle_set.insert(pt.axle);
            mode_set.insert(pt.mode);
        }
        std::vector<std::string> axles(axle_set.begin(), axle_set.end());
        std::vector<std::string> modes(mode_set.begin(), mode_set.end());

        state.tire_axle_idx = std::clamp(state.tire_axle_idx, 0, static_cast<int>(axles.size()) - 1);
        state.tire_mode_idx = std::clamp(state.tire_mode_idx, 0, static_cast<int>(modes.size()) - 1);

        ImGui::SetNextItemWidth(160.0f);
        if (ImGui::BeginCombo("Axle", axles[static_cast<std::size_t>(state.tire_axle_idx)].c_str())) {
            for (std::size_t i = 0; i < axles.size(); ++i) {
                if (ImGui::Selectable(axles[i].c_str(), static_cast<int>(i) == state.tire_axle_idx)) {
                    state.tire_axle_idx = static_cast<int>(i);
                }
            }
            ImGui::EndCombo();
        }
        ImGui::SameLine(0.0f, 16.0f);
        ImGui::SetNextItemWidth(220.0f);
        if (ImGui::BeginCombo("Sweep mode", modes[static_cast<std::size_t>(state.tire_mode_idx)].c_str())) {
            for (std::size_t i = 0; i < modes.size(); ++i) {
                if (ImGui::Selectable(modes[i].c_str(), static_cast<int>(i) == state.tire_mode_idx)) {
                    state.tire_mode_idx = static_cast<int>(i);
                }
            }
            ImGui::EndCombo();
        }

        const std::string& active_axle = axles[static_cast<std::size_t>(state.tire_axle_idx)];
        const std::string& active_mode = modes[static_cast<std::size_t>(state.tire_mode_idx)];

        std::map<int, std::vector<const apex::TireCurvePoint*>> by_fz;
        double alpha_span = 0.0;
        double kappa_span = 0.0;
        for (const auto& pt : state.session.tire_curves) {
            if (pt.axle == active_axle && pt.mode == active_mode) {
                by_fz[static_cast<int>(std::llround(pt.fz_N))].push_back(&pt);
                alpha_span = std::max(alpha_span, std::abs(pt.alpha_deg));
                kappa_span = std::max(kappa_span, std::abs(pt.kappa));
            }
        }

        const bool use_kappa_x = (kappa_span > 1e-4 && alpha_span <= 1e-4);

        if (ImPlot::BeginPlot("Pacejka Magic Formula curves##tire_plot", ImVec2(-1.0f, -1.0f))) {
            ImPlot::SetupAxes(
                use_kappa_x ? "Slip ratio (kappa)" : "Slip angle (alpha) [deg]",
                use_kappa_x ? "Longitudinal force Fx [N]" : "Lateral force Fy [N]"
            );
            ImPlot::SetupLegend(ImPlotLocation_NorthWest);

            for (auto& [fz_key, pts] : by_fz) {
                std::vector<double> xs;
                std::vector<double> ys;
                xs.reserve(pts.size());
                ys.reserve(pts.size());
                for (const auto* pt : pts) {
                    xs.push_back(use_kappa_x ? pt->kappa : pt->alpha_deg);
                    ys.push_back(use_kappa_x ? pt->fx_N : pt->fy_N);
                }
                char label[64];
                std::snprintf(label, sizeof(label), "Fz = %d N", fz_key);
                ImPlot::PlotLine(label, xs.data(), ys.data(), static_cast<int>(xs.size()));
            }
            ImPlot::EndPlot();
        }

        ImGui::End();
    }

    void render_solver_window(AppState& state) {
        const auto& txt = apex::ui_text();
        if (!ImGui::Begin(txt.win_solver)) {
            ImGui::End();
            return;
        }

        const std::filesystem::path repo_dir(APEXBENCH_REPO_DIR);

        ImGui::SeparatorText("Input files");
        ImGui::TextColored(state.palette.muted_text, "Vehicle JSON");
        const std::string veh_preview = state.selected_vehicle_path.empty()
        ? "Select vehicle..."
        : apex::path_to_utf8(state.selected_vehicle_path.filename());

        ImGui::SetNextItemWidth(-90.0f);
        if (ImGui::BeginCombo("##solver_veh", veh_preview.c_str())) {
            for (const auto& p : state.vehicle_files) {
                const std::string name = apex::path_to_utf8(p.filename());
                const bool selected = (p == state.selected_vehicle_path);
                if (ImGui::Selectable(name.c_str(), selected)) {
                    state.selected_vehicle_path = p;
                }
            }
            ImGui::EndCombo();
        }

        ImGui::SameLine();
        if (ImGui::Button("Browse...##veh", ImVec2(-1.0f, 0.0f))) {
            const auto p = apex::open_json_dialog(
                "Open vehicle JSON",
                repo_dir / "engine" / "data" / "vehicles"
            );
            if (p) state.selected_vehicle_path = *p;
        }

        ImGui::Spacing();
        ImGui::TextColored(state.palette.muted_text, "Track JSON");
        const std::string trk_preview = state.selected_track_path.empty()
        ? "Select track..."
        : apex::path_to_utf8(state.selected_track_path.filename());

        ImGui::SetNextItemWidth(-90.0f);
        if (ImGui::BeginCombo("##solver_trk", trk_preview.c_str())) {
            for (const auto& p : state.track_files) {
                const std::string name = apex::path_to_utf8(p.filename());
                const bool selected = (p == state.selected_track_path);
                if (ImGui::Selectable(name.c_str(), selected)) {
                    state.selected_track_path = p;
                }
            }
            ImGui::EndCombo();
        }

        ImGui::SameLine();
        if (ImGui::Button("Browse...##trk", ImVec2(-1.0f, 0.0f))) {
            const auto p = apex::open_json_dialog(
                "Open track JSON",
                repo_dir / "engine" / "data" / "tracks"
            );
            if (p) state.selected_track_path = *p;
        }

        if (ImGui::Button("Rescan data folders")) {
            refresh_asset_lists(state);
        }

        ImGui::Spacing();
        ImGui::SeparatorText("Model settings");
        static constexpr const char* kModels[] = { "Point mass (3-pass)", "Load transfer (3-pass)" };
        ImGui::TextColored(state.palette.muted_text, "Solver model");
        ImGui::SetNextItemWidth(-1.0f);
        ImGui::Combo("##solver_model", &state.solver_model_idx, kModels, 2);

        ImGui::Spacing();
        ImGui::TextColored(state.palette.muted_text, "Target step ds [m]");
        ImGui::SetNextItemWidth(-1.0f);
        if (ImGui::InputDouble("##solver_ds", &state.target_ds_m, 0.25, 1.0, "%.2f")) {
            state.target_ds_m = std::clamp(state.target_ds_m, 0.05, 20.0);
        }

        ImGui::Checkbox("Append as new run", &state.append_live_run);

        ImGui::Spacing();
        ImGui::PushStyleColor(ImGuiCol_Button, state.palette.phase_corner);
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 1.0f, 1.0f, 1.0f));
        if (ImGui::Button("Run Simulation (F6)", ImVec2(-1.0f, 32.0f))) {
            run_solver_from_ui(state);
        }
        ImGui::PopStyleColor(2);

        if (!state.solver_status.empty()) {
            ImGui::Spacing();
            ImGui::TextColored(
                state.solver_status_is_error ? state.palette.loss_text : state.palette.gain_text,
                "%s",
                state.solver_status.c_str()
            );
        }

        if (state.last_artifact.valid) {
            const auto& art = state.last_artifact;
            const auto& sim = art.result.summary;
            ImGui::Spacing();
            ImGui::SeparatorText("Last live run");
            if (ImGui::BeginTable("live_tbl", 2, ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_SizingStretchProp)) {
                auto row = [&](const char* label, const char* fmt, auto... args) {
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0);
                    ImGui::TextColored(state.palette.muted_text, "%s", label);
                    ImGui::TableSetColumnIndex(1);
                    mono_text(state.mono_font, fmt, args...);
                };
                row("Vehicle", "%s", art.vehicle.name.c_str());
                row("Track", "%s", art.track.name.c_str());
                row("Length / nodes", "%.2f m / %zu", art.geometry.total_length_m, art.geometry.points.size());
                if (art.track.closed_loop) {
                    row("Closure error", "%.3e m", art.geometry.closure_error_m);
                }
                row("Lap time", "%.3f s", sim.lap_time_s);
                row("Solve time", "%.1f ms", art.elapsed_ms);
                row("Wheel lift", "%zu", sim.wheel_lift_events);
                row("Aero non-conv", "%zu", sim.aero_non_converged_events);
                if (art.vehicle.tire_model == apexbench::TireModelType::PacejkaCombined) {
                    row("Tire saturated", "%zu", sim.tire_saturated_events);
                }
                ImGui::EndTable();
            }

            ImGui::Spacing();
            ImGui::SeparatorText("Export live run");
            if (ImGui::Button("Save Telemetry CSV...", ImVec2(-1.0f, 0.0f))) {
                save_live_telemetry_dialog(state);
            }
            if (ImGui::Button("Save Summary JSON...", ImVec2(-1.0f, 0.0f))) {
                const auto out_path = apex::save_json_dialog(
                    "Save summary JSON",
                    state.output_dir,
                    "summary_live.json"
                );
                if (out_path) {
                    try {
                        apexbench::write_summary_json(*out_path, art.vehicle, art.track, art.geometry, art.result, art.target_ds_m);
                        state.solver_status = "Saved summary: " + apex::path_to_utf8(out_path->filename());
                        state.solver_status_is_error = false;
                    } catch (const std::exception& ex) {
                        state.solver_status = std::string("Save failed: ") + ex.what();
                        state.solver_status_is_error = true;
                    }
                }
            }
            if (ImGui::Button("Save Track CSV...", ImVec2(-1.0f, 0.0f))) {
                const auto out_path = apex::save_csv_dialog(
                    "Save discretized track CSV",
                    state.output_dir,
                    "track_live.csv"
                );
                if (out_path) {
                    try {
                        apexbench::write_track_csv(*out_path, art.geometry);
                        state.solver_status = "Saved track: " + apex::path_to_utf8(out_path->filename());
                        state.solver_status_is_error = false;
                    } catch (const std::exception& ex) {
                        state.solver_status = std::string("Save failed: ") + ex.what();
                        state.solver_status_is_error = true;
                    }
                }
            }

            if (art.vehicle.tire_model == apexbench::TireModelType::PacejkaCombined) {
                if (ImGui::Button("Save Tire Curves CSV...", ImVec2(-1.0f, 0.0f))) {
                    const auto out_path = apex::save_csv_dialog(
                        "Save Pacejka tire curves CSV",
                        state.output_dir,
                        "tire_curves_live.csv"
                    );
                    if (out_path) {
                        try {
                            apexbench::export_tire_curves_csv(*out_path, art.vehicle);
                            state.solver_status = "Saved curves: " + apex::path_to_utf8(out_path->filename());
                            state.solver_status_is_error = false;
                        } catch (const std::exception& ex) {
                            state.solver_status = std::string("Save failed: ") + ex.what();
                            state.solver_status_is_error = true;
                        }
                    }
                }
            }
        }

        ImGui::End();
    }
}

int main(int, char**) {
    if (!glfwInit()) {
        std::fprintf(stderr, "Failed to initialize GLFW.\n");
        return 1;
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_SAMPLES, 4);

    GLFWwindow* window = glfwCreateWindow(1480, 900, apex::ui_text().app_title, nullptr, nullptr);
    if (!window) {
        std::fprintf(stderr, "Failed to create GLFW window.\n");
        glfwTerminate();
        return 1;
    }

    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImPlot::CreateContext();

    ImGuiIO& io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
    io.IniFilename = "apexbench_desktop.ini";

    const std::string ui_font_path = "C:\\Windows\\Fonts\\segoeui.ttf";
    const std::string mono_font_path = "C:\\Windows\\Fonts\\consola.ttf";
    if (std::filesystem::exists(ui_font_path)) {
        io.Fonts->AddFontFromFileTTF(ui_font_path.c_str(), 16.0f);
    } else {
        io.Fonts->AddFontDefault();
    }

    AppState state{};
    if (std::filesystem::exists(mono_font_path)) {
        state.mono_font = io.Fonts->AddFontFromFileTTF(mono_font_path.c_str(), 14.5f);
    }
    state.palette = apex::apply_theme(state.theme);

    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init("#version 130");

    state.output_dir = (std::filesystem::path(APEXBENCH_REPO_DIR) / "engine" / "output").string();
    reload_session(state);

    if (std::filesystem::exists(io.IniFilename)) {
        state.reset_dock_layout = false;
    }

    while (!glfwWindowShouldClose(window)) {
        glfwPollEvents();

        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        if (ImGui::IsKeyPressed(ImGuiKey_F5, false)) {
            reload_session(state);
            refresh_asset_lists(state);
        }

        if (ImGui::IsKeyPressed(ImGuiKey_F5, false)) {
          refresh_asset_lists(state);
        }
        if (ImGui::IsKeyPressed(ImGuiKey_F6, false)) {
            run_solver_from_ui(state);
        }

        const ImGuiViewport* viewport = ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(viewport->WorkPos);
        ImGui::SetNextWindowSize(viewport->WorkSize);
        ImGui::SetNextWindowViewport(viewport->ID);

        const ImGuiWindowFlags host_flags =
            ImGuiWindowFlags_MenuBar | ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoResize |
            ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoBringToFrontOnFocus | ImGuiWindowFlags_NoNavFocus;

        ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(8.0f, 6.0f));
        ImGui::Begin("##MainDockHost", nullptr, host_flags);
        ImGui::PopStyleVar(3);

        render_menu_and_toolbar(state, window);

        const ImGuiID dockspace_id = ImGui::GetID("ApexBenchDockSpace");
        if (state.reset_dock_layout) {
            build_default_layout(dockspace_id, ImGui::GetContentRegionAvail());
            state.reset_dock_layout = false;
        }
        ImGui::DockSpace(dockspace_id, ImVec2(0.0f, 0.0f), ImGuiDockNodeFlags_None);
        ImGui::End();

        render_session_window(state);
        render_solver_window(state);
        render_track_window(state);
        render_gg_window(state);
        render_channels_window(state);
        render_tire_curves_window(state);

        ImGui::Render();
        int display_w = 0;
        int display_h = 0;
        glfwGetFramebufferSize(window, &display_w, &display_h);
        glViewport(0, 0, display_w, display_h);
        glClearColor(state.palette.clear_bg.x, state.palette.clear_bg.y, state.palette.clear_bg.z, state.palette.clear_bg.w);
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(window);
    }

    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImPlot::DestroyContext();
    ImGui::DestroyContext();
    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}

