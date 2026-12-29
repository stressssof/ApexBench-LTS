#include "panels/panels.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <limits>
#include <string>
#include <system_error>
#include <vector>

#include "imgui.h"
#include "implot.h"

#include "apexbench/io.hpp"
#include "apexbench/sweep.hpp"
#include "apexbench/types.hpp"
#include "app_actions.hpp"
#include "file_dialog.hpp"
#include "strings.hpp"
#include "ui_helpers.hpp"

namespace apex {

    namespace {

        constexpr const char* kSecondaryMetrics[] = {
            "Peak |gLat| [G]",
            "Max Speed [kph]",
            "Peak Brake [G]",
            "Understeer [%]",
            "Oversteer [%]"
        };

        std::string sanitize_filename_part(const std::string& raw, const char* fallback) {
            std::string out;
            out.reserve(raw.size());
            for (const char ch : raw) {
                const unsigned char u = static_cast<unsigned char>(ch);
                if (std::isalnum(u) || ch == '_' || ch == '-') {
                    out.push_back(ch);
                } else if (!out.empty() && out.back() != '_') {
                    out.push_back('_');
                }
            }
            while (!out.empty() && out.back() == '_') {
                out.pop_back();
            }
            return out.empty() ? std::string(fallback) : out;
        }

        std::filesystem::path default_repo_subdir(const char* rel_sub) {
            const std::filesystem::path repo_dir(APEXBENCH_REPO_DIR);
            const std::filesystem::path p = repo_dir / rel_sub;
            std::error_code ec;
            if (std::filesystem::exists(p, ec) && std::filesystem::is_directory(p, ec)) {
                return p;
            }
            return repo_dir;
        }

        std::filesystem::path default_export_dir(const AppState& state) {
            if (!state.output_dir.empty()) {
                const std::filesystem::path p(state.output_dir);
                std::error_code ec;
                if (std::filesystem::exists(p, ec) && std::filesystem::is_directory(p, ec)) {
                    return p;   
                }
            }
            return default_repo_subdir("engine/output");
        }

        void ensure_default_paths(AppState& state) {
            if (state.vehicle_files.empty() || state.track_files.empty()) {
                refresh_asset_lists(state);
            }
            SweepUiState& ui = state.sweep_ui;
            if (!ui.use_editor_vehicle && ui.vehicle_path.empty()) {
                if (!state.selected_vehicle_path.empty()) {
                    ui.vehicle_path = state.selected_vehicle_path;
                } else if (!state.vehicle_files.empty()) {
                    ui.vehicle_path = state.vehicle_files.front();
                }
            }
            if (!ui.use_editor_track && ui.track_path.empty()) {
                if (!state.selected_track_path.empty()) {
                    ui.track_path = state.selected_track_path;
                } else if (!state.track_files.empty()) {
                    ui.track_path = state.track_files.front();
                }
            }
        }

        bool load_selected_vehicle(
            const AppState& state,
            apexbench::VehicleConfig& out,
            std::string& out_label,
            std::string& out_err
        ) {
            const SweepUiState& ui = state.sweep_ui;
            if (ui.use_editor_vehicle) {
                if (!state.vehicle_editor_loaded) {
                    out_err = "Vehicle Editor has no loaded vehicle.";
                    return false;
                }
                out = state.editor_vehicle;
                out_label = state.editor_vehicle.name + " [Vehicle Editor]";
                return true;
            }
            if (ui.vehicle_path.empty()) {
                out_err = "Select a vehicle JSON file.";
                return false;
            }
            try {
                out = apexbench::load_vehicle_json(ui.vehicle_path);
                out_label = out.name + " [" + path_to_utf8(ui.vehicle_path.filename()) + "]";
                return true;
            } catch (const std::exception& ex) {
                out_err = std::string("Vehicle load error: ") + ex.what();
                return false;
            }
        }

        bool load_selected_track(
            const AppState& state,
            apexbench::TrackConfig& out,
            std::string& out_label,
            std::string& out_err
        ) {
            const SweepUiState& ui = state.sweep_ui;
            if (ui.use_editor_track) {
                if (!state.track_editor_loaded || state.editor_track.segments.empty()) {
                    out_err = "Track Editor has no loaded track.";
                    return false;
                }
                out = state.editor_track;
                out_label = state.editor_track.name + " [Track Editor]";
                return true;
            }
            if (ui.track_path.empty()) {
                out_err = "Select a track JSON file.";
                return false;
            }
            try {
                out = apexbench::load_track_json(ui.track_path);
                out_label = out.name + " [" + path_to_utf8(ui.track_path.filename()) + "]";
                return true;
            } catch (const std::exception& ex) {
                out_err = std::string("Track load error: ") + ex.what();
                return false;
            }
        }

        void apply_auto_range(AppState& state) {
            const auto params = apexbench::all_sweep_parameters();
            SweepUiState& ui = state.sweep_ui;
            ui.param_idx = std::clamp(ui.param_idx, 0, static_cast<int>(params.size()) - 1);
            const auto& info = params[static_cast<std::size_t>(ui.param_idx)];

            apexbench::VehicleConfig veh{};
            std::string label;
            std::string err;
            if (!load_selected_vehicle(state, veh, label, err)) {
                return;
            }
            try {
                double lo = 0.0;
                double hi = 0.0;
                apexbench::suggested_sweep_range(veh, info.param, lo, hi);
                ui.min_value = lo;
                ui.max_value = hi;
                ui.range_initialized = true;
            } catch (const std::exception&) {

            }
        }

        double secondary_metric_value(const apexbench::SimulationSummary& s, int metric_idx) {
            switch (metric_idx) {
                case 1: return s.max_speed_kph;
                case 2: return s.peak_brake_g;
                case 3: return s.understeer_limit_fraction * 100.0;
                case 4: return s.oversteer_limit_fraction * 100.0;
                default: return s.peak_lat_g;
            }
        }

        void run_sweep_from_ui(AppState& state) {
            SweepUiState& ui = state.sweep_ui;
            const auto params = apexbench::all_sweep_parameters();
            ui.param_idx = std::clamp(ui.param_idx, 0, static_cast<int>(params.size()) - 1);
            const auto& info = params[static_cast<std::size_t>(ui.param_idx)];

            apexbench::VehicleConfig veh{};
            apexbench::TrackConfig trk{};
            std::string v_label;
            std::string t_label;
            std::string err;
            if (!load_selected_vehicle(state, veh, v_label, err)) {
                ui.status = err;
                ui.status_is_error = true;
                return;
            }
            if (!load_selected_track(state, trk, t_label, err)) {
                ui.status = err;
                ui.status_is_error = true;
                return;
            }

            apexbench::Sweep1DConfig cfg{};
            cfg.parameter = info.param;
            cfg.min_value = ui.min_value;
            cfg.max_value = ui.max_value;
            cfg.steps = static_cast<std::size_t>(std::clamp(ui.steps, 2, 101));
            cfg.model = (ui.model_idx == 0)
                ? apexbench::SolverModel::PointMass
                : apexbench::SolverModel::LoadTransfer;
            cfg.target_ds_m = std::clamp(ui.target_ds_m, 0.25, 10.0);

            try {
                ui.result = apexbench::run_sweep_1d(veh, trk, cfg);
                ui.base_vehicle = veh;
                ui.has_result = true;
                ui.selected_row_idx = static_cast<int>(ui.result.best_index);
                const auto& best = ui.result.points[ui.result.best_index];
                char msg[192]{};
                std::snprintf(
                    msg,
                    sizeof(msg),
                    "Done (%zu/%zu valid). Best: %.4f %s -> %.3f s (%+.3f s vs base).",
                    ui.result.valid_count,
                    ui.result.points.size(),
                    best.value,
                    ui.result.parameter_unit.c_str(),
                    best.lap_time_s,
                    best.delta_lap_time_s
                );
                ui.status = msg;
                ui.status_is_error = false;
            } catch (const std::exception& ex) {
                ui.status = std::string("Sweep error: ") + ex.what();
                ui.status_is_error = true;
            }
        }

        void apply_sweep_point_to_editor(AppState& state, std::size_t pt_idx) {
            SweepUiState& ui = state.sweep_ui;
            if (!ui.has_result || pt_idx >= ui.result.points.size()) {
                return;
            }
            const apexbench::SweepPointResult& pt = ui.result.points[pt_idx];
            if (!pt.ok) {
                ui.status = "Cannot apply a failed sweep point.";
                ui.status_is_error = true;
            return;
            }
            try {
                apexbench::VehicleConfig updated = ui.base_vehicle;
                apexbench::apply_sweep_parameter(updated, ui.result.parameter, pt.value);
                state.editor_vehicle = std::move(updated);
                state.editor_vehicle_path.clear();
                state.vehicle_editor_loaded = true;
                state.vehicle_editor_dirty = true;

                char msg[192]{};
                std::snprintf(
                    msg,
                    sizeof(msg),
                    "Applied %s = %.4f %s to Vehicle Editor (predicted %.3f s). Use Save As... to write JSON.",
                    ui.result.parameter_id.c_str(),
                    pt.value,
                    ui.result.parameter_unit.c_str(),
                    pt.lap_time_s
                );
                state.editor_status = msg;
                state.editor_status_is_error = false;
                ui.status = msg;
                ui.status_is_error = false;
            } catch (const std::exception& ex) {
                ui.status = std::string("Apply error: ") + ex.what();
                ui.status_is_error = true;
            }
        }

        void draw_sweep_plots(AppState& state) {
            SweepUiState& ui = state.sweep_ui;
            const apexbench::Sweep1DResult& res = ui.result;

            std::vector<double> xs;
            std::vector<double> ys_lap;
            std::vector<double> ys_sec;
            std::vector<std::size_t> orig_idx;
            xs.reserve(res.points.size());
            ys_lap.reserve(res.points.size());
            ys_sec.reserve(res.points.size());
            orig_idx.reserve(res.points.size());

            for (std::size_t i = 0; i < res.points.size(); ++i) {
                const auto& pt = res.points[i];
                if (!pt.ok) {
                    continue;
                }
                xs.push_back(pt.value);
                ys_lap.push_back(pt.lap_time_s);
                ys_sec.push_back(secondary_metric_value(pt.summary, ui.secondary_metric_idx));
                orig_idx.push_back(i);
            }

            if (xs.empty()) {
                ImGui::TextColored(state.palette.loss_text, "No valid sweep points to plot.");
                return;
            }

            const auto [x_min_it, x_max_it] = std::minmax_element(xs.begin(), xs.end());
            const double x_span = std::max(1e-6, *x_max_it - *x_min_it);
            const double x_lo = *x_min_it - x_span * 0.06;
            const double x_hi = *x_max_it + x_span * 0.06;

            const auto [t_min_it, t_max_it] = std::minmax_element(ys_lap.begin(), ys_lap.end());
            const double t_span = std::max(0.01, *t_max_it - *t_min_it);
            const double t_lo = *t_min_it - t_span * 0.14;
            const double t_hi = *t_max_it + t_span * 0.14;

            const std::string x_axis_label = res.parameter_unit.empty()
                ? res.parameter_label
                : (res.parameter_label + " [" + res.parameter_unit + "]");

            ImPlot::SetNextAxisLimits(ImAxis_X1, x_lo, x_hi, ImPlotCond_Always);
            ImPlot::SetNextAxisLimits(ImAxis_Y1, t_lo, t_hi, ImPlotCond_Always);

            if (ImPlot::BeginPlot("Lap Time Sensitivity##sweep_lap", ImVec2(-1.0f, 225.0f), ImPlotFlags_NoLegend)) {
                ImPlot::SetupAxes(x_axis_label.c_str(), "Lap Time [s]");
                ImPlot::PlotLine(
                    "Lap time",
                    xs.data(),
                    ys_lap.data(),
                    static_cast<int>(xs.size()),
                    line_spec(state.palette.trace_primary, 2.2f)
                );

                ImPlot::PushPlotClipRect();
                ImDrawList* dl = ImPlot::GetPlotDrawList();

                if (res.base_param_value >= x_lo && res.base_param_value <= x_hi) {
                    const ImVec2 b0 = ImPlot::PlotToPixels(res.base_param_value, t_lo);
                    const ImVec2 b1 = ImPlot::PlotToPixels(res.base_param_value, t_hi);
                    dl->AddLine(b0, b1, ImGui::ColorConvertFloat4ToU32(state.palette.trace_ref), 1.4f);
                }

                int hovered_orig = -1;
                float best_dist_sq = 18.0f * 18.0f;
                const ImVec2 mouse_px = ImGui::GetMousePos();
                const bool plot_hovered = ImPlot::IsPlotHovered();

                const ImU32 base_col = ImGui::ColorConvertFloat4ToU32(state.palette.trace_primary);
                const ImU32 best_col = ImGui::ColorConvertFloat4ToU32(state.palette.gain_text);
                const ImU32 worst_col = ImGui::ColorConvertFloat4ToU32(state.palette.loss_text);
                const ImU32 sel_col = ImGui::ColorConvertFloat4ToU32(state.palette.cursor);

                for (std::size_t k = 0; k < xs.size(); ++k) {
                    const std::size_t idx = orig_idx[k];
                    const ImVec2 px = ImPlot::PlotToPixels(xs[k], ys_lap[k]);
                    ImU32 fill = base_col;
                    float radius = 4.2f;
                    if (idx == res.best_index) {
                        fill = best_col;
                        radius = 5.8f;
                    } else if (idx == res.worst_index && res.max_lap_time_s > res.min_lap_time_s + 1e-6) {
                        fill = worst_col;
                        radius = 5.2f;
                    }
                    dl->AddCircleFilled(px, radius, fill);

                    if (static_cast<int>(idx) == ui.selected_row_idx) {
                        dl->AddCircle(px, 8.2f, sel_col, 0, 2.2f);
                    }

                    if (plot_hovered) {
                        const float dx = mouse_px.x - px.x;
                        const float dy = mouse_px.y - px.y;
                        const float d2 = dx * dx + dy * dy;
                        if (d2 < best_dist_sq) {
                            best_dist_sq = d2;
                            hovered_orig = static_cast<int>(idx);
                        }
                    }
                }
                ImPlot::PopPlotClipRect();

                if (hovered_orig >= 0) {
                    const auto& pt = res.points[static_cast<std::size_t>(hovered_orig)];
                    ImGui::BeginTooltip();
                    mono_text(state.mono_font, "%s = %.4f %s", res.parameter_id.c_str(), pt.value, res.parameter_unit.c_str());
                    mono_text(state.mono_font, "Lap: %.3f s (%+.3f s)", pt.lap_time_s, pt.delta_lap_time_s);
                    mono_text(
                        state.mono_font,
                        "|gLat|: %.2f G | Vmax: %.1f kph",
                        pt.summary.peak_lat_g,
                        pt.summary.max_speed_kph
                    );
                    mono_text(
                        state.mono_font,
                        "US: %.1f%% | OS: %.1f%% | Lift: %zu",
                        pt.summary.understeer_limit_fraction * 100.0,
                        pt.summary.oversteer_limit_fraction * 100.0,
                        pt.summary.wheel_lift_events
                    );
                    ImGui::TextColored(state.palette.muted_text, "Click to select");
                    ImGui::EndTooltip();

                    if (ImGui::IsMouseClicked(ImGuiMouseButton_Left) && !ImGui::IsMouseDragging(ImGuiMouseButton_Left, 4.0f)) {
                        ui.selected_row_idx = hovered_orig;
                    }
                }
                ImPlot::EndPlot();
            }

            const int metric_idx = std::clamp(ui.secondary_metric_idx, 0, 4);
            const auto [s_min_it, s_max_it] = std::minmax_element(ys_sec.begin(), ys_sec.end());
            const double s_span = std::max(1e-3, *s_max_it - *s_min_it);
            const double s_lo = *s_min_it - s_span * 0.14;
            const double s_hi = *s_max_it + s_span * 0.14;

            ImPlot::SetNextAxisLimits(ImAxis_X1, x_lo, x_hi, ImPlotCond_Always);
            ImPlot::SetNextAxisLimits(ImAxis_Y1, s_lo, s_hi, ImPlotCond_Always);

            if (ImPlot::BeginPlot("##sweep_sec", ImVec2(-1.0f, 165.0f), ImPlotFlags_NoLegend)) {
                ImPlot::SetupAxes(x_axis_label.c_str(), kSecondaryMetrics[metric_idx]);
                ImPlot::PlotLine(
                    kSecondaryMetrics[metric_idx],
                    xs.data(),
                    ys_sec.data(),
                    static_cast<int>(xs.size()),
                    line_spec(state.palette.trace_df, 2.0f)
                );

                ImPlot::PushPlotClipRect();
                ImDrawList* dl = ImPlot::GetPlotDrawList();
                if (res.base_param_value >= x_lo && res.base_param_value <= x_hi) {
                    const ImVec2 b0 = ImPlot::PlotToPixels(res.base_param_value, s_lo);
                    const ImVec2 b1 = ImPlot::PlotToPixels(res.base_param_value, s_hi);
                    dl->AddLine(b0, b1, ImGui::ColorConvertFloat4ToU32(state.palette.trace_ref), 1.3f);
                }
                for (std::size_t k = 0; k < xs.size(); ++k) {
                    const std::size_t idx = orig_idx[k];
                    const ImVec2 px = ImPlot::PlotToPixels(xs[k], ys_sec[k]);
                    const ImU32 fill = (idx == res.best_index)
                        ? ImGui::ColorConvertFloat4ToU32(state.palette.gain_text)
                        : ImGui::ColorConvertFloat4ToU32(state.palette.trace_df);
                    dl->AddCircleFilled(px, (idx == res.best_index) ? 5.2f : 3.6f, fill);
                    if (static_cast<int>(idx) == ui.selected_row_idx) {
                        dl->AddCircle(px, 7.2f, ImGui::ColorConvertFloat4ToU32(state.palette.cursor), 0, 2.0f);
                    }
                }
                ImPlot::PopPlotClipRect();
                ImPlot::EndPlot();
            }
        }

        void draw_sweep_table(AppState& state) {
            SweepUiState& ui = state.sweep_ui;
            const apexbench::Sweep1DResult& res = ui.result;

            const ImGuiTableFlags flags = ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_ScrollX | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingFixedFit;

            if (!ImGui::BeginTable("sweep_pts_tbl", 12, flags, ImVec2(0.0f, 0.0f))) {
                return;
            }

            ImGui::TableSetupScrollFreeze(2, 1);
            ImGui::TableSetupColumn("#", ImGuiTableColumnFlags_WidthFixed, 30.0f);
            ImGui::TableSetupColumn("Value", ImGuiTableColumnFlags_WidthFixed, 84.0f);
            ImGui::TableSetupColumn("Lap [s]", ImGuiTableColumnFlags_WidthFixed, 76.0f);
            ImGui::TableSetupColumn("dT [s]", ImGuiTableColumnFlags_WidthFixed, 78.0f);
            ImGui::TableSetupColumn("Avg [kph]", ImGuiTableColumnFlags_WidthFixed, 72.0f);
            ImGui::TableSetupColumn("Max [kph]", ImGuiTableColumnFlags_WidthFixed, 72.0f);
            ImGui::TableSetupColumn("|gLat|", ImGuiTableColumnFlags_WidthFixed, 58.0f);
            ImGui::TableSetupColumn("Brake G", ImGuiTableColumnFlags_WidthFixed, 62.0f);
            ImGui::TableSetupColumn("US %", ImGuiTableColumnFlags_WidthFixed, 56.0f);
            ImGui::TableSetupColumn("OS %", ImGuiTableColumnFlags_WidthFixed, 56.0f);
            ImGui::TableSetupColumn("Lift", ImGuiTableColumnFlags_WidthFixed, 44.0f);
            ImGui::TableSetupColumn("Sat", ImGuiTableColumnFlags_WidthFixed, 44.0f);
            ImGui::TableHeadersRow();

            for (std::size_t i = 0; i < res.points.size(); ++i) {
                const auto& pt = res.points[i];
                ImGui::PushID(static_cast<int>(i));
                ImGui::TableNextRow();

                ImGui::TableSetColumnIndex(0);
                const bool is_sel = (static_cast<int>(i) == ui.selected_row_idx);
                char idx_lbl[24]{};
                std::snprintf(idx_lbl, sizeof(idx_lbl), "%zu", i + 1);
                if (ImGui::Selectable(idx_lbl, is_sel, ImGuiSelectableFlags_SpanAllColumns)) {
                    ui.selected_row_idx = static_cast<int>(i);
                }

                ImGui::TableSetColumnIndex(1);
                if (pt.ok && i == res.best_index) {
                    ImGui::PushStyleColor(ImGuiCol_Text, state.palette.gain_text);
                    mono_text(state.mono_font, "%.4f*", pt.value);
                    ImGui::PopStyleColor();
                } else {
                    mono_text(state.mono_font, "%.4f", pt.value);
                }

                if (!pt.ok) {
                    ImGui::TableSetColumnIndex(2);
                    ImGui::TextColored(state.palette.loss_text, "ERR");
                    if (ImGui::IsItemHovered() && !pt.error.empty()) {
                        ImGui::SetTooltip("%s", pt.error.c_str());
                    }
                    ImGui::PopID();
                    continue;
                }

                ImGui::TableSetColumnIndex(2);
                mono_text(state.mono_font, "%.3f", pt.lap_time_s);

                ImGui::TableSetColumnIndex(3);
                ImGui::PushStyleColor(
                    ImGuiCol_Text,
                    pt.delta_lap_time_s <= 0.0 ? state.palette.gain_text : state.palette.loss_text
                );
                mono_text(state.mono_font, "%+.3f", pt.delta_lap_time_s);
                ImGui::PopStyleColor();

                ImGui::TableSetColumnIndex(4);
                mono_text(state.mono_font, "%.1f", pt.summary.avg_speed_kph);

                ImGui::TableSetColumnIndex(5);
                mono_text(state.mono_font, "%.1f", pt.summary.max_speed_kph);

                ImGui::TableSetColumnIndex(6);
                mono_text(state.mono_font, "%.2f", pt.summary.peak_lat_g);

                ImGui::TableSetColumnIndex(7);
                mono_text(state.mono_font, "%.2f", pt.summary.peak_brake_g);

                ImGui::TableSetColumnIndex(8);
                mono_text(state.mono_font, "%.1f", pt.summary.understeer_limit_fraction * 100.0);

                ImGui::TableSetColumnIndex(9);
                mono_text(state.mono_font, "%.1f", pt.summary.oversteer_limit_fraction * 100.0);

                ImGui::TableSetColumnIndex(10);
                mono_text(state.mono_font, "%zu", pt.summary.wheel_lift_events);

                ImGui::TableSetColumnIndex(11);
                mono_text(state.mono_font, "%zu", pt.summary.tire_saturated_events);

                ImGui::PopID();
            }

            ImGui::EndTable();
        }
    }


    void render_sweep_window(AppState& state) {
        const auto& txt = apex::ui_text();
        if (!ImGui::Begin(txt.win_sweep)) {
            ImGui::End();
            return;
        }

        ensure_default_paths(state);
        SweepUiState& ui = state.sweep_ui;
        const auto params = apexbench::all_sweep_parameters();
        ui.param_idx = std::clamp(ui.param_idx, 0, static_cast<int>(params.size()) - 1);

        if (!ui.range_initialized) {
            apply_auto_range(state);
        }

        if (ImGui::BeginTable("sweep_split", 2, ImGuiTableFlags_Resizable | ImGuiTableFlags_BordersInnerV, ImVec2(0.0f, 0.0f))) {
            ImGui::TableSetupColumn("Config", ImGuiTableColumnFlags_WidthStretch, 0.28f);
            ImGui::TableSetupColumn("Results", ImGuiTableColumnFlags_WidthStretch, 0.72f);
            ImGui::TableNextRow();

            ImGui::TableSetColumnIndex(0);
            if (ImGui::BeginChild("sweep_cfg_scroll", ImVec2(0.0f, 0.0f), false)) {
                ImGui::SeparatorText("Inputs");

                const std::string veh_preview = ui.use_editor_vehicle
                    ? (state.vehicle_editor_loaded ? (state.editor_vehicle.name + " [Editor]") : "Vehicle Editor")
                    : (ui.vehicle_path.empty() ? "(select vehicle)" : path_to_utf8(ui.vehicle_path.filename()));
                if (ImGui::BeginCombo("Vehicle##sw_veh", veh_preview.c_str())) {
                    if (state.vehicle_editor_loaded) {
                        if (ImGui::Selectable("Vehicle Editor (current)", ui.use_editor_vehicle)) {
                            ui.use_editor_vehicle = true;
                            apply_auto_range(state);
                        }
                    }
                    for (const std::filesystem::path& p : state.vehicle_files) {
                        const std::string lbl = path_to_utf8(p.filename());
                        const bool is_sel = (!ui.use_editor_vehicle && ui.vehicle_path == p);
                        if (ImGui::Selectable(lbl.c_str(), is_sel)) {
                            ui.use_editor_vehicle = false;
                            ui.vehicle_path = p;
                            apply_auto_range(state);
                        }
                    }
                    ImGui::EndCombo();
                }

                if (ImGui::SmallButton("Open Vehicle JSON...")) {
                    const auto picked = open_json_dialog("Select vehicle JSON", default_repo_subdir("engine/data/vehicles"));
                    if (picked.has_value()) {
                        ui.use_editor_vehicle = false;
                        ui.vehicle_path = *picked;
                        apply_auto_range(state);
                    }
                }

                ImGui::Spacing();
                const std::string trk_preview = ui.use_editor_track
                    ? (state.track_editor_loaded ? (state.editor_track.name + " [Editor]") : "Track Editor")
                    : (ui.track_path.empty() ? "(select track)" : path_to_utf8(ui.track_path.filename()));
                if (ImGui::BeginCombo("Track##sw_trk", trk_preview.c_str())) {
                    if (state.track_editor_loaded) {
                        if (ImGui::Selectable("Track Editor (current)", ui.use_editor_track)) {
                            ui.use_editor_track = true;
                        }
                    }
                    for (const std::filesystem::path& p : state.track_files) {
                        const std::string lbl = path_to_utf8(p.filename());
                        const bool is_sel = (!ui.use_editor_track && ui.track_path == p);
                        if (ImGui::Selectable(lbl.c_str(), is_sel)) {
                            ui.use_editor_track = false;
                            ui.track_path = p;
                        }
                    }
                    ImGui::EndCombo();
                }

                if (ImGui::SmallButton("Open Track JSON...")) {
                    const auto picked = open_json_dialog("Select track JSON", default_repo_subdir("engine/data/tracks"));
                    if (picked.has_value()) {
                        ui.use_editor_track = false;
                        ui.track_path = *picked;
                    }
                }

                ImGui::SeparatorText("Sweep 1D");
                const auto& cur_info = params[static_cast<std::size_t>(ui.param_idx)];
                if (ImGui::BeginCombo("Parameter##sw_param", cur_info.label)) {
                    for (std::size_t i = 0; i < params.size(); ++i) {
                        const bool is_sel = (static_cast<int>(i) == ui.param_idx);
                        const std::string lbl = (params[i].unit[0] != '\0')
                            ? (std::string(params[i].label) + " [" + params[i].unit + "]")
                            : std::string(params[i].label);
                        if (ImGui::Selectable(lbl.c_str(), is_sel)) {
                            ui.param_idx = static_cast<int>(i);
                            apply_auto_range(state);
                        }
                    }
                    ImGui::EndCombo();
                }

                ImGui::InputDouble("Min", &ui.min_value, 0.0, 0.0, "%.4f");
                ImGui::InputDouble("Max", &ui.max_value, 0.0, 0.0, "%.4f");
                ImGui::InputInt("Steps", &ui.steps, 1, 2);
                ui.steps = std::clamp(ui.steps, 2, 101);

                static const char* kModels[] = {"PointMass", "LoadTransfer"};
                ImGui::Combo("Solver##sw_model", &ui.model_idx, kModels, 2);
                ImGui::InputDouble("Target ds [m]", &ui.target_ds_m, 0.1, 0.5, "%.2f");
                ui.target_ds_m = std::clamp(ui.target_ds_m, 0.25, 10.0);

                if (ImGui::Button("Auto Range")) {
                    apply_auto_range(state);
                }
                ImGui::SameLine();
                if (ImGui::Button("Run Sweep")) {
                    run_sweep_from_ui(state);
                }

                ImGui::Combo("Secondary##sw_sec", &ui.secondary_metric_idx, kSecondaryMetrics, 5);

                ImGui::SeparatorText("Actions");
                const bool can_apply_best = (ui.has_result && ui.result.valid_count > 0);
                ImGui::BeginDisabled(!can_apply_best);
                if (ImGui::Button("Apply Best to Editor")) {
                    apply_sweep_point_to_editor(state, ui.result.best_index);
                }
                ImGui::EndDisabled();

                const bool can_apply_sel = (
                    ui.has_result &&
                    ui.selected_row_idx >= 0 &&
                    static_cast<std::size_t>(ui.selected_row_idx) < ui.result.points.size() &&
                    ui.result.points[static_cast<std::size_t>(ui.selected_row_idx)].ok
                );
                ImGui::BeginDisabled(!can_apply_sel);
                if (ImGui::Button("Apply Selected to Editor")) {
                    apply_sweep_point_to_editor(state, static_cast<std::size_t>(ui.selected_row_idx));
                }
                ImGui::EndDisabled();

                ImGui::BeginDisabled(!ui.has_result);
                if (ImGui::Button("Export Sweep CSV...")) {
                    const std::string v_part = sanitize_filename_part(ui.result.vehicle_name, "vehicle");
                    const std::string def_name = v_part + "_" + ui.result.parameter_id + "_sweep.csv";
                    const auto picked = save_csv_dialog("Export 1D sweep CSV", default_export_dir(state), def_name);
                    if (picked.has_value()) {
                        try {
                            apexbench::export_sweep_1d_csv(*picked, ui.result);
                            ui.status = "Exported " + path_to_utf8(picked->filename());
                            ui.status_is_error = false;
                        } catch (const std::exception& ex) {
                            ui.status = std::string("Export error: ") + ex.what();
                            ui.status_is_error = true;
                        }
                    }
                }
                ImGui::EndDisabled();

                if (!ui.status.empty()) {
                    ImGui::Spacing();
                    ImGui::PushStyleColor(
                        ImGuiCol_Text,
                        ui.status_is_error ? state.palette.loss_text : state.palette.gain_text
                    );
                    ImGui::TextWrapped("%s", ui.status.c_str());
                    ImGui::PopStyleColor();
                }

                if (ui.has_result && !ui.result.warnings.empty()) {
                    ImGui::Spacing();
                    ImGui::TextColored(state.palette.loss_text, "Warnings:");
                    for (const std::string& w : ui.result.warnings) {
                        ImGui::Bullet();
                        ImGui::TextWrapped("%s", w.c_str());
                    }
                }
            }
            ImGui::EndChild();


            ImGui::TableSetColumnIndex(1);
            if (ImGui::BeginChild("sweep_res_scroll", ImVec2(0.0f, 0.0f), false)) {
                if (!ui.has_result) {
                    ImGui::TextColored(
                        state.palette.muted_text,
                        "Configure vehicle, track, parameter range, and press Run Sweep."
                    );
                } else {
                    const auto& res = ui.result;
                    const auto& best = res.points[res.best_index];
                    mono_text(
                        state.mono_font,
                        "%s | Base: %.4f %s (%.3f s) | Best: %.4f %s (%.3f s, %+.3f s)",
                        res.parameter_label.c_str(),
                        res.base_param_value,
                        res.parameter_unit.c_str(),
                        res.base_lap_time_s,
                        best.value,
                        res.parameter_unit.c_str(),
                        best.lap_time_s,
                        best.delta_lap_time_s
                    );
                    ImGui::Separator();
                    draw_sweep_plots(state);
                    draw_sweep_table(state);
                }
            }
            ImGui::EndChild();

            ImGui::EndTable();
        }

        ImGui::End();
    }
}