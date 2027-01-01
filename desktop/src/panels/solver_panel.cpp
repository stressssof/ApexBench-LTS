#include "panels/panels.hpp"
#include <algorithm>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <string>
#include "imgui.h"
#include "apexbench/io.hpp"
#include "apexbench/tire_model.hpp"
#include "app_actions.hpp"
#include "file_dialog.hpp"
#include "strings.hpp"
#include "ui_helpers.hpp"

namespace apex {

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
                if (sim.shift_events > 0) {
                    row("Gear shifts", "%zu (%.3f s)", sim.shift_events, sim.total_shift_time_s);
                }
                if (art.vehicle.energy_mode == apexbench::EnergyMode::Electric && (sim.regen_energy_kWh > 0.0 || art.vehicle.battery_capacity_kWh > 0.0)) {
                    row("Energy gross/regen", "%.4f / %.4f kWh", sim.total_energy_kWh, sim.regen_energy_kWh);
                    row("Energy net", "%.4f kWh", sim.net_energy_kWh);
                    if (art.vehicle.battery_capacity_kWh > 0.0) {
                        row("Battery SOC", "%.2f%% (min %.2f%%)", sim.final_soc * 100.0, sim.min_soc * 100.0);
                    }
                }
                if (!art.geometry.points.empty()) {
                    constexpr double kRadToDegLocal = 57.29577951308232;
                    double min_elev_m = art.geometry.points.front().elevation_m;
                    double max_elev_m = min_elev_m;
                    double min_grade_deg = art.geometry.points.front().grade_rad * kRadToDegLocal;
                    double max_grade_deg = min_grade_deg;
                    bool any_elev_or_grade = false;
                    for (const auto& pt : art.geometry.points) {
                        const double g_deg = pt.grade_rad * kRadToDegLocal;
                        if (pt.elevation_m < min_elev_m) min_elev_m = pt.elevation_m;
                        if (pt.elevation_m > max_elev_m) max_elev_m = pt.elevation_m;
                        if (g_deg < min_grade_deg) min_grade_deg = g_deg;
                        if (g_deg > max_grade_deg) max_grade_deg = g_deg;
                        if (pt.elevation_m > 1e-6 || pt.elevation_m < -1e-6 || g_deg > 1e-6 || g_deg < -1e-6) {
                            any_elev_or_grade = true;
                        }
                    }
                    if (any_elev_or_grade) {
                        row("Elevation (min/max)", "%.2f / %.2f m", min_elev_m, max_elev_m);
                        row("Grade (min/max)", "%.1f / %.1f deg", min_grade_deg, max_grade_deg);
                    }
                }
                if (art.vehicle.tire_thermal.enabled) {
                    row(
                        "Tire T front (avg/pk/end)",
                        "%.1f / %.1f / %.1f C",
                        sim.avg_tire_temp_front_C,
                        sim.peak_tire_temp_front_C,
                        sim.final_tire_temp_front_C
                    );
                    row(
                        "Tire T rear (avg/pk/end)",
                        "%.1f / %.1f / %.1f C",
                        sim.avg_tire_temp_rear_C,
                        sim.peak_tire_temp_rear_C,
                        sim.final_tire_temp_rear_C
                    );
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
