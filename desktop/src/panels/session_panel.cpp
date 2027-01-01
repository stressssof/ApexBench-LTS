#include "panels/panels.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include "imgui.h"
#include "app_actions.hpp"
#include "strings.hpp"
#include "ui_helpers.hpp"

namespace apex {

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
                if (tel.has_drivetrain) {
                    row("Energy used", "%.4f kWh", sum.total_energy_kWh);
                    if (sum.fuel_used_L > 0.0) {
                        row("Fuel used", "%.4f L", sum.fuel_used_L);
                    }
                    if (sum.peak_rpm > 0.0) {
                        row("Peak RPM / Gear", "%.0f / G%d", sum.peak_rpm, sum.max_gear_used);
                    }
                }
                if (sum.has_tire_thermal) {
                    row(
                        "Tire T F (avg/pk/end)",
                        "%.1f / %.1f / %.1f C",
                        sum.avg_tire_temp_front_C,
                        sum.peak_tire_temp_front_C,
                        sum.final_tire_temp_front_C
                    );
                    row(
                        "Tire T R (avg/pk/end)",
                        "%.1f / %.1f / %.1f C",
                        sum.avg_tire_temp_rear_C,
                        sum.peak_tire_temp_rear_C,
                        sum.final_tire_temp_rear_C
                    );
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
            if (tel.has_drivetrain) {
                if (cidx < tel.rpm.size() && tel.rpm[cidx] > 0.0) {
                    row("RPM / Gear", "%.0f / G%.0f", tel.rpm[cidx], tel.gear[cidx]);
                }
                if (cidx < tel.power_kW.size() && cidx < tel.energy_kWh.size()) {
                    row("Power / Energy", "%.1f kW / %.4f kWh", tel.power_kW[cidx], tel.energy_kWh[cidx]);
                }
            }
            if (tel.has_elevation && cidx < tel.elevation_m.size() && cidx < tel.grade_deg.size()) {
                row("Elev / Grade", "%.2f m / %+.1f deg", tel.elevation_m[cidx], tel.grade_deg[cidx]);
            }
            if (tel.has_tire_thermal && tel.tire_thermal_active && cidx < tel.tire_temp_front_C.size() && cidx < tel.tire_temp_rear_C.size() && cidx < tel.tire_grip_front_mult.size() && cidx < tel.tire_grip_rear_mult.size()) {
                row("Tire T (F/R)", "%.1f / %.1f C", tel.tire_temp_front_C[cidx], tel.tire_temp_rear_C[cidx]);
                row("Therm grip (F/R)", "%.3f / %.3f", tel.tire_grip_front_mult[cidx], tel.tire_grip_rear_mult[cidx]);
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

} 
