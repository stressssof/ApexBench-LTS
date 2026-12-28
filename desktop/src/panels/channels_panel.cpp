#include "panels/panels.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include "imgui.h"
#include "implot.h"
#include "strings.hpp"
#include "ui_helpers.hpp"

namespace apex {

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

        if (tel.has_drivetrain) {
            const bool has_rpm = tel.rpm.size() == tel.size() && std::any_of(tel.rpm.begin(), tel.rpm.end(), [](double v) { return v > 0.0; });
            const bool has_gear = tel.gear.size() == tel.size() && std::any_of(tel.gear.begin(), tel.gear.end(), [](double v) { return v > 0.0; });
            const bool has_power = tel.power_kW.size() == tel.size();
            const bool has_energy = tel.energy_kWh.size() == tel.size();

            if (has_rpm) {
                if (ImPlot::BeginPlot("Engine RPM##ch_rpm", ImVec2(-1.0f, 165.0f))) {
                    ImPlot::SetupAxes("Distance [m]", "RPM");
                    ImPlot::SetupAxisLinks(ImAxis_X1, &state.x_min, &state.x_max);
                    ImPlot::PlotLine(
                        "RPM",
                        tel.s_m.data(),
                        tel.rpm.data(),
                        static_cast<int>(tel.size()),
                        line_spec(state.palette.trace_alpha_f, 1.8f)
                    );
                    ImPlot::DragLineX(6, &state.cursor_s_m, state.palette.cursor, 1.5f);
                    sync_cursor_from_plot(state, max_s);
                    ImPlot::EndPlot();
                }
            }

            if (has_gear) {
                if (ImPlot::BeginPlot("Gear##ch_gear", ImVec2(-1.0f, 135.0f))) {
                    ImPlot::SetupAxes("Distance [m]", "Gear");
                    ImPlot::SetupAxisLinks(ImAxis_X1, &state.x_min, &state.x_max);
                    ImPlot::PlotLine(
                        "Gear",
                        tel.s_m.data(),
                        tel.gear.data(),
                        static_cast<int>(tel.size()),
                        line_spec(state.palette.trace_alpha_r, 1.9f)
                    );
                    ImPlot::DragLineX(7, &state.cursor_s_m, state.palette.cursor, 1.5f);
                    sync_cursor_from_plot(state, max_s);
                    ImPlot::EndPlot();
                }
            }

            if (has_power) {
                if (ImPlot::BeginPlot("Drive power##ch_power", ImVec2(-1.0f, 160.0f))) {
                    ImPlot::SetupAxes("Distance [m]", "Power [kW]");
                    ImPlot::SetupAxisLinks(ImAxis_X1, &state.x_min, &state.x_max);
                    ImPlot::PlotLine(
                        "Power",
                        tel.s_m.data(),
                        tel.power_kW.data(),
                        static_cast<int>(tel.size()),
                        line_spec(state.palette.trace_long, 1.8f)
                    );
                    ImPlot::DragLineX(8, &state.cursor_s_m, state.palette.cursor, 1.5f);
                    sync_cursor_from_plot(state, max_s);
                    ImPlot::EndPlot();
                }
            }

            if (has_energy) {
                if (ImPlot::BeginPlot("Cumulative energy##ch_energy", ImVec2(-1.0f, 155.0f))) {
                    ImPlot::SetupAxes("Distance [m]", "Energy [kWh]");
                    ImPlot::SetupAxisLinks(ImAxis_X1, &state.x_min, &state.x_max);
                    ImPlot::PlotLine(
                        "Energy",
                        tel.s_m.data(),
                        tel.energy_kWh.data(),
                        static_cast<int>(tel.size()),
                        line_spec(state.palette.trace_df, 1.9f)
                    );
                    ImPlot::DragLineX(9, &state.cursor_s_m, state.palette.cursor, 1.5f);
                    sync_cursor_from_plot(state, max_s);
                    ImPlot::EndPlot();
                }
            }
        }

        ImGui::End();
    }

}  // namespace apex
