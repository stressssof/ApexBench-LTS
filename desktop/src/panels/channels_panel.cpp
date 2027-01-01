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

        if (tel.has_track_profile) {
            const bool has_elev = tel.has_elevation && tel.elevation_m.size() == tel.size();
            const bool has_grade = tel.grade_deg.size() == tel.size();
            const bool has_bank = tel.banking_deg.size() == tel.size();
            bool any_slope_or_bank = false;
            if (has_grade || has_bank) {
                for (std::size_t i = 0; i < tel.size(); ++i) {
                    const double gr = has_grade ? tel.grade_deg[i] : 0.0;
                    const double bk = has_bank ? tel.banking_deg[i] : 0.0;
                    if (gr > 1e-6 || gr < -1e-6 || bk > 1e-6 || bk < -1e-6) {
                        any_slope_or_bank = true;
                        break;
                    }
                }
            }

            if (has_elev) {
                if (ImPlot::BeginPlot("Elevation##ch_elev", ImVec2(-1.0f, 150.0f))) {
                    ImPlot::SetupAxes("Distance [m]", "Elevation [m]");
                    ImPlot::SetupAxisLinks(ImAxis_X1, &state.x_min, &state.x_max);
                    ImPlot::PlotLine(
                        "z(s)",
                        tel.s_m.data(),
                        tel.elevation_m.data(),
                        static_cast<int>(tel.size()),
                        line_spec(state.palette.trace_long, 1.9f)
                    );
                    ImPlot::DragLineX(10, &state.cursor_s_m, state.palette.cursor, 1.5f);
                    sync_cursor_from_plot(state, max_s);
                    ImPlot::EndPlot();
                }
            }

            if (any_slope_or_bank) {
                if (ImPlot::BeginPlot("Grade & banking##ch_grade", ImVec2(-1.0f, 145.0f))) {
                    ImPlot::SetupAxes("Distance [m]", "Angle [deg]");
                    ImPlot::SetupAxisLinks(ImAxis_X1, &state.x_min, &state.x_max);
                    ImPlot::SetupLegend(ImPlotLocation_NorthEast);
                    if (has_grade) {
                        ImPlot::PlotLine(
                            "grade",
                            tel.s_m.data(),
                            tel.grade_deg.data(),
                            static_cast<int>(tel.size()),
                            line_spec(state.palette.trace_lat, 1.8f)
                        );
                    }
                    if (has_bank) {
                        ImPlot::PlotLine(
                            "banking",
                            tel.s_m.data(),
                            tel.banking_deg.data(),
                            static_cast<int>(tel.size()),
                            line_spec(state.palette.trace_primary, 1.6f)
                        );
                    }
                    ImPlot::DragLineX(11, &state.cursor_s_m, state.palette.cursor, 1.5f);
                    sync_cursor_from_plot(state, max_s);
                    ImPlot::EndPlot();
                }
            }
        }

        if (tel.has_tire_thermal && tel.tire_thermal_active) {
            const bool has_tt_f = tel.tire_temp_front_C.size() == tel.size();
            const bool has_tt_r = tel.tire_temp_rear_C.size() == tel.size();
            const bool has_tg_f = tel.tire_grip_front_mult.size() == tel.size();
            const bool has_tg_r = tel.tire_grip_rear_mult.size() == tel.size();

            if (has_tt_f || has_tt_r) {
                if (ImPlot::BeginPlot("Tire temperatures##ch_tire_temp", ImVec2(-1.0f, 165.0f))) {
                    ImPlot::SetupAxes("Distance [m]", "Temp [C]");
                    ImPlot::SetupAxisLinks(ImAxis_X1, &state.x_min, &state.x_max);
                    ImPlot::SetupLegend(ImPlotLocation_NorthWest);
                    if (has_tt_f) {
                        ImPlot::PlotLine(
                            "Front",
                            tel.s_m.data(),
                            tel.tire_temp_front_C.data(),
                            static_cast<int>(tel.size()),
                            line_spec(state.palette.trace_alpha_f, 1.9f)
                        );
                    }
                    if (has_tt_r) {
                        ImPlot::PlotLine(
                            "Rear",
                            tel.s_m.data(),
                            tel.tire_temp_rear_C.data(),
                            static_cast<int>(tel.size()),
                            line_spec(state.palette.trace_alpha_r, 1.9f)
                        );
                    }
                    ImPlot::DragLineX(12, &state.cursor_s_m, state.palette.cursor, 1.5f);
                    sync_cursor_from_plot(state, max_s);
                    ImPlot::EndPlot();
                }
            }

            if (has_tg_f || has_tg_r) {
                if (ImPlot::BeginPlot("Thermal grip multiplier##ch_tire_grip", ImVec2(-1.0f, 150.0f))) {
                    ImPlot::SetupAxes("Distance [m]", "Grip mult [-]");
                    ImPlot::SetupAxisLinks(ImAxis_X1, &state.x_min, &state.x_max);
                    ImPlot::SetupLegend(ImPlotLocation_SouthEast);
                    if (has_tg_f) {
                        ImPlot::PlotLine(
                            "Front mult",
                            tel.s_m.data(),
                            tel.tire_grip_front_mult.data(),
                            static_cast<int>(tel.size()),
                            line_spec(state.palette.trace_alpha_f, 1.8f)
                        );
                    }
                    if (has_tg_r) {
                        ImPlot::PlotLine(
                            "Rear mult",
                            tel.s_m.data(),
                            tel.tire_grip_rear_mult.data(),
                            static_cast<int>(tel.size()),
                            line_spec(state.palette.trace_alpha_r, 1.8f)
                        );
                    }
                    ImPlot::DragLineX(13, &state.cursor_s_m, state.palette.cursor, 1.5f);
                    sync_cursor_from_plot(state, max_s);
                    ImPlot::EndPlot();
                }
            }
        }

        ImGui::End();
    }

} 
