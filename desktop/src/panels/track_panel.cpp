#include "panels/panels.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include "imgui.h"
#include "implot.h"
#include "data_loader.hpp"
#include "strings.hpp"
#include "theme.hpp"
#include "ui_helpers.hpp"

namespace apex {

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

        const bool has_grade = tel.has_elevation && tel.grade_deg.size() == tel.size();
        const bool has_elev = tel.has_elevation && tel.elevation_m.size() == tel.size();
        const bool has_thermal = tel.has_tire_thermal && tel.tire_thermal_active && tel.tire_temp_front_C.size() == tel.size() && tel.tire_temp_rear_C.size() == tel.size();

        double max_abs_grade = 0.0;
        if (has_grade) {
            for (double gr : tel.grade_deg) {
                max_abs_grade = std::max(max_abs_grade, std::abs(gr));
            }
        }
        const double grade_span = std::max(0.5, max_abs_grade);

        double min_elev = 0.0;
        double max_elev = 0.0;
        double elev_span = 1.0;
        if (has_elev && !tel.elevation_m.empty()) {
            const auto [min_e_it, max_e_it] = std::minmax_element(tel.elevation_m.begin(), tel.elevation_m.end());
            min_elev = *min_e_it;
            max_elev = *max_e_it;
            elev_span = std::max(1e-6, max_elev - min_elev);
        }

        double min_tt = 0.0;
        double max_tt = 0.0;
        double tt_span = 1.0;
        if (has_thermal && !tel.empty()) {
            min_tt = 0.5 * (tel.tire_temp_front_C[0] + tel.tire_temp_rear_C[0]);
            max_tt = min_tt;
            for (std::size_t i = 1; i < tel.size(); ++i) {
                const double t_avg = 0.5 * (tel.tire_temp_front_C[i] + tel.tire_temp_rear_C[i]);
                min_tt = std::min(min_tt, t_avg);
                max_tt = std::max(max_tt, t_avg);
            }
            tt_span = std::max(1e-6, max_tt - min_tt);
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
        } else if (state.color_mode == TrackColorMode::Speed) {
            char left_buf[48], right_buf[48], mid_buf[48];
            std::snprintf(left_buf, sizeof(left_buf), "%.1f km/h", min_v);
            std::snprintf(right_buf, sizeof(right_buf), "%.1f km/h", max_v);
            std::snprintf(mid_buf, sizeof(mid_buf), "(mid %.1f)", 0.5 * (min_v + max_v));
            draw_inline_gradient_legend(
                left_buf,
                right_buf,
                mid_buf,
                state.palette.muted_text,
                state.palette.dark_plots,
                [&](double t) { return apex::heat_color(t, state.palette.dark_plots); }
            );
        } else if (state.color_mode == TrackColorMode::DeltaT && state.comparison.valid()) {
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
        } else if (state.color_mode == TrackColorMode::Grade && has_grade) {
            char left_buf[48], right_buf[48];
            std::snprintf(left_buf, sizeof(left_buf), "%.1f deg", -grade_span);
            std::snprintf(right_buf, sizeof(right_buf), "+%.1f deg", grade_span);
            draw_inline_gradient_legend(
                left_buf,
                right_buf,
                "(0.0 deg mid)",
                state.palette.muted_text,
                state.palette.dark_plots,
                [&](double t) { return apex::heat_color(t, state.palette.dark_plots); }
            );
        } else if (state.color_mode == TrackColorMode::Elevation && has_elev) {
            char left_buf[48], right_buf[48], mid_buf[48];
            std::snprintf(left_buf, sizeof(left_buf), "%.2f m", min_elev);
            std::snprintf(right_buf, sizeof(right_buf), "%.2f m", max_elev);
            std::snprintf(mid_buf, sizeof(mid_buf), "(mid %.2f)", 0.5 * (min_elev + max_elev));
            draw_inline_gradient_legend(
                left_buf,
                right_buf,
                mid_buf,
                state.palette.muted_text,
                state.palette.dark_plots,
                [&](double t) { return apex::heat_color(t, state.palette.dark_plots); }
            );
        } else if (state.color_mode == TrackColorMode::TireTemp && has_thermal) {
            char left_buf[48], right_buf[48], mid_buf[48];
            std::snprintf(left_buf, sizeof(left_buf), "%.1f C", min_tt);
            std::snprintf(right_buf, sizeof(right_buf), "%.1f C", max_tt);
            std::snprintf(mid_buf, sizeof(mid_buf), "(avg F/R mid %.1f)", 0.5 * (min_tt + max_tt));
            draw_inline_gradient_legend(
                left_buf,
                right_buf,
                mid_buf,
                state.palette.muted_text,
                state.palette.dark_plots,
                [&](double t) { return apex::heat_color(t, state.palette.dark_plots); }
            );
        } else if (state.color_mode == TrackColorMode::DeltaT) {
            ImGui::TextColored(
                state.palette.muted_text,
                "No reference run selected for Delta t (showing Phase)"
            );
        } else if (state.color_mode == TrackColorMode::Grade || state.color_mode == TrackColorMode::Elevation) {
            ImGui::TextColored(
                state.palette.muted_text,
                "No elevation/grade data in active run (showing Phase)"
            );
        } else if (state.color_mode == TrackColorMode::TireTemp) {
            ImGui::TextColored(
                state.palette.muted_text,
                "Tire thermal model inactive in active run (showing Phase)"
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
                } else if (state.color_mode == TrackColorMode::Grade && has_grade) {
                    const double norm = (max_abs_grade > 1e-6)
                        ? std::clamp(0.5 + 0.5 * (tel.grade_deg[i] / grade_span), 0.0, 1.0)
                        : 0.5;
                    col = apex::heat_color(norm, state.palette.dark_plots);
                } else if (state.color_mode == TrackColorMode::Elevation && has_elev) {
                    col = apex::heat_color((tel.elevation_m[i] - min_elev) / elev_span, state.palette.dark_plots);
                } else if (state.color_mode == TrackColorMode::TireTemp && has_thermal) {
                    const double t_avg = 0.5 * (tel.tire_temp_front_C[i] + tel.tire_temp_rear_C[i]);
                    col = apex::heat_color((t_avg - min_tt) / tt_span, state.palette.dark_plots);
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

} 
