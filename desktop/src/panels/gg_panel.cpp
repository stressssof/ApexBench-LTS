#include "panels/panels.hpp"
#include <algorithm>
#include <cmath>
#include <string>
#include "imgui.h"
#include "implot.h"
#include "data_loader.hpp"
#include "strings.hpp"
#include "ui_helpers.hpp"

namespace apex {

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

}  // namespace apex
