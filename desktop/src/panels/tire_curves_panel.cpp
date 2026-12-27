#include "panels/panels.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <set>
#include <string>
#include <vector>
#include "imgui.h"
#include "implot.h"
#include "strings.hpp"
#include "ui_helpers.hpp"

namespace apex {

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

}  // namespace apex
