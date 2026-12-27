#pragma once

#include <algorithm>
#include <string>

#include "imgui.h"
#include "implot.h"

#include "theme.hpp"

namespace apex {

    ImVec4 phase_color(const std::string& phase, const Palette& pal);
    void draw_swatch(const char* label, const ImVec4& col);
    void mono_text(ImFont* mono, const char* fmt, ...);
    ImPlotSpec line_spec(const ImVec4& col, float weight);
    ImPlotSpec marker_spec(
        ImPlotMarker marker,
        float size,
        const ImVec4& fill,
        float weight,
        const ImVec4& outline
    );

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
        const ImVec2 p1(p0.x + bar_width, p0.y + bar_h);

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

    ImVec4 phase_color(const std::string& phase, const Palette& pal);
    const char* phase_label(const std::string& phase);
    void draw_swatch(const char* label, const ImVec4& col);
    
}