#include "ui_helpers.hpp"
#include <cstdarg>
#include <cstdio>

namespace apex {

    ImVec4 phase_color(const std::string& phase, const apex::Palette& pal) {
        if (phase == "accelerating") return pal.phase_accel;
        if (phase == "braking") return pal.phase_brake;
        if (phase == "top_speed") return pal.phase_top_speed;
        if (phase == "shifting") return ImVec4(0.95f, 0.68f, 0.14f, 1.0f);
        return pal.phase_corner;
    }

    const char* phase_label(const std::string& phase) {
        if (phase == "accelerating") return "Accel";
        if (phase == "braking") return "Brake";
        if (phase == "top_speed") return "Top speed";
        if (phase == "shifting") return "Shifting";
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

} 
