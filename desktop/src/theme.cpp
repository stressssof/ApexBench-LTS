#include "theme.hpp"

#include <algorithm>

#include "implot.h"

namespace apex {

    namespace {

        ImVec4 rgba(int r, int g, int b, float a = 1.0f) {
            return ImVec4(
                static_cast<float>(r) / 255.0f,
                static_cast<float>(g) / 255.0f,
                static_cast<float>(b) / 255.0f,
                a
            );
        }
        ImVec4 lerp_color(const ImVec4& a, const ImVec4& b, float t) {
            const float u = std::clamp(t, 0.0f, 1.0f);
            return ImVec4(
                a.x + (b.x - a.x) * u,
                a.y + (b.y - a.y) * u,
                a.z + (b.z - a.z) * u,
                a.w + (b.w - a.w) * u
            );
        }

        void set_common_metrics(ImGuiStyle& s, ImPlotStyle& p) {
            s.WindowRounding = 0.0f;
            s.ChildRounding = 0.0f;
            s.FrameRounding = 2.0f;
            s.PopupRounding = 2.0f;
            s.ScrollbarRounding = 2.0f;
            s.GrabRounding = 2.0f;
            s.TabRounding = 2.0f;
            s.WindowBorderSize = 1.0f;
            s.ChildBorderSize = 1.0f;
            s.FrameBorderSize = 1.0f;
            s.TabBorderSize = 0.0f;
            s.WindowPadding = ImVec2(10.0f, 8.0f);
            s.FramePadding = ImVec2(8.0f, 4.0f);
            s.ItemSpacing = ImVec2(8.0f, 6.0f);
            s.ItemInnerSpacing = ImVec2(6.0f, 4.0f);
            s.ScrollbarSize = 13.0f;

            p.PlotBorderSize = 1.0f;
            p.PlotPadding = ImVec2(10.0f, 10.0f);
            p.LabelPadding = ImVec2(6.0f, 5.0f);
            p.LegendPadding = ImVec2(8.0f, 6.0f);
            p.LegendInnerPadding = ImVec2(6.0f, 4.0f);
            p.MinorAlpha = 0.25f;
        }

        void apply_tab_colors(ImVec4* c, const ImVec4& normal, const ImVec4& hovered, const ImVec4& selected, const ImVec4& dimmed) {
            c[ImGuiCol_Tab] = normal;
            c[ImGuiCol_TabHovered] = hovered;
            #if defined(IMGUI_VERSION_NUM) && IMGUI_VERSION_NUM >= 19090
                c[ImGuiCol_TabSelected] = selected;
                c[ImGuiCol_TabDimmed] = dimmed;
                c[ImGuiCol_TabDimmedSelected] = normal;
            #else
                c[ImGuiCol_TabActive] = selected;
                c[ImGuiCol_TabUnfocused] = dimmed;
                c[ImGuiCol_TabUnfocusedActive] = normal;
            #endif
        }

        void apply_light_plot_style(ImPlotStyle& p) {
            ImPlot::StyleColorsLight(&p);
            ImVec4* pc = p.Colors;
            pc[ImPlotCol_FrameBg] = rgba(255, 255, 255);
            pc[ImPlotCol_PlotBg] = rgba(248, 250, 252);
            pc[ImPlotCol_PlotBorder] = rgba(145, 152, 164);
            pc[ImPlotCol_LegendBg] = rgba(255, 255, 255, 0.94f);
            pc[ImPlotCol_LegendBorder] = rgba(180, 186, 196);
            pc[ImPlotCol_LegendText] = rgba(26, 29, 34);
            pc[ImPlotCol_TitleText] = rgba(26, 29, 34);
            pc[ImPlotCol_AxisText] = rgba(42, 47, 56);
            pc[ImPlotCol_AxisGrid] = rgba(214, 219, 226, 0.90f);
            pc[ImPlotCol_AxisTick] = rgba(110, 118, 130);
            pc[ImPlotCol_Crosshairs] = rgba(180, 83, 9, 0.70f);
        }

        void apply_dark_plot_style(ImPlotStyle& p) {
            ImPlot::StyleColorsDark(&p);
            ImVec4* pc = p.Colors;
            pc[ImPlotCol_FrameBg] = rgba(22, 24, 28);
            pc[ImPlotCol_PlotBg] = rgba(18, 20, 23);
            pc[ImPlotCol_PlotBorder] = rgba(72, 77, 86);
            pc[ImPlotCol_LegendBg] = rgba(26, 28, 33, 0.92f);
            pc[ImPlotCol_LegendBorder] = rgba(64, 69, 77);
            pc[ImPlotCol_LegendText] = rgba(218, 222, 228);
            pc[ImPlotCol_TitleText] = rgba(222, 226, 232);
            pc[ImPlotCol_AxisText] = rgba(190, 196, 205);
            pc[ImPlotCol_AxisGrid] = rgba(52, 56, 64, 0.85f);
            pc[ImPlotCol_AxisTick] = rgba(120, 127, 138);
            pc[ImPlotCol_Crosshairs] = rgba(212, 148, 58, 0.75f);
        }

        Palette light_plot_palette(bool dark_chrome) {
            Palette pal{};
            pal.clear_bg = dark_chrome ? rgba(28, 30, 34) : rgba(228, 232, 237);
            pal.phase_accel = rgba(21, 128, 61);
            pal.phase_brake = rgba(185, 28, 28);
            pal.phase_corner = rgba(180, 83, 9);
            pal.phase_top_speed = rgba(29, 78, 216);
            pal.trace_primary = rgba(15, 76, 129);
            pal.trace_ref = rgba(112, 120, 132);
            pal.trace_delta = rgba(180, 83, 9);
            pal.trace_long = rgba(22, 101, 52);
            pal.trace_lat = rgba(107, 33, 168);
            pal.trace_df = rgba(15, 76, 129);
            pal.trace_drag = rgba(185, 28, 28);
            pal.trace_fz_fl = rgba(15, 76, 129);
            pal.trace_fz_fr = rgba(59, 130, 246);
            pal.trace_fz_rl = rgba(185, 28, 28);
            pal.trace_fz_rr = rgba(217, 119, 6);
            pal.trace_alpha_f = rgba(15, 76, 129);
            pal.trace_alpha_r = rgba(180, 83, 9);
            pal.cursor = rgba(180, 83, 9);
            pal.track_casing = rgba(36, 40, 46);
            pal.gain_text = dark_chrome ? rgba(110, 210, 140) : rgba(21, 128, 61);
            pal.loss_text = dark_chrome ? rgba(235, 115, 110) : rgba(185, 28, 28);
            pal.muted_text = dark_chrome ? rgba(160, 166, 176) : rgba(92, 100, 112);
            pal.dark_plots = false;
            return pal;
        }

        Palette dark_plot_palette() {
            Palette pal{};
            pal.clear_bg = rgba(20, 21, 24);
            pal.phase_accel = rgba(82, 168, 112);
            pal.phase_brake = rgba(212, 92, 86);
            pal.phase_corner = rgba(218, 158, 66);
            pal.phase_top_speed = rgba(98, 150, 210);
            pal.trace_primary = rgba(102, 158, 214);
            pal.trace_ref = rgba(130, 138, 150);
            pal.trace_delta = rgba(218, 158, 66);
            pal.trace_long = rgba(92, 174, 120);
            pal.trace_lat = rgba(172, 130, 206);
            pal.trace_df = rgba(98, 150, 210);
            pal.trace_drag = rgba(212, 92, 86);
            pal.trace_fz_fl = rgba(98, 150, 210);
            pal.trace_fz_fr = rgba(146, 192, 232);
            pal.trace_fz_rl = rgba(212, 92, 86);
            pal.trace_fz_rr = rgba(218, 158, 66);
            pal.trace_alpha_f = rgba(102, 158, 214);
            pal.trace_alpha_r = rgba(218, 158, 66);
            pal.cursor = rgba(218, 158, 66);
            pal.track_casing = rgba(10, 11, 13);
            pal.gain_text = rgba(102, 196, 132);
            pal.loss_text = rgba(226, 108, 102);
            pal.muted_text = rgba(148, 155, 166);
            pal.dark_plots = true;
            return pal;
        }
    }

    Palette apply_theme(WorkspaceTheme theme) {
        ImGuiStyle& s = ImGui::GetStyle();
        ImPlotStyle& p = ImPlot::GetStyle();
        ImVec4* c = s.Colors;

        if (theme == WorkspaceTheme::Light) {
            ImGui::StyleColorsLight(&s);
            c[ImGuiCol_Text] = rgba(24, 27, 32);
            c[ImGuiCol_TextDisabled] = rgba(112, 118, 128);
            c[ImGuiCol_WindowBg] = rgba(242, 244, 247);
            c[ImGuiCol_ChildBg] = rgba(255, 255, 255);
            c[ImGuiCol_PopupBg] = rgba(255, 255, 255);
            c[ImGuiCol_Border] = rgba(188, 194, 204);
            c[ImGuiCol_FrameBg] = rgba(255, 255, 255);
            c[ImGuiCol_FrameBgHovered] = rgba(236, 240, 246);
            c[ImGuiCol_FrameBgActive] = rgba(222, 228, 238);
            c[ImGuiCol_TitleBg] = rgba(226, 230, 236);
            c[ImGuiCol_TitleBgActive] = rgba(214, 220, 228);
            c[ImGuiCol_TitleBgCollapsed] = rgba(226, 230, 236);
            c[ImGuiCol_MenuBarBg] = rgba(230, 233, 238);
            c[ImGuiCol_Button] = rgba(232, 236, 242);
            c[ImGuiCol_ButtonHovered] = rgba(212, 220, 232);
            c[ImGuiCol_ButtonActive] = rgba(190, 204, 224);
            c[ImGuiCol_Header] = rgba(214, 224, 238);
            c[ImGuiCol_HeaderHovered] = rgba(196, 212, 232);
            c[ImGuiCol_HeaderActive] = rgba(176, 198, 224);
            c[ImGuiCol_Separator] = rgba(188, 194, 204);
            c[ImGuiCol_SeparatorHovered] = rgba(15, 76, 129);
            c[ImGuiCol_SeparatorActive] = rgba(15, 76, 129);
            c[ImGuiCol_CheckMark] = rgba(15, 76, 129);
            c[ImGuiCol_SliderGrab] = rgba(15, 76, 129);
            c[ImGuiCol_SliderGrabActive] = rgba(11, 58, 98);
            apply_tab_colors(c, rgba(222, 226, 232), rgba(206, 214, 226), rgba(242, 244, 247), rgba(212, 216, 224));
            apply_light_plot_style(p);
            set_common_metrics(s, p);
            return light_plot_palette(false);
        }

        ImGui::StyleColorsDark(&s);
        c[ImGuiCol_Text] = rgba(228, 231, 236);
        c[ImGuiCol_TextDisabled] = rgba(138, 144, 154);
        c[ImGuiCol_WindowBg] = rgba(32, 35, 40);
        c[ImGuiCol_ChildBg] = rgba(26, 28, 33);
        c[ImGuiCol_PopupBg] = rgba(36, 39, 45);
        c[ImGuiCol_Border] = rgba(62, 67, 76);
        c[ImGuiCol_FrameBg] = rgba(44, 48, 55);
        c[ImGuiCol_FrameBgHovered] = rgba(56, 61, 70);
        c[ImGuiCol_FrameBgActive] = rgba(68, 74, 84);
        c[ImGuiCol_TitleBg] = rgba(24, 26, 30);
        c[ImGuiCol_TitleBgActive] = rgba(42, 46, 53);
        c[ImGuiCol_TitleBgCollapsed] = rgba(24, 26, 30);
        c[ImGuiCol_MenuBarBg] = rgba(24, 26, 30);
        c[ImGuiCol_Button] = rgba(50, 54, 62);
        c[ImGuiCol_ButtonHovered] = rgba(68, 73, 83);
        c[ImGuiCol_ButtonActive] = rgba(84, 90, 102);
        c[ImGuiCol_Header] = rgba(56, 61, 70);
        c[ImGuiCol_HeaderHovered] = rgba(74, 80, 92);
        c[ImGuiCol_HeaderActive] = rgba(186, 118, 26, 0.70f);
        c[ImGuiCol_Separator] = rgba(62, 67, 76);
        c[ImGuiCol_SeparatorHovered] = rgba(212, 148, 58);
        c[ImGuiCol_SeparatorActive] = rgba(212, 148, 58);
        c[ImGuiCol_CheckMark] = rgba(218, 158, 66);
        c[ImGuiCol_SliderGrab] = rgba(212, 148, 58);
        c[ImGuiCol_SliderGrabActive] = rgba(226, 170, 82);
        c[ImGuiCol_TableHeaderBg] = rgba(40, 44, 51);
        c[ImGuiCol_TableRowBg] = rgba(0, 0, 0, 0.0f);
        c[ImGuiCol_TableRowBgAlt] = rgba(255, 255, 255, 0.03f);
        c[ImGuiCol_TableBorderLight] = rgba(54, 58, 66);
        c[ImGuiCol_TableBorderStrong] = rgba(70, 75, 85);
        #ifdef IMGUI_HAS_DOCK
            c[ImGuiCol_DockingPreview] = rgba(212, 148, 58, 0.45f);
        #endif

        apply_tab_colors(c, rgba(36, 39, 45), rgba(62, 67, 76), rgba(54, 59, 68), rgba(28, 30, 35));

        if (theme == WorkspaceTheme::Hybrid) {
            apply_light_plot_style(p);
            set_common_metrics(s, p);
            return light_plot_palette(true);
        }

        apply_dark_plot_style(p);
        set_common_metrics(s, p);
        return dark_plot_palette();
    }

    ImVec4 heat_color(double t, bool dark_plots) {
        const float u = static_cast<float>(std::clamp(t, 0.0, 1.0));
        if (dark_plots) {
            if (u < 0.5f) {
                return lerp_color(rgba(78, 132, 196), rgba(212, 148, 58), u * 2.0f);
            }
            return lerp_color(rgba(212, 148, 58), rgba(204, 82, 75), (u - 0.5f) * 2.0f);
        }
        if (u < 0.5f) {
            return lerp_color(rgba(29, 78, 216), rgba(202, 138, 4), u * 2.0f);
        }
        return lerp_color(rgba(202, 138, 4), rgba(185, 28, 28), (u - 0.5f) * 2.0f);
    }

    ImVec4 delta_color(double delta_s, double max_abs_s, bool dark_plots) {
        const double scale = max_abs_s > 1e-9 ? max_abs_s : 0.05;
        const float norm = static_cast<float>(std::clamp(delta_s / scale, -1.0, 1.0));
        const ImVec4 neutral = dark_plots ? rgba(124, 131, 142) : rgba(120, 128, 138);
        const ImVec4 fast = dark_plots ? rgba(82, 168, 112) : rgba(21, 128, 61);
        const ImVec4 slow = dark_plots ? rgba(212, 92, 86) : rgba(185, 28, 28);
        if (norm <= 0.0f) {
            return lerp_color(neutral, fast, -norm);
        }
        return lerp_color(neutral, slow, norm);
    }
}