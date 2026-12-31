#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>
#include <GLFW/glfw3.h>
#include "imgui.h"
#include "imgui_internal.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "implot.h"
#include "app_actions.hpp"
#include "app_state.hpp"
#include "panels/panels.hpp"
#include "strings.hpp"
#include "theme.hpp"

using namespace apex;

namespace {

    void build_default_layout(ImGuiID dockspace_id, const ImVec2& size) {
        const auto& txt = apex::ui_text();
        ImGui::DockBuilderRemoveNode(dockspace_id);
        ImGui::DockBuilderAddNode(dockspace_id, ImGuiDockNodeFlags_DockSpace);
        ImGui::DockBuilderSetNodeSize(dockspace_id, size);
        
        ImGuiID left = 0;
        ImGuiID right = 0;
        ImGui::DockBuilderSplitNode(dockspace_id, ImGuiDir_Left, 0.23f, &left, &right);

        ImGuiID top = 0;
        ImGuiID bottom = 0;
        ImGui::DockBuilderSplitNode(right, ImGuiDir_Up, 0.45f, &top, &bottom);

        ImGuiID top_left = 0;
        ImGuiID top_right = 0;
        ImGui::DockBuilderSplitNode(top, ImGuiDir_Left, 0.60f, &top_left, &top_right);

        ImGui::DockBuilderDockWindow(txt.win_session, left);
        ImGui::DockBuilderDockWindow(txt.win_solver, left);
        ImGui::DockBuilderDockWindow(txt.win_track, top_left);
        ImGui::DockBuilderDockWindow(txt.win_gg, top_right);
        ImGui::DockBuilderDockWindow(txt.win_channels, bottom);
        ImGui::DockBuilderDockWindow(txt.win_tires, bottom);
        ImGui::DockBuilderDockWindow(txt.win_vehicle_editor, bottom);
        ImGui::DockBuilderDockWindow(txt.win_track_editor, bottom);
        ImGui::DockBuilderDockWindow(txt.win_sectors, bottom);
        ImGui::DockBuilderDockWindow(txt.win_sweep, bottom);
        ImGui::DockBuilderDockWindow(txt.win_stint, bottom);
        ImGui::DockBuilderFinish(dockspace_id);
    }

}  // namespace

int main(int, char**) {
    if (!glfwInit()) {
        std::fprintf(stderr, "Failed to initialize GLFW.\n");
        return 1;
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_SAMPLES, 4);

    GLFWwindow* window = glfwCreateWindow(1480, 900, apex::ui_text().app_title, nullptr, nullptr);
    if (!window) {
        std::fprintf(stderr, "Failed to create GLFW window.\n");
        glfwTerminate();
        return 1;
    }

    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImPlot::CreateContext();

    ImGuiIO& io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
    io.IniFilename = "apexbench_desktop.ini";

    const std::string ui_font_path = "C:\\Windows\\Fonts\\segoeui.ttf";
    const std::string mono_font_path = "C:\\Windows\\Fonts\\consola.ttf";
    if (std::filesystem::exists(ui_font_path)) {
        io.Fonts->AddFontFromFileTTF(ui_font_path.c_str(), 16.0f);
    } else {
        io.Fonts->AddFontDefault();
    }

    AppState state{};
    if (std::filesystem::exists(mono_font_path)) {
        state.mono_font = io.Fonts->AddFontFromFileTTF(mono_font_path.c_str(), 14.5f);
    }
    state.palette = apex::apply_theme(state.theme);

    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init("#version 130");

    state.output_dir = (std::filesystem::path(APEXBENCH_REPO_DIR) / "engine" / "output").string();
    reload_session(state);

    if (std::filesystem::exists(io.IniFilename)) {
        state.reset_dock_layout = false;
    }

    while (!glfwWindowShouldClose(window)) {
        glfwPollEvents();

        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        if (ImGui::IsKeyPressed(ImGuiKey_F5, false)) {
            reload_session(state);
            refresh_asset_lists(state);
        }

        if (ImGui::IsKeyPressed(ImGuiKey_F6, false)) {
            run_solver_from_ui(state);
        }

        const ImGuiViewport* viewport = ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(viewport->WorkPos);
        ImGui::SetNextWindowSize(viewport->WorkSize);
        ImGui::SetNextWindowViewport(viewport->ID);

        const ImGuiWindowFlags host_flags =
            ImGuiWindowFlags_MenuBar | ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoResize |
            ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoBringToFrontOnFocus | ImGuiWindowFlags_NoNavFocus;

        ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(8.0f, 6.0f));
        ImGui::Begin("##MainDockHost", nullptr, host_flags);
        ImGui::PopStyleVar(3);

        render_menu_and_toolbar(state, window);

        const ImGuiID dockspace_id = ImGui::GetID("ApexBenchDockSpace");
        if (state.reset_dock_layout) {
            build_default_layout(dockspace_id, ImGui::GetContentRegionAvail());
            state.reset_dock_layout = false;
        }
        ImGui::DockSpace(dockspace_id, ImVec2(0.0f, 0.0f), ImGuiDockNodeFlags_None);
        ImGui::End();

        render_session_window(state);
        render_solver_window(state);    
        render_track_window(state);
        render_gg_window(state);
        render_channels_window(state);
        render_tire_curves_window(state);
        render_vehicle_editor_window(state);
        render_track_editor_window(state);
        render_sector_analysis_window(state);
        render_sweep_window(state);
        render_stint_window(state);

        ImGui::Render();
        int display_w = 0;
        int display_h = 0;
        glfwGetFramebufferSize(window, &display_w, &display_h);
        glViewport(0, 0, display_w, display_h);
        glClearColor(state.palette.clear_bg.x, state.palette.clear_bg.y, state.palette.clear_bg.z, state.palette.clear_bg.w);
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(window);
    }

    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImPlot::DestroyContext();
    ImGui::DestroyContext();
    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}

