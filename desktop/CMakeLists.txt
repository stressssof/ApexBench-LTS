cmake_minimum_required(VERSION 3.20)
project(ApexBenchDesktop LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(OpenGL REQUIRED)
set(GLFW_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party/glfw)
if(NOT EXISTS "${GLFW_DIR}/CMakeLists.txt")
    message(FATAL_ERROR "Missing GLFW in ${GLFW_DIR}. Clone GLFW first.")
endif()

set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)

add_subdirectory(
    ${GLFW_DIR}
    ${CMAKE_CURRENT_BINARY_DIR}/glfw_build
    EXCLUDE_FROM_ALL
)

set(IMGUI_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party/imgui)
set(IMPLOT_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party/implot)

if(NOT EXISTS "${IMGUI_DIR}/imgui.cpp")
    message(FATAL_ERROR "Missing Dear ImGui in ${IMGUI_DIR}. Clone docking branch first.")
endif()
if(NOT EXISTS "${IMPLOT_DIR}/implot.cpp")
    message(FATAL_ERROR "Missing ImPlot in ${IMPLOT_DIR}. Clone ImPlot first.")
endif()

# Reuse apexbench_core without forcing engine CLI/test targets into default build
add_subdirectory(
    ${CMAKE_CURRENT_SOURCE_DIR}/../engine
    ${CMAKE_CURRENT_BINARY_DIR}/engine_build
    EXCLUDE_FROM_ALL
)

add_library(imgui_implot STATIC
    ${IMGUI_DIR}/imgui.cpp
    ${IMGUI_DIR}/imgui_draw.cpp
    ${IMGUI_DIR}/imgui_tables.cpp
    ${IMGUI_DIR}/imgui_widgets.cpp
    ${IMGUI_DIR}/backends/imgui_impl_glfw.cpp
    ${IMGUI_DIR}/backends/imgui_impl_opengl3.cpp
    ${IMPLOT_DIR}/implot.cpp
    ${IMPLOT_DIR}/implot_items.cpp
)

target_include_directories(imgui_implot
    PUBLIC
        ${IMGUI_DIR}
        ${IMGUI_DIR}/backends
        ${IMPLOT_DIR}
)

target_link_libraries(imgui_implot
    PUBLIC
        glfw
        OpenGL::GL
)

add_executable(apexbench_desktop
    src/main.cpp
    src/app_actions.cpp
    src/ui_helpers.cpp
    src/data_loader.cpp
    src/theme.cpp
    src/file_dialog.cpp
    src/core_bridge.cpp
    src/panels/menu_toolbar.cpp
    src/panels/session_panel.cpp
    src/panels/solver_panel.cpp
    src/panels/track_panel.cpp
    src/panels/gg_panel.cpp
    src/panels/channels_panel.cpp
    src/panels/tire_curves_panel.cpp
    src/panels/tire_curves_panel.cpp
    src/panels/vehicle_editor_panel.cpp
    src/panels/track_editor_panel.cpp
    src/panels/track_editor_panel.cpp
    src/panels/track_import_modal.cpp
    src/panels/sector_panel.cpp
    src/panels/sector_panel.cpp
    src/panels/sweep_panel.cpp
)

target_include_directories(apexbench_desktop
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)

target_include_directories(apexbench_desktop
    SYSTEM PRIVATE
        ${IMGUI_DIR}
        ${IMGUI_DIR}/backends
        ${IMPLOT_DIR}
        ${CMAKE_CURRENT_SOURCE_DIR}/../engine/third_party
)

target_link_libraries(apexbench_desktop
    PRIVATE
        apexbench_core
        imgui_implot
)

if(WIN32)
    target_link_libraries(apexbench_desktop PRIVATE comdlg32)
endif()

target_compile_definitions(apexbench_desktop
    PRIVATE
        APEXBENCH_REPO_DIR="${CMAKE_CURRENT_SOURCE_DIR}/.."
)

if(MSVC)
    target_compile_options(apexbench_desktop PRIVATE /W4 /permissive-)
else()
    target_compile_options(apexbench_desktop PRIVATE -Wall -Wextra -Wpedantic)
endif()