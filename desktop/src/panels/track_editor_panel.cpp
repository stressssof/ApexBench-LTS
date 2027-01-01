#include "panels/panels.hpp"
#include "panels/track_import_modal.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

#include "imgui.h"
#include "implot.h"

#include "apexbench/io.hpp"
#include "apexbench/track_io.hpp"
#include "app_actions.hpp"
#include "file_dialog.hpp"
#include "fixture_guard.hpp"
#include "strings.hpp"
#include "ui_helpers.hpp"


namespace apex {

    namespace {

        constexpr double kRadToDeg = 180.0 / std::numbers::pi;
        constexpr double kClosureWarnM = 0.05;

        std::filesystem::path default_tracks_dir() {
            const std::filesystem::path repo_dir(APEXBENCH_REPO_DIR);
            const std::filesystem::path p = repo_dir / "engine" / "data" / "tracks";
            std::error_code ec;
            if (std::filesystem::exists(p, ec) && std::filesystem::is_directory(p, ec)) {
                return p;
            }
            return repo_dir;
        }

        apexbench::TrackConfig make_default_track() {
            apexbench::TrackConfig t{};
            t.schema_version = "1.0";
            t.name = "Custom Oval Track";
            t.closed_loop = true;
            t.air_density_kgpm3 = 1.225;
            t.segments = {
                {"Main Straight", apexbench::SegmentType::Straight, 100.0, 0.0, 1.0},
                apexbench::make_arc_segment("Turn 1", apexbench::SegmentType::LeftCorner, 25.0, 180.0, 1.0),
                {"Back Straight", apexbench::SegmentType::Straight, 100.0, 0.0, 1.0},
                apexbench::make_arc_segment("Turn 2", apexbench::SegmentType::LeftCorner, 25.0, 180.0, 1.0)
            };
            return t;
        }

        void set_track_status(AppState& state, const std::string& msg, bool is_error) {
            state.track_editor_status = msg;
            state.track_editor_status_is_error = is_error;
        }

        bool load_track_into_editor(AppState& state, const std::filesystem::path& path) {
            try {
                state.editor_track = apexbench::load_track_json(path);
                state.editor_track_path = path;
                state.track_editor_loaded = true;
                state.track_editor_dirty = false;
                state.track_import.has_applied_overlay = false;
                state.track_import.overlay_on_editor = false;
                set_track_status(state, "Loaded " + path_to_utf8(path.filename()), false);
                return true;
            } catch (const std::exception& ex) {
                set_track_status(state, std::string("Load error: ") + ex.what(), true);
                return false;
            }
        }

        bool save_editor_track(AppState& state, bool force_dialog) {
            std::filesystem::path target = state.editor_track_path;
            const bool current_is_protected = is_protected_track_fixture(target);
            if (force_dialog || target.empty() || current_is_protected) {
                const std::string default_name = target.empty()
                    ? "custom_track.json"
                    : (current_is_protected
                        ? make_copy_filename(target, "custom_track.json")
                        : path_to_utf8(target.filename()));
                const auto picked = save_json_dialog("Save track JSON", default_tracks_dir(), default_name);
                if (!picked.has_value()) {
                    return false;
                }
                target = *picked;
            }

            if (is_protected_track_fixture(target)) {
                set_track_status(
                    state,
                    "Protected fixture: cannot overwrite " + path_to_utf8(target.filename()) + ". Save under a different filename.",
                    true
                );
                return false;
            }

            try {
                apexbench::save_track_json(target, state.editor_track);
                state.editor_track_path = target;
                state.selected_track_path = target;
                state.track_editor_dirty = false;
                refresh_asset_lists(state);
                set_track_status(state, "Saved " + path_to_utf8(target.filename()), false);
                return true;
            } catch (const std::exception& ex) {
                set_track_status(state, std::string("Save error: ") + ex.what(), true);
                return false;
            }
        }

        void ensure_track_editor_initialized(AppState& state) {
            if (state.track_editor_loaded) {
                return;
            }
            if (state.track_files.empty()) {
                refresh_asset_lists(state);
            }
            std::filesystem::path candidate = state.selected_track_path;
            if (candidate.empty() && !state.track_files.empty()) {
                candidate = state.track_files.front();
            }
            if (!candidate.empty() && load_track_into_editor(state, candidate)) {
                return;
            }
            state.editor_track = make_default_track();
            state.editor_track_path.clear();
            state.track_editor_loaded = true;
            state.track_editor_dirty = false;
        }

        int segment_type_to_idx(apexbench::SegmentType type) {
            if (type == apexbench::SegmentType::LeftCorner) return 1;
            if (type == apexbench::SegmentType::RightCorner) return 2;
            return 0;
        }

        apexbench::SegmentType idx_to_segment_type(int idx) {
            if (idx == 1) return apexbench::SegmentType::LeftCorner;
            if (idx == 2) return apexbench::SegmentType::RightCorner;
            return apexbench::SegmentType::Straight;
        }

        void draw_cross_marker(
            const char* h_label,
            const char* v_label,
            double x,
            double y,
            double half_size,
            const ImVec4& color,
            float thickness = 2.2f
        ) {
            const double hx[2] = {x - half_size, x + half_size};
            const double hy[2] = {y, y};
            const double vx[2] = {x, x};
            const double vy[2] = {y - half_size, y + half_size};
            ImPlot::PlotLine(h_label, hx, hy, 2, line_spec(color, thickness));
            ImPlot::PlotLine(v_label, vx, vy, 2, line_spec(color, thickness));
        }
    }

    void render_track_editor_window(AppState& state) {
        const auto& txt = apex::ui_text();
        if (!ImGui::Begin(txt.win_track_editor)) {
            ImGui::End();
            return;
        }

        ensure_track_editor_initialized(state);
        apexbench::TrackConfig& t = state.editor_track;
        bool changed = false;

        if (ImGui::Button("Open JSON...")) {
            const auto picked = open_json_dialog("Open track JSON", default_tracks_dir());
            if (picked.has_value()) {
                load_track_into_editor(state, *picked);
            }
        }

        ImGui::SameLine();
        if (ImGui::Button("Import CSV / GPX...")) {
            open_track_import_workflow(state);
        }

        ImGui::SameLine();
        if (ImGui::Button("Load Solver Selected")) {
            if (!state.selected_track_path.empty()) {
                load_track_into_editor(state, state.selected_track_path);
            } else {
                set_track_status(state, "No track selected in Solver panel.", true);
            }
        }
        ImGui::SameLine();
        if (ImGui::Button("New Oval")) {
            state.editor_track = make_default_track();
            state.editor_track_path.clear();
            state.track_editor_dirty = true;
            set_track_status(state, "Created new oval template (unsaved).", false);
        }
        
        const bool is_protected = is_protected_track_fixture(state.editor_track_path);
        ImGui::SameLine();
        ImGui::BeginDisabled(is_protected);
        if (ImGui::Button("Save")) {
            save_editor_track(state, false);
        }
        if (is_protected && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
            ImGui::SetTooltip("Protected base fixture. Use \"Save As...\" to create a copy.");
        }
        ImGui::EndDisabled();
        ImGui::SameLine();
        if (ImGui::Button("Save As...")) {
            save_editor_track(state, true);
        }
        ImGui::SameLine();
        if (ImGui::Button(is_protected ? "Save Copy & Run" : "Save & Run")) {
            if (is_protected && !state.track_editor_dirty) {
                state.selected_track_path = state.editor_track_path;
                run_solver_from_ui(state);
            } else if (save_editor_track(state, is_protected)) {
                run_solver_from_ui(state);
            }
        }
        if (is_protected && ImGui::IsItemHovered()) {
            ImGui::SetTooltip(
                state.track_editor_dirty
                    ? "Opens Save As before running so the base fixture stays untouched."
                    : "Runs the solver with this fixture without rewriting the file."
            );
        }

        const std::string file_label = state.editor_track_path.empty()
            ? "(unsaved new track)"
            : path_to_utf8(state.editor_track_path.filename());
        ImGui::SameLine(0.0f, 14.0f);
        ImGui::TextColored(
            state.track_editor_dirty ? state.palette.loss_text : state.palette.muted_text,
            "%s%s",
            file_label.c_str(),
            state.track_editor_dirty ? " *" : ""
        );
        if (is_protected) {
            ImGui::SameLine(0.0f, 8.0f);
            ImGui::TextColored(state.palette.loss_text, "[FIXTURE]");
        }


        ImGui::SameLine(0.0f, 14.0f);
        ImGui::TextColored(
            state.track_editor_dirty ? state.palette.loss_text : state.palette.muted_text,
            "%s%s",
            file_label.c_str(),
            state.track_editor_dirty ? " *" : ""
        );

        if (!state.track_editor_status.empty()) {
            ImGui::TextColored(
                state.track_editor_status_is_error ? state.palette.loss_text : state.palette.gain_text,
                "%s",
                state.track_editor_status.c_str()
            );
        }

        ImGui::Separator();

        if (ImGui::BeginTable("te_split", 2, ImGuiTableFlags_Resizable | ImGuiTableFlags_BordersInnerV)) {
            ImGui::TableSetupColumn("Segments", ImGuiTableColumnFlags_WidthStretch, 0.50f);
            ImGui::TableSetupColumn("Preview", ImGuiTableColumnFlags_WidthStretch, 0.50f);
            ImGui::TableNextRow();

            ImGui::TableSetColumnIndex(0);
            if (ImGui::BeginChild("te_params_scroll", ImVec2(0.0f, 0.0f), false)) {
                if (ImGui::CollapsingHeader("Track Metadata", ImGuiTreeNodeFlags_DefaultOpen)) {
                    char name_buf[128]{};
                    std::snprintf(name_buf, sizeof(name_buf), "%s", t.name.c_str());
                    if (ImGui::InputText("Name", name_buf, sizeof(name_buf))) {
                        t.name = name_buf;
                        changed = true;
                    }
                    changed |= ImGui::Checkbox("Closed loop", &t.closed_loop);
                    changed |= ImGui::InputDouble("Air density [kg/m^3]", &t.air_density_kgpm3, 0.005, 0.05, "%.4f");
                    ImGui::InputDouble("Preview ds [m]", &state.track_preview_ds_m, 0.25, 1.0, "%.2f");
                    state.track_preview_ds_m = std::clamp(state.track_preview_ds_m, 0.25, 10.0);
                }

                if (ImGui::CollapsingHeader("Add Segment Builder", ImGuiTreeNodeFlags_DefaultOpen)) {
                    static const char* kTypes[] = {"Straight", "Left Corner", "Right Corner"};
                    ImGui::Combo("New type", &state.track_add_type_idx, kTypes, 3);
                    if (state.track_add_type_idx == 0) {
                        ImGui::InputDouble("New length [m]", &state.track_add_length_m, 5.0, 20.0, "%.2f");
                    } else {
                        ImGui::InputDouble("New radius [m]", &state.track_add_radius_m, 1.0, 5.0, "%.2f");
                        ImGui::InputDouble("New angle [deg]", &state.track_add_angle_deg, 5.0, 15.0, "%.1f");
                        const double arc_len = std::max(0.0, state.track_add_radius_m) * std::max(0.0, state.track_add_angle_deg) * (std::numbers::pi / 180.0);
                        ImGui::TextColored(state.palette.muted_text, "Computed arc length: %.2f m", arc_len);
                    }
                    ImGui::InputDouble("New grip scale", &state.track_add_grip_scale, 0.05, 0.1, "%.2f");
                    if (ImGui::InputDouble("New banking [deg]", &state.track_add_banking_deg, 1.0, 5.0, "%.1f")) {
                        state.track_add_banking_deg = std::clamp(state.track_add_banking_deg, -45.0, 45.0);
                    }
                    if (ImGui::InputDouble("New grade [deg]", &state.track_add_grade_deg, 0.5, 2.0, "%.1f")) {
                        state.track_add_grade_deg = std::clamp(state.track_add_grade_deg, -30.0, 30.0);
                    }

                    if (ImGui::Button("+ Append segment")) {
                        try {
                            const std::string seg_name = "Seg " + std::to_string(t.segments.size() + 1);
                            const apexbench::SegmentType stype = idx_to_segment_type(state.track_add_type_idx);
                            if (stype == apexbench::SegmentType::Straight) {
                                if (!std::isfinite(state.track_add_length_m) || state.track_add_length_m <= 0.0) {
                                    throw std::runtime_error("Length must be > 0 m.");
                                }
                                if (!std::isfinite(state.track_add_grip_scale) || state.track_add_grip_scale <= 0.0) {
                                    throw std::runtime_error("Grip scale must be > 0.");
                                }
                                apexbench::TrackSegment seg{};
                                seg.name = seg_name;
                                seg.type = stype;
                                seg.length_m = state.track_add_length_m;
                                seg.radius_m = 0.0;
                                seg.grip_scale = state.track_add_grip_scale;
                                seg.banking_deg = state.track_add_banking_deg;
                                seg.grade_deg = state.track_add_grade_deg;
                                t.segments.push_back(seg);
                            } else {
                                apexbench::TrackSegment seg = apexbench::make_arc_segment(
                                    seg_name,
                                    stype,
                                    state.track_add_radius_m,
                                    state.track_add_angle_deg,
                                    state.track_add_grip_scale
                                );
                                seg.banking_deg = state.track_add_banking_deg;
                                seg.grade_deg = state.track_add_grade_deg;
                                t.segments.push_back(seg);
                            }
                            changed = true;
                            set_track_status(state, "Appended " + seg_name + ".", false);
                        } catch (const std::exception& ex) {
                            set_track_status(state, ex.what(), true);
                        }
                    }

                    ImGui::SameLine();
                    if (ImGui::Button("Auto-close straight")) {
                        try {
                            const auto res = apexbench::append_closing_straight(
                                t,
                                "Closing Straight",
                                std::max(0.01, state.track_add_grip_scale)
                            );
                            if (res.ok) {
                                changed = true;
                                char buf[96]{};
                                std::snprintf(buf, sizeof(buf), "Closed loop with %.2f m straight.", res.length_m);
                                set_track_status(state, buf, false);
                            } else {
                                set_track_status(state, res.reason, true);
                            }
                        } catch (const std::exception& ex) {
                            set_track_status(state, ex.what(), true);
                        }
                    }
                }

                if (ImGui::CollapsingHeader("Segments", ImGuiTreeNodeFlags_DefaultOpen)) {
                    int move_up = -1;
                    int move_down = -1;
                    int dup_idx = -1;
                    int del_idx = -1;

                    const ImGuiTableFlags tbl_flags = ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_ScrollX;
                    if (ImGui::BeginTable("te_seg_tbl", 9, tbl_flags)) {
                        ImGui::TableSetupColumn("#", ImGuiTableColumnFlags_WidthFixed, 24.0f);
                        ImGui::TableSetupColumn("Name", ImGuiTableColumnFlags_WidthFixed, 128.0f);
                        ImGui::TableSetupColumn("Type", ImGuiTableColumnFlags_WidthFixed, 86.0f);
                        ImGui::TableSetupColumn("Len [m]", ImGuiTableColumnFlags_WidthFixed, 76.0f);
                        ImGui::TableSetupColumn("R [m]", ImGuiTableColumnFlags_WidthFixed, 70.0f);
                        ImGui::TableSetupColumn("Grip", ImGuiTableColumnFlags_WidthFixed, 60.0f);
                        ImGui::TableSetupColumn("Bank [deg]", ImGuiTableColumnFlags_WidthFixed, 76.0f);
                        ImGui::TableSetupColumn("Grade [deg]", ImGuiTableColumnFlags_WidthFixed, 76.0f);
                        ImGui::TableSetupColumn("Actions", ImGuiTableColumnFlags_WidthFixed, 108.0f);
                        ImGui::TableHeadersRow();

                        static const char* kShortTypes[] = {"Straight", "Left", "Right"};
                        for (std::size_t i = 0; i < t.segments.size(); ++i) {
                            apexbench::TrackSegment& seg = t.segments[i];
                            ImGui::PushID(static_cast<int>(i) + 3000);
                            ImGui::TableNextRow();

                            ImGui::TableSetColumnIndex(0);
                            mono_text(state.mono_font, "%zu", i + 1);

                            ImGui::TableSetColumnIndex(1);
                            char sname[96]{};
                            std::snprintf(sname, sizeof(sname), "%s", seg.name.c_str());
                            ImGui::SetNextItemWidth(-1.0f);
                            if (ImGui::InputText("##sn", sname, sizeof(sname))) {
                                seg.name = sname;
                                changed = true;
                            }

                            ImGui::TableSetColumnIndex(2);
                            int st_idx = segment_type_to_idx(seg.type);
                            ImGui::SetNextItemWidth(-1.0f);
                            if (ImGui::Combo("##st", &st_idx, kShortTypes, 3)) {
                                seg.type = idx_to_segment_type(st_idx);
                                if (seg.type == apexbench::SegmentType::Straight) {
                                    seg.radius_m = 0.0;
                                } else if (seg.radius_m <= 0.0) {
                                    seg.radius_m = 15.0;
                                }
                                changed = true;
                            }

                            ImGui::TableSetColumnIndex(3);
                            ImGui::SetNextItemWidth(-1.0f);
                            changed |= ImGui::InputDouble("##sl", &seg.length_m, 0.0, 0.0, "%.2f");

                            ImGui::TableSetColumnIndex(4);
                            const bool is_straight = (seg.type == apexbench::SegmentType::Straight);
                            ImGui::BeginDisabled(is_straight);
                            ImGui::SetNextItemWidth(-1.0f);
                            changed |= ImGui::InputDouble("##sr", &seg.radius_m, 0.0, 0.0, "%.2f");
                            ImGui::EndDisabled();
                            if (!is_straight && seg.radius_m > 0.0 && ImGui::IsItemHovered()) {
                                ImGui::SetTooltip("Arc angle: %.1f deg", (seg.length_m / seg.radius_m) * kRadToDeg);
                            }

                            ImGui::TableSetColumnIndex(5);
                            ImGui::SetNextItemWidth(-1.0f);
                            changed |= ImGui::InputDouble("##sg", &seg.grip_scale, 0.0, 0.0, "%.2f");

                            ImGui::TableSetColumnIndex(6);
                            ImGui::SetNextItemWidth(-1.0f);
                            if (ImGui::InputDouble("##sb", &seg.banking_deg, 0.0, 0.0, "%.1f")) {
                                seg.banking_deg = std::clamp(seg.banking_deg, -45.0, 45.0);
                                changed = true;
                            }
                            if (ImGui::IsItemHovered()) {
                                ImGui::SetTooltip("Peralte [-45, 45] deg");
                            }

                            ImGui::TableSetColumnIndex(7);
                            ImGui::SetNextItemWidth(-1.0f);
                            if (ImGui::InputDouble("##sgr", &seg.grade_deg, 0.0, 0.0, "%.1f")) {
                                seg.grade_deg = std::clamp(seg.grade_deg, -30.0, 30.0);
                                changed = true;
                            }
                            if (ImGui::IsItemHovered()) {
                                ImGui::SetTooltip("Pendiente [-30, 30] deg");
                            }

                            ImGui::TableSetColumnIndex(8);
                            if (ImGui::SmallButton("^") && i > 0) {
                                move_up = static_cast<int>(i);
                            }
                            ImGui::SameLine();
                            if (ImGui::SmallButton("v") && i + 1 < t.segments.size()) {
                                move_down = static_cast<int>(i);
                            }
                            ImGui::SameLine();
                            if (ImGui::SmallButton("D")) {
                                dup_idx = static_cast<int>(i);
                            }
                            ImGui::SameLine();
                            if (t.segments.size() > 1 && ImGui::SmallButton("x")) {
                                del_idx = static_cast<int>(i);
                            }
                            
                            ImGui::PopID();
                        }
                        ImGui::EndTable();
                    }

                    if (move_up > 0) {
                        const auto u = static_cast<std::size_t>(move_up);
                        std::swap(t.segments[u], t.segments[u - 1]);
                        changed = true;
                    } else if (move_down >= 0) {
                        const auto d = static_cast<std::size_t>(move_down);
                        std::swap(t.segments[d], t.segments[d + 1]);
                        changed = true;
                    } else if (dup_idx >= 0) {
                        const auto d = static_cast<std::size_t>(dup_idx);
                        apexbench::TrackSegment copy = t.segments[d];
                        copy.name += " copy";
                        t.segments.insert(t.segments.begin() + static_cast<std::ptrdiff_t>(d + 1), copy);
                        changed = true;
                    } else if (del_idx >= 0) {
                        t.segments.erase(t.segments.begin() + del_idx);
                        changed = true;
                    }
                }
            }
            ImGui::EndChild();

            ImGui::TableSetColumnIndex(1);
            if (ImGui::BeginChild("te_preview_scroll", ImVec2(0.0f, 0.0f), false)) {
                const double ds = std::clamp(state.track_preview_ds_m, 0.25, 10.0);
                const apexbench::TrackStats stats = apexbench::compute_track_stats(t, ds);

                bool valid = false;
                std::string val_error;
                apexbench::TrackGeometry geom{};
                try {
                    apexbench::validate_track_config(t, "Track Editor");
                    geom = apexbench::discretize_track(t, ds);
                    valid = true;
                } catch (const std::exception& ex) {
                    val_error = ex.what();
                }

                if (!valid) {
                    ImGui::TextColored(state.palette.loss_text, "Validation error:");
                    ImGui::TextWrapped("%s", val_error.c_str());
                } else {
                    const bool closed_ok = !t.closed_loop || (stats.closure_error_m <= kClosureWarnM);
                    mono_text(
                        state.mono_font,
                        "Length: %.2f m  |  S/L/R: %.1f / %.1f / %.1f m  |  Min R: %.1f m",
                        stats.total_length_m,
                        stats.straight_length_m,
                        stats.left_corner_length_m,
                        stats.right_corner_length_m,
                        stats.min_radius_m
                    );
                    mono_text(
                        state.mono_font,
                        "End: (%.2f, %.2f) m  |  Net heading: %.2f deg  |  Grip: %.2f..%.2f",
                        stats.end_x_m,
                        stats.end_y_m,
                        stats.net_heading_deg,
                        stats.min_grip_scale,
                        stats.max_grip_scale
                    );
                    ImGui::PushStyleColor(ImGuiCol_Text, closed_ok ? state.palette.gain_text : state.palette.loss_text);
                    mono_text(
                        state.mono_font,
                        "Closure error: %.4f m (%s)",
                        stats.closure_error_m,
                        closed_ok ? "OK" : "OPEN"
                    );
                    ImGui::PopStyleColor();

                    double min_grade_deg = 0.0;
                    double max_grade_deg = 0.0;
                    double max_abs_grade_deg = 0.0;
                    if (!t.segments.empty()) {
                        min_grade_deg = t.segments.front().grade_deg;
                        max_grade_deg = t.segments.front().grade_deg;
                        for (const auto& seg : t.segments) {
                            min_grade_deg = std::min(min_grade_deg, seg.grade_deg);
                            max_grade_deg = std::max(max_grade_deg, seg.grade_deg);
                            max_abs_grade_deg = std::max(max_abs_grade_deg, std::abs(seg.grade_deg));
                        }
                    }

                    double min_elev_m = 0.0;
                    double max_elev_m = 0.0;
                    if (!geom.points.empty()) {
                        min_elev_m = geom.points.front().elevation_m;
                        max_elev_m = geom.points.front().elevation_m;
                        for (const auto& pt : geom.points) {
                            min_elev_m = std::min(min_elev_m, pt.elevation_m);
                            max_elev_m = std::max(max_elev_m, pt.elevation_m);
                        }
                    }
                    const double net_elev_m = geom.points.empty()
                        ? 0.0
                        : (geom.points.back().elevation_m - geom.points.front().elevation_m);

                    mono_text(
                        state.mono_font,
                        "Grade: %.1f..%.1f deg  |  Elevation: %.2f..%.2f m  |  Net dZ: %+.2f m",
                        min_grade_deg,
                        max_grade_deg,
                        min_elev_m,
                        max_elev_m,
                        net_elev_m
                    );

                    static const char* kPreviewColors[] = {"By Segment Type", "By Grip Scale", "By Grade [deg]"};
                    state.track_preview_color_idx = std::clamp(state.track_preview_color_idx, 0, 2);
                    ImGui::SetNextItemWidth(180.0f);
                    ImGui::Combo("Preview color", &state.track_preview_color_idx, kPreviewColors, 3);
                    if (state.track_import.has_applied_overlay) {
                        ImGui::SameLine(0.0f, 12.0f);
                        ImGui::Checkbox("Show raw import", &state.track_import.overlay_on_editor);
                    }

                    double min_x = 0.0;
                    double max_x = 0.0;
                    double min_y = 0.0;
                    double max_y = 0.0;
                    for (const auto& pt : geom.points) {
                        min_x = std::min(min_x, pt.x_m);
                        max_x = std::max(max_x, pt.x_m);
                        min_y = std::min(min_y, pt.y_m);
                        max_y = std::max(max_y, pt.y_m);
                    }
                    const double span = std::max({10.0, max_x - min_x, max_y - min_y});
                    const double marker_half = span * 0.02;

                    if (ImPlot::BeginPlot("Track 2D Preview##te_map", ImVec2(-1.0f, 320.0f), ImPlotFlags_Equal)) {
                        ImPlot::SetupAxes("X [m]", "Y [m]");
                        ImPlot::SetupLegend(ImPlotLocation_NorthEast);

                        bool shown_straight = false;
                        bool shown_left = false;
                        bool shown_right = false;
                        const double grip_span = std::max(1e-6, stats.max_grip_scale - stats.min_grip_scale);
                        const double grade_span = std::max(1.0, max_abs_grade_deg);

                        std::size_t idx = 0;
                        while (idx < geom.points.size()) {
                            const std::size_t seg_i = geom.points[idx].segment_index;
                            std::vector<double> sx;
                            std::vector<double> sy;
                            while (idx < geom.points.size() && geom.points[idx].segment_index == seg_i) {
                                sx.push_back(geom.points[idx].x_m);
                                sy.push_back(geom.points[idx].y_m);
                                ++idx;
                            }
                            if (idx < geom.points.size()) {
                                sx.push_back(geom.points[idx].x_m);
                                sy.push_back(geom.points[idx].y_m);
                            } else {
                                sx.push_back(geom.end_x_m);
                                sy.push_back(geom.end_y_m);
                            }

                            const apexbench::SegmentType stype = t.segments[seg_i].type;
                            ImVec4 col = state.palette.trace_primary;
                            std::string lbl;
                            if (state.track_preview_color_idx == 1) {
                                const double g = t.segments[seg_i].grip_scale;
                                const double norm = (stats.max_grip_scale - stats.min_grip_scale > 1e-6)
                                    ? (g - stats.min_grip_scale) / grip_span
                                    : 0.7;
                                col = heat_color(norm, state.palette.dark_plots);
                                lbl = "##seg_grip_" + std::to_string(seg_i);
                            } else if (state.track_preview_color_idx == 2) {
                                const double gr = t.segments[seg_i].grade_deg;
                                const double norm = (max_abs_grade_deg > 1e-6)
                                    ? std::clamp(0.5 + 0.5 * (gr / grade_span), 0.0, 1.0)
                                    : 0.5;
                                col = heat_color(norm, state.palette.dark_plots);
                                lbl = "##seg_grade_" + std::to_string(seg_i);
                            } else if (stype == apexbench::SegmentType::LeftCorner) {
                                col = state.palette.trace_long;
                                lbl = shown_left ? ("##seg_l_" + std::to_string(seg_i)) : "Left";
                                shown_left = true;
                            } else if (stype == apexbench::SegmentType::RightCorner) {
                                col = state.palette.trace_lat;
                                lbl = shown_right ? ("##seg_r_" + std::to_string(seg_i)) : "Right";
                                shown_right = true;
                            } else {
                                col = state.palette.trace_primary;
                                lbl = shown_straight ? ("##seg_s_" + std::to_string(seg_i)) : "Straight";
                                shown_straight = true;
                            }

                            ImPlot::PlotLine(
                                lbl.c_str(),
                                sx.data(),
                                sy.data(),
                                static_cast<int>(sx.size()),
                                line_spec(col, 2.5f)
                            );
                        }

                        draw_cross_marker("Start", "##start_v", 0.0, 0.0, marker_half, state.palette.gain_text);
                        if (stats.closure_error_m > kClosureWarnM) {
                            const double gx[2] = {geom.end_x_m, 0.0};
                            const double gy[2] = {geom.end_y_m, 0.0};
                            ImPlot::PlotLine("Closure gap", gx, gy, 2, line_spec(state.palette.loss_text, 1.8f));
                            draw_track_import_raw_overlay(state);
                            draw_cross_marker("End", "##end_v", geom.end_x_m, geom.end_y_m, marker_half, state.palette.loss_text);
                        }

                        ImPlot::EndPlot();
                    }

                    std::vector<double> s_vals;
                    std::vector<double> k_vals;
                    std::vector<double> elev_vals;
                    std::vector<double> grade_vals;
                    s_vals.reserve(geom.points.size());
                    k_vals.reserve(geom.points.size());
                    elev_vals.reserve(geom.points.size());
                    grade_vals.reserve(geom.points.size());
                    for (const auto& pt : geom.points) {
                        s_vals.push_back(pt.s_m);
                        k_vals.push_back(pt.curvature_1pm);
                        elev_vals.push_back(pt.elevation_m);
                        grade_vals.push_back(pt.grade_rad * kRadToDeg);
                    }

                    if (ImPlot::BeginPlot("Curvature profile (1/R)##te_curv", ImVec2(-1.0f, 165.0f))) {
                        ImPlot::SetupAxes("Distance [m]", "Curvature [1/m]");
                        ImPlot::PlotLine(
                            "kappa(s)",
                            s_vals.data(),
                            k_vals.data(),
                            static_cast<int>(s_vals.size()),
                            line_spec(state.palette.trace_primary, 1.8f)
                        );
                        ImPlot::EndPlot();
                    }

                    if (ImPlot::BeginPlot("Elevation profile [m]##te_elev", ImVec2(-1.0f, 150.0f))) {
                        ImPlot::SetupAxes("Distance [m]", "Elevation [m]");
                        ImPlot::PlotLine(
                            "z(s)",
                            s_vals.data(),
                            elev_vals.data(),
                            static_cast<int>(s_vals.size()),
                            line_spec(state.palette.trace_long, 2.0f)
                        );
                        ImPlot::EndPlot();
                    }

                    if (ImPlot::BeginPlot("Grade profile [deg]##te_grade", ImVec2(-1.0f, 125.0f))) {
                        ImPlot::SetupAxes("Distance [m]", "Grade [deg]");
                        ImPlot::PlotLine(
                            "grade(s)",
                            s_vals.data(),
                            grade_vals.data(),
                            static_cast<int>(s_vals.size()),
                            line_spec(state.palette.trace_lat, 1.8f)
                        );
                        ImPlot::EndPlot();
                    }
                }
            }
            ImGui::EndChild();

            ImGui::EndTable();
        }

        if (changed) {
            state.track_editor_dirty = true;
        }

        render_track_import_modal(state);
        ImGui::End();
    }
}

