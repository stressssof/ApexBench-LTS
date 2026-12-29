#include "panels/track_import_modal.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <string>
#include <system_error>
#include <vector>

#include "imgui.h"
#include "implot.h"

#include "apexbench/io.hpp"
#include "apexbench/track_import.hpp"
#include "file_dialog.hpp"
#include "ui_helpers.hpp"

namespace apex {

    namespace {

        constexpr const char* kImportPopupTitle = "Import Track (CSV / GPX)";
        constexpr double kClosureWarnM = 1.0;

        std::filesystem::path default_imports_dir() {
            const std::filesystem::path repo_dir(APEXBENCH_REPO_DIR);
            const std::filesystem::path p = repo_dir / "engine" / "data" / "imports";
            std::error_code ec;
            if (std::filesystem::exists(p, ec) && std::filesystem::is_directory(p, ec)) {
                return p;
            }
            const std::filesystem::path tracks_dir = repo_dir / "engine" / "data" / "tracks";
            if (std::filesystem::exists(tracks_dir, ec) && std::filesystem::is_directory(tracks_dir, ec)) {
                return tracks_dir;   
            }
            return repo_dir;
        }

        int format_to_combo_idx(apexbench::ImportFormat fmt) {
            if (fmt == apexbench::ImportFormat::XyCsv) return 1;
            if (fmt == apexbench::ImportFormat::GpsCsv) return 2;
            if (fmt == apexbench::ImportFormat::Gpx) return 3;
            return 0;
        }

        apexbench::ImportFormat combo_idx_to_format(int idx) {
            if (idx == 1) return apexbench::ImportFormat::XyCsv;
            if (idx == 2) return apexbench::ImportFormat::GpsCsv;
            if (idx == 3) return apexbench::ImportFormat::Gpx;
            return apexbench::ImportFormat::Auto;
        }

        void build_aligned_polyline(
            const std::vector<apexbench::ImportPointXY>& raw,
            bool closed_loop,
            bool align_to_origin,
            std::vector<double>& out_x,
            std::vector<double>& out_y
        ) {
            out_x.clear();
            out_y.clear();
            if (raw.empty()) {
                return;
            }

            const double x0 = align_to_origin ? raw.front().x_m : 0.0;
            const double y0 = align_to_origin ? raw.front().y_m : 0.0;
            double cos_a = 1.0;
            double sin_a = 0.0;
            if (align_to_origin && raw.size() >= 2) {
                std::size_t ref_i = 1;
                for (std::size_t i = 1; i < raw.size(); ++i) {
                    if (std::hypot(raw[i].x_m - x0, raw[i].y_m - y0) >= 1.0) {
                        ref_i = i;
                        break;
                    }
                }
                const double dx = raw[ref_i].x_m - x0;
                const double dy = raw[ref_i].y_m - y0;
                const double norm = std::hypot(dx, dy);
                if (norm > 1e-6) {
                    const double theta = std::atan2(dy, dx);
                    cos_a = std::cos(-theta);
                    sin_a = std::sin(-theta);
                }
            }

            out_x.reserve(raw.size() + (closed_loop ? 1u : 0u));
            out_y.reserve(raw.size() + (closed_loop ? 1u : 0u));
            for (const auto& p : raw) {
                const double dx = p.x_m - x0;
                const double dy = p.y_m - y0;
                out_x.push_back(dx * cos_a - dy * sin_a);
                out_y.push_back(dx * sin_a + dy * cos_a);
            }
            if (closed_loop && raw.size() >= 3) {
                const double gap = std::hypot(out_x.back() - out_x.front(), out_y.back() - out_y.front());
                if (gap > 1e-3) {
                    out_x.push_back(out_x.front());
                    out_y.push_back(out_y.front());
                }
            }
        }

        void recompute_import_preview(AppState& state) {
            TrackImportUiState& ti = state.track_import;
            if (ti.source_path.empty()) {
                ti.has_preview = false;
                ti.has_error = true;
                ti.status = "Select a CSV or GPX file to import.";
                return;
            }

            try {
                ti.preview = apexbench::import_track_file(ti.source_path, ti.options);
                ti.has_preview = true;
                ti.has_error = false;
                char buf[160]{};
                std::snprintf(
                    buf,
                    sizeof(buf),
                    "Parsed %s (%zu pts -> %zu segments, %.1f m).",
                    apexbench::import_format_to_string(ti.preview.stats.detected_format).c_str(),
                    ti.preview.stats.raw_point_count,
                    ti.preview.stats.segment_count,
                    ti.preview.stats.fitted_length_m
                );
                ti.status = buf;
            } catch (const std::exception& ex) {
                ti.has_preview = false;
                ti.has_error = true;
                ti.status = std::string("Import error: ") + ex.what();
            }
        }

        void pick_import_file(AppState& state, bool open_modal) {
            const std::filesystem::path init_dir = state.track_import.source_path.empty()
                ? default_imports_dir()
                : state.track_import.source_path.parent_path();
            const auto picked = open_track_import_dialog("Import track CSV / GPX", init_dir);
            if (!picked.has_value()) {
                return;
            }
            state.track_import.source_path = *picked;
            state.track_import.options.format = apexbench::ImportFormat::Auto;
            state.track_import.options.track_name.clear();
            recompute_import_preview(state);
            if (open_modal) {
                state.track_import.request_open = true;
                state.track_import.modal_open = true;
            }
        }

        void draw_fitted_segments_preview(
            const AppState& state,
            const apexbench::TrackConfig& track,
            const apexbench::TrackGeometry& geom
        ) {
            bool shown_s = false;
            bool shown_l = false;
            bool shown_r = false;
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

                const apexbench::SegmentType stype = track.segments[seg_i].type;
                ImVec4 col = state.palette.trace_primary;
                std::string lbl;
                if (stype == apexbench::SegmentType::LeftCorner) {
                    col = state.palette.trace_long;
                    lbl = shown_l ? ("##imp_l_" + std::to_string(seg_i)) : "Fitted Left";
                    shown_l = true;
                } else if (stype == apexbench::SegmentType::RightCorner) {
                    col = state.palette.trace_lat;
                    lbl = shown_r ? ("##imp_r_" + std::to_string(seg_i)) : "Fitted Right";
                    shown_r = true;
                } else {
                    col = state.palette.trace_primary;
                    lbl = shown_s ? ("##imp_s_" + std::to_string(seg_i)) : "Fitted Straight";
                    shown_s = true;
                }

                ImPlot::PlotLine(
                    lbl.c_str(),
                    sx.data(),
                    sy.data(),
                    static_cast<int>(sx.size()),
                    line_spec(col, 2.3f)    
                );
            }
        }
    }

    void open_track_import_workflow(AppState& state) {
        pick_import_file(state, true);
    }

    void draw_track_import_raw_overlay(const AppState& state) {
        const TrackImportUiState& ti = state.track_import;
        if (!ti.has_applied_overlay || !ti.overlay_on_editor || ti.preview.raw_points_xy.empty()) {
            return;
        }
        std::vector<double> rx;
        std::vector<double> ry;
        build_aligned_polyline(
            ti.preview.raw_points_xy,
            ti.options.closed_loop,
            ti.align_raw_overlay,
            rx,
            ry
        );
        if (!rx.empty()) {
            ImPlot::PlotLine(
                "Raw import",
                rx.data(),
                ry.data(),
                static_cast<int>(rx.size()),
                line_spec(state.palette.trace_ref, 1.5f)
            );
        }
    }

    void render_track_import_modal(AppState& state) {
        TrackImportUiState& ti = state.track_import;
        if (ti.request_open) {
            ImGui::OpenPopup(kImportPopupTitle);
            ti.request_open = false;
        }

        ImGui::SetNextWindowSize(ImVec2(980.0f, 640.0f), ImGuiCond_FirstUseEver);
        if (!ImGui::BeginPopupModal(kImportPopupTitle, &ti.modal_open)) {
            return;
        }

        if (ImGui::Button("Choose file...")) {
            pick_import_file(state, false);
        }
        ImGui::SameLine();
        if (ImGui::Button("Reset defaults")) {
            const std::string saved_name = ti.options.track_name;
            ti.options = apexbench::TrackImportOptions{};
            ti.options.track_name = saved_name;
            recompute_import_preview(state);
        }
        ImGui::SameLine();
        if (ImGui::Button("Re-import")) {
            recompute_import_preview(state);
        }
        ImGui::SameLine(0.0f, 12.0f);
        ImGui::TextColored(
            state.palette.muted_text,
            "%s",
            ti.source_path.empty() ? "(no file)" : path_to_utf8(ti.source_path.filename()).c_str()
        );

        if (!ti.status.empty()) {
            ImGui::TextColored(
                ti.has_error ? state.palette.loss_text : state.palette.gain_text,
                "%s",
                ti.status.c_str()
            );
        }

        ImGui::Separator();

        const float footer_h = 36.0f;
        if (ImGui::BeginTable("imp_split", 2, ImGuiTableFlags_Resizable | ImGuiTableFlags_BordersInnerV, ImVec2(0.0f, -footer_h))) {
            ImGui::TableSetupColumn("Options", ImGuiTableColumnFlags_WidthStretch, 0.40f);
            ImGui::TableSetupColumn("Preview", ImGuiTableColumnFlags_WidthStretch, 0.60f);
            ImGui::TableNextRow();

            ImGui::TableSetColumnIndex(0);
            if (ImGui::BeginChild("imp_opts_scroll", ImVec2(0.0f, 0.0f), false)) {
                apexbench::TrackImportOptions& opt = ti.options;
                bool dirty = false;

                static const char* kFormats[] = {"Auto Detect", "XY CSV", "GPS CSV (lat/lon)", "GPX"};
                int fmt_idx = format_to_combo_idx(opt.format);
                if (ImGui::Combo("Format", &fmt_idx, kFormats, 4)) {
                    opt.format = combo_idx_to_format(fmt_idx);
                    dirty = true;
                }

                char name_buf[128]{};
                std::snprintf(name_buf, sizeof(name_buf), "%s", opt.track_name.c_str());
                if (ImGui::InputTextWithHint("Track name", "auto (file / GPX name)", name_buf, sizeof(name_buf))) {
                    opt.track_name = name_buf;
                    dirty = true;
                }

                dirty |= ImGui::Checkbox("Closed loop", &opt.closed_loop);
                dirty |= ImGui::InputDouble("Air density [kg/m^3]", &opt.air_density_kgpm3, 0.005, 0.05, "%.4f");
                if (opt.air_density_kgpm3 <= 0.0) opt.air_density_kgpm3 = 1.225;

                dirty |= ImGui::InputDouble("Default grip scale", &opt.default_grip_scale, 0.05, 0.1, "%.2f");
                if (opt.default_grip_scale <= 0.0) opt.default_grip_scale = 1.0;

                dirty |= ImGui::InputDouble("Resample ds [m]", &opt.resample_ds_m, 0.25, 1.0, "%.2f");
                opt.resample_ds_m = std::clamp(opt.resample_ds_m, 0.1, 10.0);

                const int prev_win = opt.smoothing_window;
                if (ImGui::InputInt("Smoothing win (0/odd)", &opt.smoothing_window, 2, 4)) {
                    if (opt.smoothing_window <= 0) {
                        opt.smoothing_window = 0;
                    } else if (opt.smoothing_window < 3) {
                        opt.smoothing_window = (prev_win == 0) ? 3 : 0;
                    } else if ((opt.smoothing_window % 2) == 0) {
                        opt.smoothing_window += (opt.smoothing_window > prev_win) ? 1 : -1;
                    }
                    opt.smoothing_window = std::min(opt.smoothing_window, 51);
                    dirty = true;
                }

                dirty |= ImGui::InputDouble("Curvature thr [1/m]", &opt.curvature_threshold_1pm, 0.001, 0.005, "%.4f");
                opt.curvature_threshold_1pm = std::clamp(opt.curvature_threshold_1pm, 0.0001, 0.5);

                dirty |= ImGui::InputDouble("Min segment len [m]", &opt.min_segment_length_m, 0.5, 2.0, "%.1f");
                opt.min_segment_length_m = std::max(0.0, opt.min_segment_length_m);

                dirty |= ImGui::InputDouble("Min corner angle [deg]", &opt.min_corner_angle_deg, 0.5, 2.0, "%.1f");
                opt.min_corner_angle_deg = std::clamp(opt.min_corner_angle_deg, 0.0, 45.0);

                ImGui::Checkbox("Align raw trace to origin/heading", &ti.align_raw_overlay);

                if (dirty) {
                    recompute_import_preview(state);
                }

                if (ti.has_preview) {
                    const auto& st = ti.preview.stats;
                    ImGui::Spacing();
                    ImGui::SeparatorText("Import summary");
                    mono_text(state.mono_font, "Format:   %s", apexbench::import_format_to_string(st.detected_format).c_str());
                    mono_text(state.mono_font, "Points:   %zu raw / %zu resampled", st.raw_point_count, st.resampled_point_count);
                    mono_text(state.mono_font, "Segments: %zu", st.segment_count);
                    mono_text(state.mono_font, "Length:   %.2f m raw / %.2f m fitted", st.raw_length_m, st.fitted_length_m);
                    mono_text(state.mono_font, "Heading:  %.2f deg", st.net_heading_deg);
                    mono_text(state.mono_font, "Grip col: %s", st.has_grip_column ? "yes" : "no (default)");

                    const bool closed_ok = !opt.closed_loop || (st.fitted_closure_error_m <= kClosureWarnM);
                    ImGui::PushStyleColor(ImGuiCol_Text, closed_ok ? state.palette.gain_text : state.palette.loss_text);
                    mono_text(
                        state.mono_font,
                        "Closure:  %.3f m raw / %.3f m fitted",
                        st.raw_closure_error_m,
                        st.fitted_closure_error_m
                    );
                    ImGui::PopStyleColor();

                    if (!st.warnings.empty()) {
                        ImGui::Spacing();
                        ImGui::TextColored(state.palette.loss_text, "Warnings:");
                        for (const std::string& w : st.warnings) {
                            ImGui::Bullet();
                            ImGui::TextWrapped("%s", w.c_str());
                        }
                    }
                }
            }
            ImGui::EndChild();

            ImGui::TableSetColumnIndex(1);
            if (ImGui::BeginChild("imp_plot_scroll", ImVec2(0.0f, 0.0f), false)) {
                if (!ti.has_preview) {
                    ImGui::TextColored(state.palette.muted_text, "Fix the import error or choose another file to preview.");
                } else {
                    apexbench::TrackGeometry geom{};
                    bool geom_ok = false;
                    try {
                        geom = apexbench::discretize_track(ti.preview.track, 1.0);
                        geom_ok = true;
                    } catch (const std::exception& ex) {
                        ImGui::TextColored(state.palette.loss_text, "Geometry error: %s", ex.what());
                    }

                    if (geom_ok) {
                        std::vector<double> rx;
                        std::vector<double> ry;
                        build_aligned_polyline(
                            ti.preview.raw_points_xy,
                            ti.options.closed_loop,
                            ti.align_raw_overlay,
                            rx,
                            ry
                        );

                        if (ImPlot::BeginPlot("Raw vs Fitted Track##imp_map", ImVec2(-1.0f, 360.0f), ImPlotFlags_Equal)) {
                            ImPlot::SetupAxes("X [m]", "Y [m]");
                            ImPlot::SetupLegend(ImPlotLocation_NorthEast);
                            if (!rx.empty()) {
                                ImPlot::PlotLine(
                                    "Raw trace",
                                    rx.data(),
                                    ry.data(),
                                    static_cast<int>(rx.size()),
                                    line_spec(state.palette.trace_ref, 1.6f)
                                );
                            }
                            draw_fitted_segments_preview(state, ti.preview.track, geom);

                            if (ti.preview.stats.fitted_closure_error_m > 0.05) {
                                const double gx[2] = {geom.end_x_m, 0.0};
                                const double gy[2] = {geom.end_y_m, 0.0};
                                ImPlot::PlotLine("Closure gap", gx, gy, 2, line_spec(state.palette.loss_text, 1.8f));
                            }
                            ImPlot::EndPlot();
                        }

                        std::vector<double> s_vals;
                        std::vector<double> k_vals;
                        s_vals.reserve(geom.points.size());
                        k_vals.reserve(geom.points.size());
                        for (const auto& pt : geom.points) {
                            s_vals.push_back(pt.s_m);
                            k_vals.push_back(pt.curvature_1pm);
                        }
                        if (ImPlot::BeginPlot("Fitted curvature (1/R)##imp_curv", ImVec2(-1.0f, 150.0f))) {
                            ImPlot::SetupAxes("Distance [m]", "Curvature [1/m]");
                            ImPlot::PlotLine(
                                "kappa(s)",
                                s_vals.data(),
                                k_vals.data(),
                                static_cast<int>(s_vals.size()),
                                line_spec(state.palette.trace_df, 1.8f)
                            );
                            ImPlot::EndPlot();
                        }
                    }
                }
            }

            ImGui::EndChild();

            ImGui::EndTable();
        }

        ImGui::Separator();

        ImGui::BeginDisabled(!ti.has_preview);
        if (ImGui::Button("Apply to Editor")) {
            state.editor_track = ti.preview.track;
            state.editor_track_path.clear();  // Obliga a guardar con Save As... sin tocar fixtures base.
            state.track_editor_loaded = true;
            state.track_editor_dirty = true;
            ti.has_applied_overlay = true;
            ti.overlay_on_editor = true;
            char msg[192]{};
            std::snprintf(
                msg,
                sizeof(msg),
                "Imported %zu segments from %s (%.1f m). Use Save As... to write JSON.",
                ti.preview.track.segments.size(),
                path_to_utf8(ti.source_path.filename()).c_str(),
                ti.preview.stats.fitted_length_m
            );
            state.track_editor_status = msg;
            state.track_editor_status_is_error = false;
            ti.modal_open = false;
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndDisabled();
        ImGui::SameLine();
        if (ImGui::Button("Cancel")) {
            ti.modal_open = false;
            ImGui::CloseCurrentPopup();
        }

        ImGui::EndPopup();
    }
}