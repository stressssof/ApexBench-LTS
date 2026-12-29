#include "panels/panels.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <limits>
#include <string>
#include <system_error>
#include <vector>

#include "imgui.h"
#include "implot.h"

#include "apexbench/io.hpp"
#include "apexbench/sector_analysis.hpp"
#include "apexbench/track_io.hpp"
#include "app_actions.hpp"
#include "file_dialog.hpp"
#include "strings.hpp"
#include "ui_helpers.hpp"

namespace apex {

    namespace {

        struct CachedTrackEntry {
            std::filesystem::path path;
            std::filesystem::file_time_type mtime{};
            bool valid = false;
            double total_length_m = 0.0;
            apexbench::TrackConfig track{};
            std::string error;
        };

        std::string to_lower_ascii(std::string s) {
            std::transform(s.begin(), s.end(), s.begin(), [](unsigned char ch) {
                return static_cast<char>(std::tolower(ch));
            });
            return s;
        }

        std::string sanitize_filename_part(const std::string& raw, const char* fallback) {
            std::string out;
            out.reserve(raw.size());
            for (const char ch : raw) {
                const unsigned char u = static_cast<unsigned char>(ch);
                if (std::isalnum(u) || ch == '_' || ch == '-') {
                    out.push_back(ch);
                } else if (!out.empty() && out.back() != '_') {
                    out.push_back('_');
                }
            }
            while (!out.empty() && out.back() == '_') {
                out.pop_back();
            }
            return out.empty() ? std::string(fallback) : out;
        }

        std::filesystem::path default_tracks_dir() {
            const std::filesystem::path repo_dir(APEXBENCH_REPO_DIR);
            const std::filesystem::path p = repo_dir / "engine" / "data" / "tracks";
            std::error_code ec;
            if (std::filesystem::exists(p, ec) && std::filesystem::is_directory(p, ec)) {
                return p;
            }
            return repo_dir;
        }

        std::filesystem::path default_export_dir(const AppState& state) {
            if (!state.output_dir.empty()) {
                const std::filesystem::path p(state.output_dir);
                std::error_code ec;
                if (std::filesystem::exists(p, ec) && std::filesystem::is_directory(p, ec)) {
                    return p;
                }
            }
            return default_tracks_dir();
        }

        const CachedTrackEntry& get_cached_track(const std::filesystem::path& path) {
            static std::vector<CachedTrackEntry> s_cache;

            std::error_code ec;
            const std::filesystem::file_time_type mtime = std::filesystem::last_write_time(path, ec);
            const bool mtime_ok = !ec;

            for (CachedTrackEntry& entry : s_cache) {
                if (entry.path == path) {
                    if (mtime_ok && entry.mtime == mtime && (entry.valid || !entry.error.empty())) {
                        return entry;
                    }
                    entry.mtime = mtime;
                    entry.valid = false;
                    entry.total_length_m = 0.0;
                    entry.error.clear();
                    try {
                        entry.track = apexbench::load_track_json(path);
                        entry.total_length_m = apexbench::compute_track_stats(entry.track, 1.0).total_length_m;
                        entry.valid = true;
                    } catch (const std::exception& ex) {
                        entry.error = ex.what();
                    }
                    return entry;
                }
            }

            CachedTrackEntry fresh{};
            fresh.path = path;
            fresh.mtime = mtime;
            try {
                fresh.track = apexbench::load_track_json(path);
                fresh.total_length_m = apexbench::compute_track_stats(fresh.track, 1.0).total_length_m;
                fresh.valid = true;
            } catch (const std::exception& ex) {
                fresh.error = ex.what();
            }
            s_cache.push_back(std::move(fresh));
            return s_cache.back();
        }

        double telemetry_length_m(const TelemetryData& tel) {
            if (tel.s_m.size() < 2) {
                return 0.0;
            }
            return tel.s_m.back() - tel.s_m.front();
        }

        std::filesystem::path auto_match_track_file(
            const AppState& state,
            const RunEntry& cand,
            double tol_m
        ) {
            const double cand_len = telemetry_length_m(cand.telemetry);
            const std::string want_name = cand.summary.loaded
                ? to_lower_ascii(cand.summary.track_name)
                : std::string{};
            
            std::filesystem::path best_name_match;
            std::filesystem::path best_len_match;
            double best_len_diff = std::numeric_limits<double>::infinity();

            for (const std::filesystem::path& path : state.track_files) {
                const CachedTrackEntry& entry = get_cached_track(path);
                if (!entry.valid) {
                    continue;
                }
                const double diff = std::abs(entry.total_length_m - cand_len);
                if (diff > tol_m) {
                    continue;
                }
                if (!want_name.empty() && to_lower_ascii(entry.track.name) == want_name) {
                    best_name_match = path;
                    break;
                }
                if (diff < best_len_diff) {
                    best_len_diff = diff;
                    best_len_match = path;
                }
            }

            if (!best_name_match.empty()) {
                return best_name_match;
            }
            return best_len_match;
        }

        apexbench::SectorTraceView make_trace_view(const TelemetryData& tel) {
            apexbench::SectorTraceView view{};
            view.s_m = tel.s_m;
            view.time_s = tel.time_s;
            view.v_kph = tel.v_kph;
            if (tel.g_long.size() == tel.s_m.size()) {
                view.g_long = tel.g_long;
            }
            if (tel.g_lat.size() == tel.s_m.size()) {
                view.g_lat = tel.g_lat;
            }
            return view;
        }

        std::string short_sector_tick(std::size_t idx, const std::string& name) {
            if (name.size() <= 10) {
                return name;
            }
            return "S" + std::to_string(idx + 1);
        }

        const char* short_segment_type(apexbench::SegmentType type) {
            if (type == apexbench::SegmentType::LeftCorner) return "Left";
            if (type == apexbench::SegmentType::RightCorner) return "Right";
            return "Straight";
        }

        void jump_cursor_to_sector(
            AppState& state,
            int sector_idx,
            bool has_apex,
            double apex_s_m,
            double s_start_m,
            double s_end_m
        ) {
            state.sector_ui.selected_sector_idx = sector_idx;
            state.cursor_s_m = has_apex ? apex_s_m : (0.5 * (s_start_m + s_end_m));
        }

        void draw_comparison_chart(
            AppState& state,
            const apexbench::SectorComparisonResult& cmp
        ) {
            const std::size_t n = cmp.sectors.size();
            if (n == 0) {
                return;
            }
            const bool cum_mode = (state.sector_ui.chart_mode_idx == 1);
            std::vector<double> vals(n, 0.0);
            std::vector<double> tick_pos(n, 0.0);
            std::vector<std::string> tick_str;
            tick_str.reserve(n);
            std::vector<const char*> tick_ptrs;
            tick_ptrs.reserve(n);

            double y_min = 0.0;
            double y_max = 0.0;
            for (std::size_t i = 0; i < n; ++i) {
                const auto& s = cmp.sectors[i];
                const double v = cum_mode ? s.cum_delta_s : s.delta_time_s;
                vals[i] = v;
                y_min = std::min(y_min, v);
                y_max = std::max(y_max, v);
                tick_pos[i] = static_cast<double>(i);
                tick_str.push_back(short_sector_tick(i, s.name));
            }
            for (const std::string& label : tick_str) {
                tick_ptrs.push_back(label.c_str());
            }

            const double span = std::max(0.02, y_max - y_min);
            const double pad = span * 0.18;
            const double lim_lo = std::min(y_min - pad, -0.005);
            const double lim_hi = std::max(y_max + pad, 0.005);

            ImPlot::SetNextAxisLimits(ImAxis_X1, -0.6, static_cast<double>(n) - 0.4, ImPlotCond_Always);
            ImPlot::SetNextAxisLimits(ImAxis_Y1, lim_lo, lim_hi, ImPlotCond_Always);

            const char* plot_id = cum_mode ? "##sec_cum_delta" : "##sec_delta_bars";
            const char* y_label = cum_mode ? "Cum dT [s]" : "dT [s] (cand - ref)";
            if (!ImPlot::BeginPlot(plot_id, ImVec2(-1.0f, 185.0f), ImPlotFlags_NoLegend)) {
                return;
            }

            ImPlot::SetupAxes("Sector", y_label);
            ImPlot::SetupAxisTicks(ImAxis_X1, tick_pos.data(), static_cast<int>(n), tick_ptrs.data());
            
            ImPlot::PushPlotClipRect();
            ImDrawList* dl = ImPlot::GetPlotDrawList();

            const ImU32 zero_col = ImGui::ColorConvertFloat4ToU32(state.palette.muted_text);
            const ImVec2 z0 = ImPlot::PlotToPixels(-0.6, 0.0);
            const ImVec2 z1 = ImPlot::PlotToPixels(static_cast<double>(n) - 0.4, 0.0);
            dl->AddLine(z0, z1, zero_col, 1.2f);

            int hovered_idx = -1;
            if (ImPlot::IsPlotHovered()) {
                const ImPlotPoint mp = ImPlot::GetPlotMousePos();
                const int cand_i = static_cast<int>(std::llround(mp.x));
                if (cand_i >= 0 && static_cast<std::size_t>(cand_i) < n && std::abs(mp.x - static_cast<double>(cand_i)) <= 0.42) {
                    hovered_idx = cand_i;
                }
            }

            const ImU32 gain_col = ImGui::ColorConvertFloat4ToU32(state.palette.gain_text);
            const ImU32 loss_col = ImGui::ColorConvertFloat4ToU32(state.palette.loss_text);
            const ImU32 sel_col = ImGui::ColorConvertFloat4ToU32(state.palette.cursor);

            if (!cum_mode) {
                const double half_w = 0.34;
                for (std::size_t i = 0; i < n; ++i) {
                    const double x = static_cast<double>(i);
                    const ImVec2 pa = ImPlot::PlotToPixels(x - half_w, 0.0);
                    const ImVec2 pb = ImPlot::PlotToPixels(x + half_w, vals[i]);
                    const ImVec2 p_tl(std::min(pa.x, pb.x), std::min(pa.y, pb.y));
                    const ImVec2 p_br(std::max(pa.x, pb.x), std::max(pa.y, pb.y));
                    const ImU32 fill = (vals[i] <= 0.0) ? gain_col : loss_col;
                    dl->AddRectFilled(p_tl, p_br, fill, 2.0f);
                    if (static_cast<int>(i) == state.sector_ui.selected_sector_idx || static_cast<int>(i) == hovered_idx) {
                        dl->AddRect(p_tl, p_br, sel_col, 2.0f, 0, 2.2f);
                    }
                }
            }else {
                for (std::size_t i = 1; i < n; ++i) {
                    const ImVec2 p0 = ImPlot::PlotToPixels(static_cast<double>(i - 1), vals[i - 1]);
                    const ImVec2 p1 = ImPlot::PlotToPixels(static_cast<double>(i), vals[i]);
                    const ImU32 seg_col = (vals[i] <= vals[i - 1]) ? gain_col : loss_col;
                    dl->AddLine(p0, p1, seg_col, 2.4f);
                }
                for (std::size_t i = 0; i < n; ++i) {
                    const ImVec2 pc = ImPlot::PlotToPixels(static_cast<double>(i), vals[i]);
                    const ImU32 dot_col = (vals[i] <= 0.0) ? gain_col : loss_col;
                    dl->AddCircleFilled(pc, 4.5f, dot_col);
                    if (static_cast<int>(i) == state.sector_ui.selected_sector_idx || static_cast<int>(i) == hovered_idx) {
                        dl->AddCircle(pc, 7.5f, sel_col, 0, 2.2f);
                    }
                }
            }
            ImPlot::PopPlotClipRect();

            if (hovered_idx >= 0) {
                const auto& s = cmp.sectors[static_cast<std::size_t>(hovered_idx)];
                ImGui::BeginTooltip();
                ImGui::Text("%zu. %s (%s)", s.index + 1, s.name.c_str(), short_segment_type(s.type));
                mono_text(state.mono_font, "dT: %+.3f s  |  Cum: %+.3f s", s.delta_time_s, s.cum_delta_s);
                if (s.has_apex) {
                    mono_text(
                        state.mono_font,
                        "Apex: %.1f vs %.1f kph (%+.1f)",
                        s.cand_apex_kph,
                        s.ref_apex_kph,
                        s.delta_apex_kph
                    );
                } else {
                    mono_text(
                        state.mono_font,
                        "Entry/Exit: %.1f / %.1f kph",
                        s.cand_entry_kph,
                        s.cand_exit_kph
                    );
                }
                ImGui::TextColored(state.palette.muted_text, "Click to jump cursor");
                ImGui::EndTooltip();

                if (ImGui::IsMouseClicked(ImGuiMouseButton_Left) && !ImGui::IsMouseDragging(ImGuiMouseButton_Left, 4.0f)) {
                    jump_cursor_to_sector(state, hovered_idx, s.has_apex, s.cand_apex_s_m, s.s_start_m, s.s_end_m);
                }
            }

            ImPlot::EndPlot();
        }

        void draw_single_run_chart(
            AppState& state,
            const apexbench::SectorAnalysisResult& single
        ) {
            const std::size_t n = single.sectors.size();
            if (n == 0) {
                return;
            }

            std::vector<double> tick_pos(n, 0.0);
            std::vector<std::string> tick_str;
            tick_str.reserve(n);
            std::vector<const char*> tick_ptrs;
            tick_ptrs.reserve(n);

            double y_max = 0.1;
            for (std::size_t i = 0; i < n; ++i) {
                y_max = std::max(y_max, single.sectors[i].sector_time_s);
                tick_pos[i] = static_cast<double>(i);
                tick_str.push_back(short_sector_tick(i, single.sectors[i].name));
            }
            for (const std::string& label : tick_str) {
                tick_ptrs.push_back(label.c_str());
            }

            ImPlot::SetNextAxisLimits(ImAxis_X1, -0.6, static_cast<double>(n) - 0.4, ImPlotCond_Always);
            ImPlot::SetNextAxisLimits(ImAxis_Y1, 0.0, y_max * 1.18, ImPlotCond_Always);

            if (!ImPlot::BeginPlot("##sec_time_bars", ImVec2(-1.0f, 185.0f), ImPlotFlags_NoLegend)) {
                return;
            }

            ImPlot::SetupAxes("Sector", "Time [s]");
            ImPlot::SetupAxisTicks(ImAxis_X1, tick_pos.data(), static_cast<int>(n), tick_ptrs.data());

            ImPlot::PushPlotClipRect();
            ImDrawList* dl = ImPlot::GetPlotDrawList();

            int hovered_idx = -1;
            if (ImPlot::IsPlotHovered()) {
                const ImPlotPoint mp = ImPlot::GetPlotMousePos();
                const int cand_i = static_cast<int>(std::llround(mp.x));
                if (cand_i >= 0 && static_cast<std::size_t>(cand_i) < n && std::abs(mp.x - static_cast<double>(cand_i)) <= 0.42) {
                    hovered_idx = cand_i;
                }
            }

            const ImU32 sel_col = ImGui::ColorConvertFloat4ToU32(state.palette.cursor);
            const double half_w = 0.34;
            for (std::size_t i = 0; i < n; ++i) {
                const auto& s = single.sectors[i];
                ImVec4 c = state.palette.trace_primary;
                if (s.type == apexbench::SegmentType::LeftCorner) {
                    c = state.palette.trace_long;
                } else if (s.type == apexbench::SegmentType::RightCorner) {
                    c = state.palette.trace_lat;
                }
                const double x = static_cast<double>(i);
                const ImVec2 pa = ImPlot::PlotToPixels(x - half_w, 0.0);
                const ImVec2 pb = ImPlot::PlotToPixels(x + half_w, s.sector_time_s);
                const ImVec2 p_tl(std::min(pa.x, pb.x), std::min(pa.y, pb.y));
                const ImVec2 p_br(std::max(pa.x, pb.x), std::max(pa.y, pb.y));
                dl->AddRectFilled(p_tl, p_br, ImGui::ColorConvertFloat4ToU32(c), 2.0f);
                if (static_cast<int>(i) == state.sector_ui.selected_sector_idx || static_cast<int>(i) == hovered_idx) {
                    dl->AddRect(p_tl, p_br, sel_col, 2.0f, 0, 2.2f);
                }
            }
            ImPlot::PopPlotClipRect();

            if (hovered_idx >= 0) {
                const auto& s = single.sectors[static_cast<std::size_t>(hovered_idx)];
                ImGui::BeginTooltip();
                ImGui::Text("%zu. %s (%s)", s.index + 1, s.name.c_str(), short_segment_type(s.type));
                mono_text(state.mono_font, "Time: %.3f s  |  Avg: %.1f kph", s.sector_time_s, s.avg_v_kph);
                if (s.has_apex) {
                    mono_text(state.mono_font, "Apex: %.1f kph @ %.1f m", s.apex_v_kph, s.apex_s_m);
                }
                ImGui::TextColored(state.palette.muted_text, "Click to jump cursor");
                ImGui::EndTooltip();

                if (ImGui::IsMouseClicked(ImGuiMouseButton_Left) && !ImGui::IsMouseDragging(ImGuiMouseButton_Left, 4.0f)) {
                    jump_cursor_to_sector(state, hovered_idx, s.has_apex, s.apex_s_m, s.s_start_m, s.s_end_m);
                }
            }

            ImPlot::EndPlot();
        }

        void draw_comparison_table(
            AppState& state,
            const apexbench::SectorComparisonResult& cmp
        ) {
            const ImGuiTableFlags flags = ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_ScrollX | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingFixedFit;

            if (!ImGui::BeginTable("sec_cmp_tbl", 15, flags, ImVec2(0.0f, 0.0f))) {
                return;
            }

            ImGui::TableSetupScrollFreeze(2, 1);
            ImGui::TableSetupColumn("#", ImGuiTableColumnFlags_WidthFixed, 28.0f);
            ImGui::TableSetupColumn("Sector", ImGuiTableColumnFlags_WidthFixed, 130.0f);
            ImGui::TableSetupColumn("Type", ImGuiTableColumnFlags_WidthFixed, 58.0f);
            ImGui::TableSetupColumn("Range [m]", ImGuiTableColumnFlags_WidthFixed, 96.0f);
            ImGui::TableSetupColumn("R [m]", ImGuiTableColumnFlags_WidthFixed, 54.0f);
            ImGui::TableSetupColumn("Grip", ImGuiTableColumnFlags_WidthFixed, 46.0f);
            ImGui::TableSetupColumn("Ref [s]", ImGuiTableColumnFlags_WidthFixed, 64.0f);
            ImGui::TableSetupColumn("Cand [s]", ImGuiTableColumnFlags_WidthFixed, 66.0f);
            ImGui::TableSetupColumn("dT [s]", ImGuiTableColumnFlags_WidthFixed, 68.0f);
            ImGui::TableSetupColumn("Cum dT", ImGuiTableColumnFlags_WidthFixed, 68.0f);
            ImGui::TableSetupColumn("Entry", ImGuiTableColumnFlags_WidthFixed, 64.0f);
            ImGui::TableSetupColumn("Apex (d)", ImGuiTableColumnFlags_WidthFixed, 108.0f);
            ImGui::TableSetupColumn("Exit", ImGuiTableColumnFlags_WidthFixed, 64.0f);
            ImGui::TableSetupColumn("|gLat|", ImGuiTableColumnFlags_WidthFixed, 54.0f);
            ImGui::TableSetupColumn("Brake G", ImGuiTableColumnFlags_WidthFixed, 58.0f);
            ImGui::TableHeadersRow();

            for (std::size_t i = 0; i < cmp.sectors.size(); ++i) {
                const auto& s = cmp.sectors[i];
                ImGui::PushID(static_cast<int>(i));
                ImGui::TableNextRow();

                ImGui::TableSetColumnIndex(0);
                const bool is_selected = (static_cast<int>(i) == state.sector_ui.selected_sector_idx);
                char idx_lbl[24]{};
                std::snprintf(idx_lbl, sizeof(idx_lbl), "%zu", i + 1);
                if (ImGui::Selectable(idx_lbl, is_selected, ImGuiSelectableFlags_SpanAllColumns)) {
                    jump_cursor_to_sector(state, static_cast<int>(i), s.has_apex, s.cand_apex_s_m, s.s_start_m, s.s_end_m);
                }

                ImGui::TableSetColumnIndex(1);
                if (i == cmp.best_sector_index && s.delta_time_s < 0.0) {
                    ImGui::TextColored(state.palette.gain_text, "%s", s.name.c_str());
                } else if (i == cmp.worst_sector_index && s.delta_time_s > 0.0) {
                    ImGui::TextColored(state.palette.loss_text, "%s", s.name.c_str());
                } else {
                    ImGui::TextUnformatted(s.name.c_str());
                }

                ImGui::TableSetColumnIndex(2);
                ImGui::TextUnformatted(short_segment_type(s.type));

                ImGui::TableSetColumnIndex(3);
                mono_text(state.mono_font, "%.0f-%.0f", s.s_start_m, s.s_end_m);

                ImGui::TableSetColumnIndex(4);
                if (s.radius_m > 0.0) {
                    mono_text(state.mono_font, "%.1f", s.radius_m);
                } else {
                    ImGui::TextUnformatted("-");
                }

                ImGui::TableSetColumnIndex(5);
                mono_text(state.mono_font, "%.2f", s.grip_scale);

                ImGui::TableSetColumnIndex(6);
                mono_text(state.mono_font, "%.3f", s.ref_time_s);
                
                ImGui::TableSetColumnIndex(7);
                mono_text(state.mono_font, "%.3f", s.cand_time_s);

                ImGui::TableSetColumnIndex(8);
                ImGui::PushStyleColor(
                    ImGuiCol_Text,
                    s.delta_time_s <= 0.0 ? state.palette.gain_text : state.palette.loss_text
                );
                mono_text(state.mono_font, "%+.3f", s.delta_time_s);
                ImGui::PopStyleColor();

                ImGui::TableSetColumnIndex(9);
                ImGui::PushStyleColor(
                    ImGuiCol_Text,
                    s.cum_delta_s <= 0.0 ? state.palette.gain_text : state.palette.loss_text
                );
                mono_text(state.mono_font, "%+.3f", s.cum_delta_s);
                ImGui::PopStyleColor();

                ImGui::TableSetColumnIndex(10);
                mono_text(state.mono_font, "%.1f", s.cand_entry_kph);

                ImGui::TableSetColumnIndex(11);
                if (s.has_apex) {
                    mono_text(state.mono_font, "%.1f (%+.1f)", s.cand_apex_kph, s.delta_apex_kph);
                } else {
                    ImGui::TextUnformatted("-");
                }

                ImGui::TableSetColumnIndex(12);
                mono_text(state.mono_font, "%.1f", s.cand_exit_kph);

                ImGui::TableSetColumnIndex(13);
                mono_text(state.mono_font, "%.2f", s.cand_peak_g_lat);

                ImGui::TableSetColumnIndex(14);
                mono_text(state.mono_font, "%.2f", s.cand_peak_brake_g);

                ImGui::PopID();
            }

            ImGui::EndTable();
        }

        void draw_single_run_table(
            AppState& state,
            const apexbench::SectorAnalysisResult& single
        ) {
            const ImGuiTableFlags flags = ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_ScrollX | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingFixedFit;

            if (!ImGui::BeginTable("sec_single_tbl", 14, flags, ImVec2(0.0f, 0.0f))) {
                return;
            }

            ImGui::TableSetupScrollFreeze(2, 1);
            ImGui::TableSetupColumn("#", ImGuiTableColumnFlags_WidthFixed, 28.0f);
            ImGui::TableSetupColumn("Sector", ImGuiTableColumnFlags_WidthFixed, 130.0f);
            ImGui::TableSetupColumn("Type", ImGuiTableColumnFlags_WidthFixed, 58.0f);
            ImGui::TableSetupColumn("Range [m]", ImGuiTableColumnFlags_WidthFixed, 96.0f);
            ImGui::TableSetupColumn("R [m]", ImGuiTableColumnFlags_WidthFixed, 54.0f);
            ImGui::TableSetupColumn("Grip", ImGuiTableColumnFlags_WidthFixed, 46.0f);
            ImGui::TableSetupColumn("Time [s]", ImGuiTableColumnFlags_WidthFixed, 68.0f);
            ImGui::TableSetupColumn("Cum [s]", ImGuiTableColumnFlags_WidthFixed, 68.0f);
            ImGui::TableSetupColumn("Entry", ImGuiTableColumnFlags_WidthFixed, 64.0f);
            ImGui::TableSetupColumn("Apex [kph]", ImGuiTableColumnFlags_WidthFixed, 76.0f);
            ImGui::TableSetupColumn("Apex s", ImGuiTableColumnFlags_WidthFixed, 64.0f);
            ImGui::TableSetupColumn("Exit", ImGuiTableColumnFlags_WidthFixed, 64.0f);
            ImGui::TableSetupColumn("Avg", ImGuiTableColumnFlags_WidthFixed, 62.0f);
            ImGui::TableSetupColumn("|gLat|", ImGuiTableColumnFlags_WidthFixed, 54.0f);
            ImGui::TableHeadersRow();

            for (std::size_t i = 0; i < single.sectors.size(); ++i) {
                const auto& s = single.sectors[i];
                ImGui::PushID(static_cast<int>(i));
                ImGui::TableNextRow();

                ImGui::TableSetColumnIndex(0);
                const bool is_selected = (static_cast<int>(i) == state.sector_ui.selected_sector_idx);
                char idx_lbl[24]{};
                std::snprintf(idx_lbl, sizeof(idx_lbl), "%zu", i + 1);
                if (ImGui::Selectable(idx_lbl, is_selected, ImGuiSelectableFlags_SpanAllColumns)) {
                    jump_cursor_to_sector(state, static_cast<int>(i), s.has_apex, s.apex_s_m, s.s_start_m, s.s_end_m);
                }

                ImGui::TableSetColumnIndex(1);
                ImGui::TextUnformatted(s.name.c_str());

                ImGui::TableSetColumnIndex(2);
                ImGui::TextUnformatted(short_segment_type(s.type));

                ImGui::TableSetColumnIndex(3);
                mono_text(state.mono_font, "%.0f-%.0f", s.s_start_m, s.s_end_m);

                ImGui::TableSetColumnIndex(4);
                if (s.radius_m > 0.0) {
                    mono_text(state.mono_font, "%.1f", s.radius_m);
                } else {
                    ImGui::TextUnformatted("-");
                }

                ImGui::TableSetColumnIndex(5);
                mono_text(state.mono_font, "%.2f", s.grip_scale);

                ImGui::TableSetColumnIndex(6);
                mono_text(state.mono_font, "%.3f", s.sector_time_s);

                ImGui::TableSetColumnIndex(7);
                mono_text(state.mono_font, "%.3f", s.cum_time_s);

                ImGui::TableSetColumnIndex(8);
                mono_text(state.mono_font, "%.1f", s.entry_v_kph);

                ImGui::TableSetColumnIndex(9);
                if (s.has_apex) {
                    mono_text(state.mono_font, "%.1f", s.apex_v_kph);
                } else {
                    ImGui::TextUnformatted("-");
                }

                ImGui::TableSetColumnIndex(10);
                if (s.has_apex) {
                    mono_text(state.mono_font, "%.1f", s.apex_s_m);
                } else {
                    ImGui::TextUnformatted("-");
                }

                ImGui::TableSetColumnIndex(11);
                mono_text(state.mono_font, "%.1f", s.exit_v_kph);

                ImGui::TableSetColumnIndex(12);
                mono_text(state.mono_font, "%.1f", s.avg_v_kph);

                ImGui::TableSetColumnIndex(13);
                mono_text(state.mono_font, "%.2f", s.peak_abs_g_lat);

                ImGui::PopID();
            }

            ImGui::EndTable();
        }
    }

    void render_sector_analysis_window(AppState& state) {
        const auto& txt = apex::ui_text();
        if (!ImGui::Begin(txt.win_sectors)) {
            ImGui::End();
            return;
        }

        if (state.session.runs.empty()) {
            ImGui::TextUnformatted("No session runs loaded.");
            ImGui::End();
            return;
        }

        if (state.track_files.empty()) {
            refresh_asset_lists(state);
        }

        const int run_count = static_cast<int>(state.session.runs.size());
        const int cand_i = std::clamp(state.cand_idx, 0, run_count - 1);
        const RunEntry& cand = state.session.runs[static_cast<std::size_t>(cand_i)];
        const bool has_ref = (state.ref_idx >= 0 && state.ref_idx < run_count && state.ref_idx != cand_i);

        SectorAnalysisUiState& ui = state.sector_ui;
        ui.length_tol_m = std::clamp(ui.length_tol_m, 0.1, 25.0);

        apexbench::TrackConfig active_track{};
        std::string active_track_label;
        bool track_ready = false;
        std::string track_err;

        if (ui.auto_match_track) {
            const std::filesystem::path matched = auto_match_track_file(state, cand, ui.length_tol_m);
            if (!matched.empty()) {
                const CachedTrackEntry& entry = get_cached_track(matched);
                if (entry.valid) {
                    active_track = entry.track;
                    active_track_label = entry.track.name + " [" + path_to_utf8(matched.filename()) + "]";
                    ui.selected_track_path = matched;
                    ui.use_editor_track = false;
                    track_ready = true;
                } else {
                    track_err = entry.error;
                }
            } else if (state.track_editor_loaded && !state.editor_track.segments.empty()) {
                try {
                    const double ed_len = apexbench::compute_track_stats(state.editor_track, 1.0).total_length_m;
                    if (std::abs(ed_len - telemetry_length_m(cand.telemetry)) <= ui.length_tol_m) {
                        active_track = state.editor_track;
                        active_track_label = state.editor_track.name + " [Track Editor]";
                        ui.use_editor_track = true;
                        track_ready = true;
                    }
                } catch (const std::exception& ex) {
                    track_err = ex.what();
                }
            }
            if (!track_ready && track_err.empty()) {
                char msg[160]{};
                std::snprintf(
                    msg,
                    sizeof(msg),
                    "No track JSON matches length %.2f m (tol %.1f m). Pick one manually or open JSON.",
                    telemetry_length_m(cand.telemetry),
                    ui.length_tol_m
                );
                track_err = msg;
            }
        } else if (ui.use_editor_track) {
            if (state.track_editor_loaded && !state.editor_track.segments.empty()) {
                active_track = state.editor_track;
                active_track_label = state.editor_track.name + " [Track Editor]";
                track_ready = true;
            } else {
                track_err = "Track Editor has no loaded track.";
            }
        } else if (!ui.selected_track_path.empty()) {
            const CachedTrackEntry& entry = get_cached_track(ui.selected_track_path);
            if (entry.valid) {
                active_track = entry.track;
                active_track_label = entry.track.name + " [" + path_to_utf8(ui.selected_track_path.filename()) + "]";
                track_ready = true;
            } else {
                track_err = entry.error;
            }
        } else {
            track_err = "Select a track JSON to analyze sectors.";
        }

        ImGui::Checkbox("Auto-match", &ui.auto_match_track);
        ImGui::SameLine();

        const std::string combo_preview = track_ready
            ? active_track_label
            : (ui.use_editor_track ? "Track Editor (current)" : "(select track JSON)");
        ImGui::SetNextItemWidth(260.0f);
        if (ImGui::BeginCombo("Track##sec_trk", combo_preview.c_str())) {
            if (state.track_editor_loaded) {
                const bool is_sel = (!ui.auto_match_track && ui.use_editor_track);
                if (ImGui::Selectable("Track Editor (current)", is_sel)) {
                    ui.auto_match_track = false;
                    ui.use_editor_track = true;
                }
            }
            for (const std::filesystem::path& p : state.track_files) {
                const std::string lbl = path_to_utf8(p.filename());
                const bool is_sel = (!ui.auto_match_track && !ui.use_editor_track && ui.selected_track_path == p);
                if (ImGui::Selectable(lbl.c_str(), is_sel)) {
                    ui.auto_match_track = false;
                    ui.use_editor_track = false;
                    ui.selected_track_path = p;
                }
            }
            ImGui::EndCombo();
        }

        ImGui::SameLine();
        if (ImGui::Button("Open JSON...")) {
            const auto picked = open_json_dialog("Select track JSON for sector analysis", default_tracks_dir());
            if (picked.has_value()) {
                ui.auto_match_track = false;
                ui.use_editor_track = false;
                ui.selected_track_path = *picked;
                ui.status = "Loaded " + path_to_utf8(picked->filename());
            }
        }

        ImGui::SameLine();
        ImGui::SetNextItemWidth(82.0f);
        ImGui::InputDouble("Tol [m]", &ui.length_tol_m, 0.0, 0.0, "%.1f");
        ui.length_tol_m = std::clamp(ui.length_tol_m, 0.1, 25.0);

        bool analysis_ok = false;
        bool comparison_ok = false;
        std::string analysis_err;
        std::string ref_skip_note;
        apexbench::SectorAnalysisResult cand_res{};
        apexbench::SectorComparisonResult cmp_res{};

        if (track_ready) {
            try {
                cand_res = apexbench::analyze_track_sectors(
                    active_track,
                    make_trace_view(cand.telemetry),
                    ui.length_tol_m
                );
                analysis_ok = true;

                if (has_ref) {
                    const RunEntry& ref = state.session.runs[static_cast<std::size_t>(state.ref_idx)];
                    try {
                        const apexbench::SectorAnalysisResult ref_res = apexbench::analyze_track_sectors(
                            active_track,
                            make_trace_view(ref.telemetry),
                            ui.length_tol_m
                        );
                        cmp_res = apexbench::compare_sector_analyses(cand_res, ref_res, cand.label, ref.label);
                        comparison_ok = true;
                    } catch (const std::exception& ex) {
                        ref_skip_note = std::string("Reference skipped: ") + ex.what();
                    }
                }
            } catch (const std::exception& ex) {
                analysis_err = ex.what();
            }
        } else {
            analysis_err = track_err;
        }

        ImGui::SameLine();
        ImGui::BeginDisabled(!analysis_ok);
        if (ImGui::Button("Export Sector CSV...")) {
            const std::string base = sanitize_filename_part(cand.key.empty() ? cand.label : cand.key, "run");
            const std::string def_name = comparison_ok
                ? (base + "_sector_compare.csv")
                : (base + "_sectors.csv");
            const auto picked = save_csv_dialog("Export sector CSV", default_export_dir(state), def_name);
            if (picked.has_value()) {
                try {
                    if (comparison_ok) {
                        apexbench::export_sector_comparison_csv(*picked, cmp_res);
                    } else {
                        apexbench::export_sector_analysis_csv(*picked, cand_res);
                    }
                    ui.status = "Exported " + path_to_utf8(picked->filename());
                    ui.status_is_error = false;
                } catch (const std::exception& ex) {
                    ui.status = std::string("Export error: ") + ex.what();
                    ui.status_is_error = true;
                }
            }
        }
        ImGui::EndDisabled();

        if (comparison_ok) {
            static const char* kChartModes[] = {"Delta [s]", "Cumulative [s]"};
            ImGui::SameLine();
            ImGui::SetNextItemWidth(130.0f);
            ImGui::Combo("Chart##sec_chart", &ui.chart_mode_idx, kChartModes, 2);
        }

        if (!ui.status.empty()) {
            ImGui::SameLine(0.0f, 12.0f);
            ImGui::TextColored(
                ui.status_is_error ? state.palette.loss_text : state.palette.gain_text,
                "%s",
                ui.status.c_str()
            );
        }

        if (!analysis_ok) {
            ImGui::Separator();
            ImGui::TextColored(state.palette.loss_text, "%s", analysis_err.c_str());
            ImGui::End();
            return;
        }

        if (comparison_ok) {
            const auto& best = cmp_res.sectors[cmp_res.best_sector_index];
            const auto& worst = cmp_res.sectors[cmp_res.worst_sector_index];
            ImGui::PushStyleColor(
                ImGuiCol_Text,
                cmp_res.total_delta_s <= 0.0 ? state.palette.gain_text : state.palette.loss_text
            );
            mono_text(state.mono_font, "Total dT: %+.3f s", cmp_res.total_delta_s);
            ImGui::PopStyleColor();
            ImGui::SameLine(0.0f, 14.0f);
            mono_text(
                state.mono_font,
                "Straights: %+.3f s  |  Corners: %+.3f s  |  Best: %s (%+.3f s)  |  Worst: %s (%+.3f s)",
                cmp_res.straight_delta_s,
                cmp_res.corner_delta_s,
                best.name.c_str(),
                best.delta_time_s,
                worst.name.c_str(),
                worst.delta_time_s
            );
        } else {
            mono_text(
                state.mono_font,
                "%s  |  %zu sectors  |  Length: %.2f m  |  Lap time: %.3f s",
                cand.label.c_str(),
                cand_res.sectors.size(),
                cand_res.total_length_m,
                cand_res.total_time_s
            );
            if (!ref_skip_note.empty()) {
                ImGui::SameLine(0.0f, 14.0f);
                ImGui::TextColored(state.palette.muted_text, "%s", ref_skip_note.c_str());
            }
        }

        ImGui::Separator();

        if (comparison_ok) {
            draw_comparison_chart(state, cmp_res);
            draw_comparison_table(state, cmp_res);
        } else {
            draw_single_run_chart(state, cand_res);
            draw_single_run_table(state, cand_res);
        }

        ImGui::End();
    }
}
