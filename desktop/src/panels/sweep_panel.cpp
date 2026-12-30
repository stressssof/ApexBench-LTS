#include "panels/panels.hpp"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "imgui.h"
#include "implot.h"

#include "apexbench/io.hpp"
#include "apexbench/sweep.hpp"
#include "apexbench/sweep_2d.hpp"
#include "apexbench/types.hpp"
#include "app_actions.hpp"
#include "file_dialog.hpp"
#include "strings.hpp"
#include "ui_helpers.hpp"

namespace apex {

    namespace {

        constexpr const char* kSecondaryMetrics[] = {
            "Peak |gLat| [G]",
            "Max Speed [kph]",
            "Peak Brake [G]",
            "Understeer [%]",
            "Oversteer [%]"
        };

        constexpr const char* kHeatmapMetrics[] = {
            "Lap Time [s]",
            "Delta vs Base [s]",
            "Secondary Obj",
            "Peak |gLat| [G]",
            "Understeer [%]",
            "Oversteer [%]"
        };

        constexpr const char* kParetoObjectives[] = {
            "Min Energy [kWh]",
            "Min Fuel [L]"
        };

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

        std::filesystem::path default_repo_subdir(const char* rel_sub) {
            const std::filesystem::path repo_dir(APEXBENCH_REPO_DIR);
            const std::filesystem::path p = repo_dir / rel_sub;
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
            return default_repo_subdir("engine/output");
        }

        void ensure_default_paths(AppState& state) {
            if (state.vehicle_files.empty() || state.track_files.empty()) {
                refresh_asset_lists(state);
            }
            SweepUiState& ui = state.sweep_ui;
            if (!ui.use_editor_vehicle && ui.vehicle_path.empty()) {
                if (!state.selected_vehicle_path.empty()) {
                    ui.vehicle_path = state.selected_vehicle_path;
                } else if (!state.vehicle_files.empty()) {
                    ui.vehicle_path = state.vehicle_files.front();
                }
            }
            if (!ui.use_editor_track && ui.track_path.empty()) {
                if (!state.selected_track_path.empty()) {
                    ui.track_path = state.selected_track_path;
                } else if (!state.track_files.empty()) {
                    ui.track_path = state.track_files.front();
                }
            }
        }

        bool load_selected_vehicle(
            const AppState& state,
            apexbench::VehicleConfig& out,
            std::string& out_label,
            std::string& out_err
        ) {
            const SweepUiState& ui = state.sweep_ui;
            if (ui.use_editor_vehicle) {
                if (!state.vehicle_editor_loaded) {
                    out_err = "Vehicle Editor has no loaded vehicle.";
                    return false;
                }
                out = state.editor_vehicle;
                out_label = state.editor_vehicle.name + " [Vehicle Editor]";
                return true;
            }
            if (ui.vehicle_path.empty()) {
                out_err = "Select a vehicle JSON file.";
                return false;
            }
            try {
                out = apexbench::load_vehicle_json(ui.vehicle_path);
                out_label = out.name + " [" + path_to_utf8(ui.vehicle_path.filename()) + "]";
                return true;
            } catch (const std::exception& ex) {
                out_err = std::string("Vehicle load error: ") + ex.what();
                return false;
            }
        }

        bool load_selected_track(
            const AppState& state,
            apexbench::TrackConfig& out,
            std::string& out_label,
            std::string& out_err
        ) {
            const SweepUiState& ui = state.sweep_ui;
            if (ui.use_editor_track) {
                if (!state.track_editor_loaded || state.editor_track.segments.empty()) {
                    out_err = "Track Editor has no loaded track.";
                    return false;
                }
                out = state.editor_track;
                out_label = state.editor_track.name + " [Track Editor]";
                return true;
            }
            if (ui.track_path.empty()) {
                out_err = "Select a track JSON file.";
                return false;
            }
            try {
                out = apexbench::load_track_json(ui.track_path);
                out_label = out.name + " [" + path_to_utf8(ui.track_path.filename()) + "]";
                return true;
            } catch (const std::exception& ex) {
                out_err = std::string("Track load error: ") + ex.what();
                return false;
            }
        }

        void suggest_param_range_for_vehicle(
            const AppState& state,
            int param_idx,
            double& out_min,
            double& out_max,
            bool& out_ok
        ) {
            out_ok = false;
            const auto params = apexbench::all_sweep_parameters();
            const int clamped = std::clamp(param_idx, 0, static_cast<int>(params.size()) - 1);
            const auto& info = params[static_cast<std::size_t>(clamped)];

            apexbench::VehicleConfig veh{};
            std::string label;
            std::string err;
            if (!load_selected_vehicle(state, veh, label, err)) {
                return;
            }
            try {
                apexbench::suggested_sweep_range(veh, info.param, out_min, out_max);
                out_ok = true;
            } catch (const std::exception&) {
                out_ok = false;
            }
        }

        void apply_auto_range_1d(AppState& state) {
            SweepUiState& ui = state.sweep_ui;
            double lo = 0.0;
            double hi = 0.0;
            bool ok = false;
            suggest_param_range_for_vehicle(state, ui.param_idx, lo, hi, ok);
            if (ok) {
                ui.min_value = lo;
                ui.max_value = hi;
                ui.range_initialized = true;
            }
        }

        void apply_auto_range_2d_x(AppState& state) {
            Sweep2DUiState& ui2 = state.sweep2d_ui;
            double lo = 0.0;
            double hi = 0.0;
            bool ok = false;
            suggest_param_range_for_vehicle(state, ui2.x_param_idx, lo, hi, ok);
            if (ok) {
                ui2.x_min = lo;
                ui2.x_max = hi;
                ui2.x_range_initialized = true;
            }
        }

        void apply_auto_range_2d_y(AppState& state) {
            Sweep2DUiState& ui2 = state.sweep2d_ui;
            double lo = 0.0;
            double hi = 0.0;
            bool ok = false;
            suggest_param_range_for_vehicle(state, ui2.y_param_idx, lo, hi, ok);
            if (ok) {
                ui2.y_min = lo;
                ui2.y_max = hi;
                ui2.y_range_initialized = true;
            }
        }

        void refresh_all_ranges_on_vehicle_change(AppState& state) {
            apply_auto_range_1d(state);
            apply_auto_range_2d_x(state);
            apply_auto_range_2d_y(state);
        }

        bool render_shared_inputs(AppState& state, const char* id_tag) {
            ImGui::PushID(id_tag);
            SweepUiState& ui = state.sweep_ui;
            bool vehicle_changed = false;

            ImGui::SeparatorText("Inputs");

            const std::string veh_preview = ui.use_editor_vehicle
                ? (state.vehicle_editor_loaded ? (state.editor_vehicle.name + " [Editor]") : "Vehicle Editor")
                : (ui.vehicle_path.empty() ? "(select vehicle)" : path_to_utf8(ui.vehicle_path.filename()));
            if (ImGui::BeginCombo("Vehicle##sw_veh", veh_preview.c_str())) {
                if (state.vehicle_editor_loaded) {
                    if (ImGui::Selectable("Vehicle Editor (current)", ui.use_editor_vehicle)) {
                        ui.use_editor_vehicle = true;
                        vehicle_changed = true;
                    }
                }
                for (const std::filesystem::path& p : state.vehicle_files) {
                    const std::string lbl = path_to_utf8(p.filename());
                    const bool is_sel = (!ui.use_editor_vehicle && ui.vehicle_path == p);
                    if (ImGui::Selectable(lbl.c_str(), is_sel)) {
                        ui.use_editor_vehicle = false;
                        ui.vehicle_path = p;
                        vehicle_changed = true;
                    }
                }
                ImGui::EndCombo();
            }
            
            if (ImGui::SmallButton("Open Vehicle JSON...")) {
                const auto picked = open_json_dialog("Select vehicle JSON", default_repo_subdir("engine/data/vehicles"));
                if (picked.has_value()) {
                    ui.use_editor_vehicle = false;
                    ui.vehicle_path = *picked;
                    vehicle_changed = true;
                }
            }

            ImGui::Spacing();
            const std::string trk_preview = ui.use_editor_track
                ? (state.track_editor_loaded ? (state.editor_track.name + " [Editor]") : "Track Editor")
                : (ui.track_path.empty() ? "(select track)" : path_to_utf8(ui.track_path.filename()));
            if (ImGui::BeginCombo("Track##sw_trk", trk_preview.c_str())) {
                if (state.track_editor_loaded) {
                    if (ImGui::Selectable("Track Editor (current)", ui.use_editor_track)) {
                        ui.use_editor_track = true;
                    }
                }
                for (const std::filesystem::path& p : state.track_files) {
                    const std::string lbl = path_to_utf8(p.filename());
                    const bool is_sel = (!ui.use_editor_track && ui.track_path == p);
                    if (ImGui::Selectable(lbl.c_str(), is_sel)) {
                        ui.use_editor_track = false;
                        ui.track_path = p;
                    }
                }
                ImGui::EndCombo();
            }

            if (ImGui::SmallButton("Open Track JSON...")) {
                const auto picked = open_json_dialog("Select track JSON", default_repo_subdir("engine/data/tracks"));
                if (picked.has_value()) {
                    ui.use_editor_track = false;
                    ui.track_path = *picked;
                }
            }

            if (vehicle_changed) {
                refresh_all_ranges_on_vehicle_change(state);
            }

            ImGui::PopID();
            return vehicle_changed;
        }

        double secondary_metric_value(const apexbench::SimulationSummary& s, int metric_idx) {
            switch (metric_idx) {
                case 1: return s.max_speed_kph;
                case 2: return s.peak_brake_g;
                case 3: return s.understeer_limit_fraction * 100.0;
                case 4: return s.oversteer_limit_fraction * 100.0;
                default: return s.peak_lat_g;
            }
        }

        double heatmap_metric_value(const apexbench::Sweep2DPointResult& pt, int metric_idx) {
            switch (metric_idx) {
                case 1: return pt.delta_lap_time_s;
                case 2: return pt.secondary_obj;
                case 3: return pt.summary.peak_lat_g;
                case 4: return pt.summary.understeer_limit_fraction * 100.0;
                case 5: return pt.summary.oversteer_limit_fraction * 100.0;
                default: return pt.lap_time_s;
            }
        }

        const char* secondary_obj_unit(apexbench::ParetoObjective obj) {
            return (obj == apexbench::ParetoObjective::MinFuel) ? "L" : "kWh";
        }

        const char* secondary_obj_short(apexbench::ParetoObjective obj) {
            return (obj == apexbench::ParetoObjective::MinFuel) ? "Fuel [L]" : "Energy [kWh]";
        }

        void run_sweep_1d_from_ui(AppState& state) {
            SweepUiState& ui = state.sweep_ui;
            const auto params = apexbench::all_sweep_parameters();
            ui.param_idx = std::clamp(ui.param_idx, 0, static_cast<int>(params.size()) - 1);
            const auto& info = params[static_cast<std::size_t>(ui.param_idx)];

            apexbench::VehicleConfig veh{};
            apexbench::TrackConfig trk{};
            std::string v_label;
            std::string t_label;
            std::string err;
            if (!load_selected_vehicle(state, veh, v_label, err)) {
                ui.status = err;
                ui.status_is_error = true;
                return;
            }
            if (!load_selected_track(state, trk, t_label, err)) {
                ui.status = err;
                ui.status_is_error = true;
                return;
            }

            apexbench::Sweep1DConfig cfg{};
            cfg.parameter = info.param;
            cfg.min_value = ui.min_value;
            cfg.max_value = ui.max_value;
            cfg.max_value = ui.max_value;
            cfg.model = (ui.model_idx == 0)
                ? apexbench::SolverModel::PointMass
                : apexbench::SolverModel::LoadTransfer;
            cfg.target_ds_m = std::clamp(ui.target_ds_m, 0.25, 10.0);

            try {
                ui.result = apexbench::run_sweep_1d(veh, trk, cfg);
                ui.base_vehicle = veh;
                ui.has_result = true;
                ui.selected_row_idx = static_cast<int>(ui.result.best_index);
                const auto& best = ui.result.points[ui.result.best_index];
                char msg[192]{};
                std::snprintf(
                    msg,
                    sizeof(msg),
                    "Done (%zu/%zu valid). Best: %.4f %s -> %.3f s (%+.3f s vs base).",
                    ui.result.valid_count,
                    ui.result.points.size(),
                    best.value,
                    ui.result.parameter_unit.c_str(),
                    best.lap_time_s,
                    best.delta_lap_time_s
                );
                ui.status = msg;
                ui.status_is_error = false;
            } catch (const std::exception& ex) {
                ui.status = std::string("Sweep error: ") + ex.what();
                ui.status_is_error = true;
            }
        }

        void apply_sweep_1d_point_to_editor(AppState& state, std::size_t pt_idx) {
            SweepUiState& ui = state.sweep_ui;
            if (!ui.has_result || pt_idx >= ui.result.points.size()) {
                return;
            }
            const apexbench::SweepPointResult& pt = ui.result.points[pt_idx];
            if (!pt.ok) {
                ui.status = "Cannot apply a failed sweep point.";
                ui.status_is_error = true;
                return;
            }
            try {
                apexbench::VehicleConfig updated = ui.base_vehicle;
                apexbench::apply_sweep_parameter(updated, ui.result.parameter, pt.value);
                state.editor_vehicle = std::move(updated);
                state.editor_vehicle_path.clear();
                state.vehicle_editor_loaded = true;
                state.vehicle_editor_dirty = true;

                char msg[192]{};
                std::snprintf(
                    msg,
                    sizeof(msg),
                    "Applied %s = %.4f %s to Vehicle Editor (predicted %.3f s). Use Save As... to write JSON.",
                    ui.result.parameter_id.c_str(),
                    pt.value,
                    ui.result.parameter_unit.c_str(),
                    pt.lap_time_s
                );
                state.editor_status = msg;
                state.editor_status_is_error = false;
                ui.status = msg;
                ui.status_is_error = false;
            } catch (const std::exception& ex) {
                ui.status = std::string("Apply error: ") + ex.what();
                ui.status_is_error = true;
            }
        }

        void start_sweep_2d_job(AppState& state) {
            Sweep2DUiState& ui2 = state.sweep2d_ui;
            if (ui2.active_job) {
                return;
            }
            const auto params = apexbench::all_sweep_parameters();
            ui2.x_param_idx = std::clamp(ui2.x_param_idx, 0, static_cast<int>(params.size()) - 1);
            ui2.y_param_idx = std::clamp(ui2.y_param_idx, 0, static_cast<int>(params.size()) - 1);
            if (ui2.x_param_idx == ui2.y_param_idx) {
                ui2.status = "X and Y parameters must be different.";
                ui2.status_is_error = true;
                return;
            }

            apexbench::VehicleConfig veh{};
            apexbench::TrackConfig trk{};
            std::string v_label;
            std::string t_label;
            std::string err;
            if (!load_selected_vehicle(state, veh, v_label, err)) {
                ui2.status = err;
                ui2.status_is_error = true;
                return;
            }
            if (!load_selected_track(state, trk, t_label, err)) {
                ui2.status = err;
                ui2.status_is_error = true;
                return;
            }

            apexbench::Sweep2DConfig cfg{};
            cfg.x_parameter = params[static_cast<std::size_t>(ui2.x_param_idx)].param;
            cfg.x_min = ui2.x_min;
            cfg.x_max = ui2.x_max;
            cfg.x_steps = static_cast<std::size_t>(std::clamp(ui2.x_steps, 2, 50));

            cfg.y_parameter = params[static_cast<std::size_t>(ui2.y_param_idx)].param;
            cfg.y_min = ui2.y_min;
            cfg.y_max = ui2.y_max;
            cfg.y_steps = static_cast<std::size_t>(std::clamp(ui2.y_steps, 2, 50));

            cfg.model = (state.sweep_ui.model_idx == 0)
                ? apexbench::SolverModel::PointMass
                : apexbench::SolverModel::LoadTransfer;
            cfg.target_ds_m = std::clamp(state.sweep_ui.target_ds_m, 0.25, 10.0);
            cfg.pareto_objective = (ui2.pareto_obj_idx == 1)
                ? apexbench::ParetoObjective::MinFuel
                : apexbench::ParetoObjective::MinEnergy;
            cfg.threads = static_cast<std::size_t>(std::clamp(ui2.threads, 0, 32));

            ui2.pending_base_vehicle = veh;
            auto job = std::make_unique<Sweep2DAsyncJob>();
            job->total = cfg.x_steps * cfg.y_steps;
            Sweep2DAsyncJob* job_raw = job.get();
            ui2.active_job = std::move(job);

            ui2.status = "Running 2D sweep (" + std::to_string(cfg.x_steps) + "x" + std::to_string(cfg.y_steps) + " = " + std::to_string(job_raw->total) + " pts)...";
            ui2.status_is_error = false;

            ui2.active_job->worker = std::thread([job_raw, veh_copy = std::move(veh), trk_copy = std::move(trk), cfg]() {
                try {
                    apexbench::Sweep2DResult out = apexbench::run_sweep_2d(
                        veh_copy,
                        trk_copy,
                        cfg,
                        &job_raw->cancel,
                        &job_raw->completed
                    );
                    std::lock_guard<std::mutex> lock(job_raw->mtx);
                    job_raw->result = std::move(out);
                    job_raw->succeeded = true;
                } catch (const std::exception& ex) {
                    std::lock_guard<std::mutex> lock(job_raw->mtx);
                    job_raw->error = ex.what();
                    job_raw->succeeded = false;
                }
                job_raw->finished.store(true, std::memory_order_release);
                
            });
        }

        void poll_sweep_2d_job(AppState& state) {
            Sweep2DUiState& ui2 = state.sweep2d_ui;
            if (!ui2.active_job || !ui2.active_job->finished.load(std::memory_order_acquire)) {
                return;
            }
            if (ui2.active_job->worker.joinable()) {
                ui2.active_job->worker.join();
            }

            bool succeeded = false;
            apexbench::Sweep2DResult out{};
            std::string err{};
            {
                std::lock_guard<std::mutex> lock(ui2.active_job->mtx);
                succeeded = ui2.active_job->succeeded;
                if (succeeded) {
                    out = std::move(ui2.active_job->result);
                } else {
                    err = std::move(ui2.active_job->error);
                }
            }
            ui2.active_job.reset();

            if (!succeeded) {
                ui2.status = std::string("2D sweep error: ") + err;
                ui2.status_is_error = true;
                return;
            }

            if (out.valid_count == 0) {
                ui2.status = "2D sweep cancelled before completing any cell.";
                ui2.status_is_error = false;
                return;
            }

            ui2.result = std::move(out);
            ui2.base_vehicle = ui2.pending_base_vehicle;
            ui2.has_result = true;
            ui2.selected_flat_idx = static_cast<int>(ui2.result.best_index);
            ui2.reset_plot_limits = true;

            const auto& best = ui2.result.points[ui2.result.best_index];
            char msg[256]{};
            std::snprintf(
                msg,
                sizeof(msg),
                "%s (%zu/%zu valid, %zu thr). Best: (%.4f, %.4f) -> %.3f s (%+.3f s) | Pareto: %zu pts.",
                ui2.result.cancelled ? "Cancelled" : "Done",
                ui2.result.valid_count,
                ui2.result.points.size(),
                ui2.result.threads_used,
                best.x_value,
                best.y_value,
                best.lap_time_s,
                best.delta_lap_time_s,
                ui2.result.pareto_indices.size()
            );
            ui2.status = msg;
            ui2.status_is_error = false;
        }

        void apply_sweep_2d_point_to_editor(AppState& state, std::size_t flat_idx) {
            Sweep2DUiState& ui2 = state.sweep2d_ui;
            if (!ui2.has_result || flat_idx >= ui2.result.points.size()) {
                return;
            }
            const auto& pt = ui2.result.points[flat_idx];
            if (!pt.ok) {
                ui2.status = "Cannot apply a failed or uncomputed cell.";
                ui2.status_is_error = true;
                return;
            }
            try {
                apexbench::VehicleConfig updated = ui2.base_vehicle;
                apexbench::apply_sweep_parameter(updated, ui2.result.x_parameter, pt.x_value);
                apexbench::apply_sweep_parameter(updated, ui2.result.y_parameter, pt.y_value);
                state.editor_vehicle = std::move(updated);
                state.editor_vehicle_path.clear();
                state.vehicle_editor_loaded = true;
                state.vehicle_editor_dirty = true;

                char msg[256]{};
                std::snprintf(
                    msg,
                    sizeof(msg),
                    "Applied %s=%.4f, %s=%.4f to Vehicle Editor (predicted %.3f s). Use Save As... to write JSON.",
                    ui2.result.x_id.c_str(),
                    pt.x_value,
                    ui2.result.y_id.c_str(),
                    pt.y_value,
                     pt.lap_time_s
                );
                state.editor_status = msg;
                state.editor_status_is_error = false;
                ui2.status = msg;
                ui2.status_is_error = false;
            } catch (const std::exception& ex) {
                ui2.status = std::string("Apply error: ") + ex.what();
                ui2.status_is_error = true;
            }
        }

        void draw_sweep_1d_plots(AppState& state) {
            SweepUiState& ui = state.sweep_ui;
            const apexbench::Sweep1DResult& res = ui.result;

            std::vector<double> xs;
            std::vector<double> ys_lap;
            std::vector<double> ys_sec;
            std::vector<std::size_t> orig_idx;
            xs.reserve(res.points.size());
            ys_lap.reserve(res.points.size());
            ys_sec.reserve(res.points.size());
            orig_idx.reserve(res.points.size());

            for (std::size_t i = 0; i < res.points.size(); ++i) {
                const auto& pt = res.points[i];
                if (!pt.ok) {
                    continue;
                }
                xs.push_back(pt.value);
                ys_lap.push_back(pt.lap_time_s);
                ys_sec.push_back(secondary_metric_value(pt.summary, ui.secondary_metric_idx));
                orig_idx.push_back(i);
            }

            if (xs.empty()) {
                ImGui::TextColored(state.palette.loss_text, "No valid sweep points to plot.");
                return;
            }

            const auto [x_min_it, x_max_it] = std::minmax_element(xs.begin(), xs.end());
            const double x_span = std::max(1e-6, *x_max_it - *x_min_it);
            const double x_lo = *x_min_it - x_span * 0.06;
            const double x_hi = *x_max_it + x_span * 0.06;

            const auto [t_min_it, t_max_it] = std::minmax_element(ys_lap.begin(), ys_lap.end());
            const double t_span = std::max(0.01, *t_max_it - *t_min_it);
            const double t_lo = *t_min_it - t_span * 0.14;
            const double t_hi = *t_max_it + t_span * 0.14;

            const std::string x_axis_label = res.parameter_unit.empty()
                ? res.parameter_label
                : (res.parameter_label + " [" + res.parameter_unit + "]");

            ImPlot::SetNextAxisLimits(ImAxis_X1, x_lo, x_hi, ImPlotCond_Always);
            ImPlot::SetNextAxisLimits(ImAxis_Y1, t_lo, t_hi, ImPlotCond_Always);

            if (ImPlot::BeginPlot("Lap Time Sensitivity##sweep_lap", ImVec2(-1.0f, 225.0f), ImPlotFlags_NoLegend)) {
                ImPlot::SetupAxes(x_axis_label.c_str(), "Lap Time [s]");
                ImPlot::PlotLine(
                    "Lap time",
                    xs.data(),
                    ys_lap.data(),
                    static_cast<int>(xs.size()),
                    line_spec(state.palette.trace_primary, 2.2f)
                );

                ImPlot::PushPlotClipRect();
                ImDrawList* dl = ImPlot::GetPlotDrawList();

                if (res.base_param_value >= x_lo && res.base_param_value <= x_hi) {
                    const ImVec2 b0 = ImPlot::PlotToPixels(res.base_param_value, t_lo);
                    const ImVec2 b1 = ImPlot::PlotToPixels(res.base_param_value, t_hi);
                    dl->AddLine(b0, b1, ImGui::ColorConvertFloat4ToU32(state.palette.trace_ref), 1.4f);
                }

                int hovered_orig = -1;
                float best_dist_sq = 18.0f * 18.0f;
                const ImVec2 mouse_px = ImGui::GetMousePos();
                const bool plot_hovered = ImPlot::IsPlotHovered();

                const ImU32 base_col = ImGui::ColorConvertFloat4ToU32(state.palette.trace_primary);
                const ImU32 best_col = ImGui::ColorConvertFloat4ToU32(state.palette.gain_text);
                const ImU32 worst_col = ImGui::ColorConvertFloat4ToU32(state.palette.loss_text);
                const ImU32 sel_col = ImGui::ColorConvertFloat4ToU32(state.palette.cursor);

                for (std::size_t k = 0; k < xs.size(); ++k) {
                    const std::size_t idx = orig_idx[k];
                    const ImVec2 px = ImPlot::PlotToPixels(xs[k], ys_lap[k]);
                    ImU32 fill = base_col;
                    float radius = 4.2f;
                    if (idx == res.best_index) {
                        fill = best_col;
                        radius = 5.8f;
                    } else if (idx == res.worst_index && res.max_lap_time_s > res.min_lap_time_s + 1e-6) {
                        fill = worst_col;
                        radius = 5.2f;
                    }
                    dl->AddCircleFilled(px, radius, fill);

                    if (static_cast<int>(idx) == ui.selected_row_idx) {
                        dl->AddCircle(px, 8.2f, sel_col, 0, 2.2f);
                    }

                    if (plot_hovered) {
                        const float dx = mouse_px.x - px.x;
                        const float dy = mouse_px.y - px.y;
                        const float d2 = dx * dx + dy * dy;
                        if (d2 < best_dist_sq) {
                            best_dist_sq = d2;
                            hovered_orig = static_cast<int>(idx);
                        }
                    }
                }
                ImPlot::PopPlotClipRect();

                if (hovered_orig >= 0) {
                    const auto& pt = res.points[static_cast<std::size_t>(hovered_orig)];
                    ImGui::BeginTooltip();
                    mono_text(state.mono_font, "%s = %.4f %s", res.parameter_id.c_str(), pt.value, res.parameter_unit.c_str());
                    mono_text(state.mono_font, "Lap: %.3f s (%+.3f s)", pt.lap_time_s, pt.delta_lap_time_s);
                    mono_text(
                        state.mono_font,
                        "|gLat|: %.2f G | Vmax: %.1f kph",
                        pt.summary.peak_lat_g,
                        pt.summary.max_speed_kph
                    );
                    mono_text(
                        state.mono_font,
                        "US: %.1f%% | OS: %.1f%% | Lift: %zu",
                        pt.summary.understeer_limit_fraction * 100.0,
                        pt.summary.oversteer_limit_fraction * 100.0,
                        pt.summary.wheel_lift_events
                    );
                    ImGui::TextColored(state.palette.muted_text, "Click to select");
                    ImGui::EndTooltip();

                    if (ImGui::IsMouseClicked(ImGuiMouseButton_Left) && !ImGui::IsMouseDragging(ImGuiMouseButton_Left, 4.0f)) {
                        ui.selected_row_idx = hovered_orig;
                    }
                }

                ImPlot::EndPlot();
            }

            const int metric_idx = std::clamp(ui.secondary_metric_idx, 0, 4);
            const auto [s_min_it, s_max_it] = std::minmax_element(ys_sec.begin(), ys_sec.end());
            const double s_span = std::max(1e-3, *s_max_it - *s_min_it);
            const double s_lo = *s_min_it - s_span * 0.14;
            const double s_hi = *s_max_it + s_span * 0.14;

            ImPlot::SetNextAxisLimits(ImAxis_X1, x_lo, x_hi, ImPlotCond_Always);
            ImPlot::SetNextAxisLimits(ImAxis_Y1, s_lo, s_hi, ImPlotCond_Always);

            if (ImPlot::BeginPlot("##sweep_sec", ImVec2(-1.0f, 165.0f), ImPlotFlags_NoLegend)) {
                ImPlot::SetupAxes(x_axis_label.c_str(), kSecondaryMetrics[metric_idx]);
                ImPlot::PlotLine(
                    kSecondaryMetrics[metric_idx],
                    xs.data(),
                    ys_sec.data(),
                    static_cast<int>(xs.size()),
                    line_spec(state.palette.trace_df, 2.0f)
                );

                ImPlot::PushPlotClipRect();
                ImDrawList* dl = ImPlot::GetPlotDrawList();
                if (res.base_param_value >= x_lo && res.base_param_value <= x_hi) {
                    const ImVec2 b0 = ImPlot::PlotToPixels(res.base_param_value, s_lo);
                    const ImVec2 b1 = ImPlot::PlotToPixels(res.base_param_value, s_hi);
                    dl->AddLine(b0, b1, ImGui::ColorConvertFloat4ToU32(state.palette.trace_ref), 1.3f);
                }
                for (std::size_t k = 0; k < xs.size(); ++k) {
                    const std::size_t idx = orig_idx[k];
                    const ImVec2 px = ImPlot::PlotToPixels(xs[k], ys_sec[k]);
                    const ImU32 fill = (idx == res.best_index)
                        ? ImGui::ColorConvertFloat4ToU32(state.palette.gain_text)
                        : ImGui::ColorConvertFloat4ToU32(state.palette.trace_df);
                    dl->AddCircleFilled(px, (idx == res.best_index) ? 5.2f : 3.6f, fill);
                    if (static_cast<int>(idx) == ui.selected_row_idx) {
                        dl->AddCircle(px, 7.2f, ImGui::ColorConvertFloat4ToU32(state.palette.cursor), 0, 2.0f);
                    }
                }
                ImPlot::PopPlotClipRect();
                ImPlot::EndPlot();
            }
        }

        void draw_sweep_1d_table(AppState& state) {
            SweepUiState& ui = state.sweep_ui;
            const apexbench::Sweep1DResult& res = ui.result;

            const ImGuiTableFlags flags = ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_ScrollX | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingFixedFit;

            if (!ImGui::BeginTable("sweep_pts_tbl", 12, flags, ImVec2(0.0f, 220.0f))) {
                return;
            }

            ImGui::TableSetupScrollFreeze(2, 1);
            ImGui::TableSetupColumn("#", ImGuiTableColumnFlags_WidthFixed, 30.0f);
            ImGui::TableSetupColumn("Value", ImGuiTableColumnFlags_WidthFixed, 84.0f);
            ImGui::TableSetupColumn("Lap [s]", ImGuiTableColumnFlags_WidthFixed, 76.0f);
            ImGui::TableSetupColumn("dT [s]", ImGuiTableColumnFlags_WidthFixed, 78.0f);
            ImGui::TableSetupColumn("Avg [kph]", ImGuiTableColumnFlags_WidthFixed, 72.0f);
            ImGui::TableSetupColumn("Max [kph]", ImGuiTableColumnFlags_WidthFixed, 72.0f);
            ImGui::TableSetupColumn("|gLat|", ImGuiTableColumnFlags_WidthFixed, 58.0f);
            ImGui::TableSetupColumn("Brake G", ImGuiTableColumnFlags_WidthFixed, 62.0f);
            ImGui::TableSetupColumn("US %", ImGuiTableColumnFlags_WidthFixed, 56.0f);
            ImGui::TableSetupColumn("OS %", ImGuiTableColumnFlags_WidthFixed, 56.0f);
            ImGui::TableSetupColumn("Lift", ImGuiTableColumnFlags_WidthFixed, 44.0f);
            ImGui::TableSetupColumn("Sat", ImGuiTableColumnFlags_WidthFixed, 44.0f);
            ImGui::TableHeadersRow();

            for (std::size_t i = 0; i < res.points.size(); ++i) {
                const auto& pt = res.points[i];
                ImGui::PushID(static_cast<int>(i));
                ImGui::TableNextRow();

                ImGui::TableSetColumnIndex(0);
                const bool is_sel = (static_cast<int>(i) == ui.selected_row_idx);
                char idx_lbl[24]{};
                std::snprintf(idx_lbl, sizeof(idx_lbl), "%zu", i + 1);
                if (ImGui::Selectable(idx_lbl, is_sel, ImGuiSelectableFlags_SpanAllColumns)) {
                    ui.selected_row_idx = static_cast<int>(i);
                }

                ImGui::TableSetColumnIndex(1);
                if (pt.ok && i == res.best_index) {
                    ImGui::PushStyleColor(ImGuiCol_Text, state.palette.gain_text);
                    mono_text(state.mono_font, "%.4f*", pt.value);
                    ImGui::PopStyleColor();
                } else {
                    mono_text(state.mono_font, "%.4f", pt.value);
                }

                if (!pt.ok) {
                    ImGui::TableSetColumnIndex(2);
                    ImGui::TextColored(state.palette.loss_text, "ERR");
                    if (ImGui::IsItemHovered() && !pt.error.empty()) {
                        ImGui::SetTooltip("%s", pt.error.c_str());
                    }
                    ImGui::PopID();
                    continue;
                }

                ImGui::TableSetColumnIndex(2);
                mono_text(state.mono_font, "%.3f", pt.lap_time_s);

                ImGui::TableSetColumnIndex(3);
                ImGui::PushStyleColor(
                    ImGuiCol_Text,
                    pt.delta_lap_time_s <= 0.0 ? state.palette.gain_text : state.palette.loss_text
                );
                mono_text(state.mono_font, "%+.3f", pt.delta_lap_time_s);
                ImGui::PopStyleColor();

                ImGui::TableSetColumnIndex(4);
                mono_text(state.mono_font, "%.1f", pt.summary.avg_speed_kph);

                ImGui::TableSetColumnIndex(5);
                mono_text(state.mono_font, "%.1f", pt.summary.max_speed_kph);

                ImGui::TableSetColumnIndex(6);
                mono_text(state.mono_font, "%.2f", pt.summary.peak_lat_g);

                ImGui::TableSetColumnIndex(7);
                mono_text(state.mono_font, "%.2f", pt.summary.peak_brake_g);

                ImGui::TableSetColumnIndex(8);
                mono_text(state.mono_font, "%.1f", pt.summary.understeer_limit_fraction * 100.0);

                ImGui::TableSetColumnIndex(9);
                mono_text(state.mono_font, "%.1f", pt.summary.oversteer_limit_fraction * 100.0);

                ImGui::TableSetColumnIndex(10);
                mono_text(state.mono_font, "%zu", pt.summary.wheel_lift_events);
                
                ImGui::TableSetColumnIndex(11);
                mono_text(state.mono_font, "%zu", pt.summary.tire_saturated_events);

                ImGui::PopID();
            }

            ImGui::EndTable();
        }

        template <typename ColorFn>
        void draw_colorbar_strip(
            const char* left_label,
            const char* mid_label,
            const char* right_label,
            const ImVec4& muted_col,
            ColorFn&& color_fn
        ) {
            ImGui::TextColored(muted_col, "%s", left_label);
            ImGui::SameLine(0.0f, 8.0f);

            const float bar_w = std::clamp(ImGui::GetContentRegionAvail().x * 0.45f, 110.0f, 260.0f);
            const float bar_h = 12.0f;
            const ImVec2 p0 = ImGui::GetCursorScreenPos();
            const float y_off = (ImGui::GetTextLineHeight() - bar_h) * 0.5f;
            ImDrawList* dl = ImGui::GetWindowDrawList();
            constexpr int kSteps = 48;
            const float sw = bar_w / static_cast<float>(kSteps);
            for (int i = 0; i < kSteps; ++i) {
                const double t = (static_cast<double>(i) + 0.5) / static_cast<double>(kSteps);
                const ImVec4 c = color_fn(t);
                dl->AddRectFilled(
                    ImVec2(p0.x + static_cast<float>(i) * sw, p0.y + y_off),
                    ImVec2(p0.x + static_cast<float>(i + 1) * sw + 0.5f, p0.y + y_off + bar_h),
                    ImGui::ColorConvertFloat4ToU32(c)
                );
            }
            dl->AddRect(
                ImVec2(p0.x, p0.y + y_off),
                ImVec2(p0.x + bar_w, p0.y + y_off + bar_h),
                ImGui::ColorConvertFloat4ToU32(muted_col)
            );
            ImGui::Dummy(ImVec2(bar_w, ImGui::GetTextLineHeight()));

            ImGui::SameLine(0.0f, 8.0f);
            ImGui::TextColored(muted_col, "%s  %s", right_label, mid_label);
        }

        void draw_sweep_2d_heatmap_and_pareto(AppState& state) {
            Sweep2DUiState& ui2 = state.sweep2d_ui;
            const apexbench::Sweep2DResult& res = ui2.result;
            const int metric_idx = std::clamp(ui2.heatmap_metric_idx, 0, 5);

            double v_min = std::numeric_limits<double>::infinity();
            double v_max = -std::numeric_limits<double>::infinity();
            for (const auto& pt : res.points) {
                if (!pt.ok) {
                    continue;
                }
                const double val = heatmap_metric_value(pt, metric_idx);
                if (std::isfinite(val)) {
                    v_min = std::min(v_min, val);
                    v_max = std::max(v_max, val);
                }
            }
            if (!std::isfinite(v_min) || !std::isfinite(v_max)) {
                ImGui::TextColored(state.palette.loss_text, "No valid cells to display.");
                return;
            }

            const bool is_delta = (metric_idx == 1);
            const double delta_abs = std::max(1e-6, std::max(std::abs(v_min), std::abs(v_max)));
            const double val_span = std::max(1e-9, v_max - v_min);

            char left_buf[48]{};
            char mid_buf[48]{};
            char right_buf[48]{};
            if (is_delta) {
                std::snprintf(left_buf, sizeof(left_buf), "-%.3f s", delta_abs);
                std::snprintf(mid_buf, sizeof(mid_buf), "(0.000 mid)");
                std::snprintf(right_buf, sizeof(right_buf), "+%.3f s", delta_abs);
                draw_colorbar_strip(left_buf, mid_buf, right_buf, state.palette.muted_text, [&](double t) {
                    return apex::delta_color((2.0 * t - 1.0) * delta_abs, delta_abs, state.palette.dark_plots);
                });
            } else {
                std::snprintf(left_buf, sizeof(left_buf), "%.3f", v_min);
                std::snprintf(mid_buf, sizeof(mid_buf), "(mid %.3f)", 0.5 * (v_min + v_max));
                std::snprintf(right_buf, sizeof(right_buf), "%.3f", v_max);
                draw_colorbar_strip(left_buf, mid_buf, right_buf, state.palette.muted_text, [&](double t) {
                    return apex::heat_color(t, state.palette.dark_plots);
                });
            }

            const double dx = (res.x_steps > 1)
                ? (res.x_values.back() - res.x_values.front()) / static_cast<double>(res.x_steps - 1)
                : 1.0;
            const double dy = (res.y_steps > 1)
                ? (res.y_values.back() - res.y_values.front()) / static_cast<double>(res.y_steps - 1)
                : 1.0;

            const double x_lo = res.x_values.front() - 0.5 * dx;
            const double x_hi = res.x_values.back() + 0.5 * dx;
            const double y_lo = res.y_values.front() - 0.5 * dy;
            const double y_hi = res.y_values.back() + 0.5 * dy;

            const std::string x_axis_lbl = res.x_unit.empty()
                ? res.x_label
                : (res.x_label + " [" + res.x_unit + "]");
            const std::string y_axis_lbl = res.y_unit.empty()
                ? res.y_label
                : (res.y_label + " [" + res.y_unit + "]");
            
            if (ImGui::BeginTable("sweep2d_plots_row", 2, ImGuiTableFlags_Resizable)) {
                ImGui::TableSetupColumn("Heatmap", ImGuiTableColumnFlags_WidthStretch, 0.56f);
                ImGui::TableSetupColumn("Pareto", ImGuiTableColumnFlags_WidthStretch, 0.44f);
                ImGui::TableNextRow();

                ImGui::TableSetColumnIndex(0);
                if (ui2.reset_plot_limits) {
                    ImPlot::SetNextAxisLimits(ImAxis_X1, x_lo, x_hi, ImPlotCond_Always);
                    ImPlot::SetNextAxisLimits(ImAxis_Y1, y_lo, y_hi, ImPlotCond_Always);
                }
                const std::string hm_title = std::string(metric_idx == 2 ? secondary_obj_short(res.pareto_objective) : kHeatmapMetrics[metric_idx]) + "##sw2d_hm";

                if (ImPlot::BeginPlot(hm_title.c_str(), ImVec2(-1.0f, 300.0f), ImPlotFlags_NoLegend)) {
                    ImPlot::SetupAxes(x_axis_lbl.c_str(), y_axis_lbl.c_str());

                    ImPlot::PushPlotClipRect();
                    ImDrawList* dl = ImPlot::GetPlotDrawList();
                    const ImVec2 mouse_px = ImGui::GetMousePos();
                    const bool plot_hovered = ImPlot::IsPlotHovered();
                    int hovered_flat = -1;

                    const ImU32 fail_col = state.palette.dark_plots
                        ? IM_COL32(45, 45, 50, 230)
                        : IM_COL32(210, 210, 215, 230);
                    const ImU32 best_col = ImGui::ColorConvertFloat4ToU32(state.palette.gain_text);
                    const ImU32 sel_col = ImGui::ColorConvertFloat4ToU32(state.palette.cursor);
                    const ImU32 ref_col = ImGui::ColorConvertFloat4ToU32(state.palette.trace_ref);

                    for (const auto& pt : res.points) {
                        const ImVec2 a = ImPlot::PlotToPixels(pt.x_value - 0.5 * dx, pt.y_value - 0.5 * dy);
                        const ImVec2 b = ImPlot::PlotToPixels(pt.x_value + 0.5 * dx, pt.y_value + 0.5 * dy);
                        const ImVec2 rmin(std::min(a.x, b.x), std::min(a.y, b.y));
                        const ImVec2 rmax(std::max(a.x, b.x), std::max(a.y, b.y));
                        const float cell_w = rmax.x - rmin.x;
                        const float cell_h = rmax.y - rmin.y;

                        ImVec4 fill_f4(0.2f, 0.2f, 0.22f, 1.0f);
                        ImU32 fill_u32 = fail_col;
                        if (pt.ok) {
                            const double mv = heatmap_metric_value(pt, metric_idx);
                            if (is_delta) {
                                fill_f4 = apex::delta_color(mv, delta_abs, state.palette.dark_plots);
                            } else {
                                const double t = std::clamp((mv - v_min) / val_span, 0.0, 1.0);
                                fill_f4 = apex::heat_color(t, state.palette.dark_plots);
                            }
                            fill_u32 = ImGui::ColorConvertFloat4ToU32(fill_f4);
                        }

                        dl->AddRectFilled(rmin, rmax, fill_u32);
                        dl->AddRect(rmin, rmax, IM_COL32(0, 0, 0, 55), 0.0f, 0, 1.0f);

                        if (pt.ok && ui2.show_cell_values && cell_w >= 46.0f && cell_h >= 20.0f) {
                            const double mv = heatmap_metric_value(pt, metric_idx);
                            char txt_buf[24]{};
                            if (is_delta) {
                                std::snprintf(txt_buf, sizeof(txt_buf), "%+.2f", mv);
                            } else if (metric_idx == 2) {
                                std::snprintf(txt_buf, sizeof(txt_buf), "%.3f", mv);
                            } else if (metric_idx == 4 || metric_idx == 5) {
                                std::snprintf(txt_buf, sizeof(txt_buf), "%.0f%%", mv);
                            } else {
                                std::snprintf(txt_buf, sizeof(txt_buf), "%.2f", mv);
                            }
                            const float lum = 0.299f * fill_f4.x + 0.587f * fill_f4.y + 0.114f * fill_f4.z;
                            const ImU32 text_col = (lum > 0.55f)
                                ? IM_COL32(18, 18, 22, 240)
                                : IM_COL32(246, 246, 250, 240);
                            const ImVec2 ts = ImGui::CalcTextSize(txt_buf);
                            dl->AddText(
                                ImVec2(rmin.x + 0.5f * (cell_w - ts.x), rmin.y + 0.5f * (cell_h - ts.y)),
                                text_col,
                                txt_buf
                            );
                        }

                        if (pt.ok && ui2.show_pareto_overlay && pt.on_pareto_front) {
                            const ImVec2 corner(rmax.x - 6.5f, rmin.y + 6.5f);
                            dl->AddCircleFilled(corner, 3.8f, best_col);
                            dl->AddCircle(corner, 4.4f, IM_COL32(10, 10, 12, 220), 0, 1.0f);
                        }

                        if (pt.ok && pt.flat_index == res.best_index) {
                            dl->AddRect(ImVec2(rmin.x + 1.5f, rmin.y + 1.5f), ImVec2(rmax.x - 1.5f, rmax.y - 1.5f), best_col, 0.0f, 0, 2.5f);
                        }
                        if (static_cast<int>(pt.flat_index) == ui2.selected_flat_idx) {
                            dl->AddRect(ImVec2(rmin.x + 3.0f, rmin.y + 3.0f), ImVec2(rmax.x - 3.0f, rmax.y - 3.0f), sel_col, 0.0f, 0, 2.2f);
                        }

                        if (plot_hovered && mouse_px.x >= rmin.x && mouse_px.x <= rmax.x && mouse_px.y >= rmin.y && mouse_px.y <= rmax.y) {
                            hovered_flat = static_cast<int>(pt.flat_index);
                        }
                    }

                    if (res.base_x_value >= x_lo && res.base_x_value <= x_hi && res.base_y_value >= y_lo && res.base_y_value <= y_hi) {
                        const ImVec2 bp = ImPlot::PlotToPixels(res.base_x_value, res.base_y_value);
                        dl->AddLine(ImVec2(bp.x - 7.0f, bp.y), ImVec2(bp.x + 7.0f, bp.y), ref_col, 2.0f);
                        dl->AddLine(ImVec2(bp.x, bp.y - 7.0f), ImVec2(bp.x, bp.y + 7.0f), ref_col, 2.0f);
                        dl->AddCircle(bp, 4.5f, ref_col, 0, 1.6f);
                    }

                    ImPlot::PopPlotClipRect();

                    if (hovered_flat >= 0) {
                        const auto& pt = res.points[static_cast<std::size_t>(hovered_flat)];
                        ImGui::BeginTooltip();
                        mono_text(state.mono_font, "%s = %.4f %s", res.x_id.c_str(), pt.x_value, res.x_unit.c_str());
                        mono_text(state.mono_font, "%s = %.4f %s", res.y_id.c_str(), pt.y_value, res.y_unit.c_str());
                        if (pt.ok) {
                            mono_text(state.mono_font, "Lap: %.3f s (%+.3f s)", pt.lap_time_s, pt.delta_lap_time_s);
                            mono_text(
                                state.mono_font,
                                "%s: %.5f %s",
                                (res.pareto_objective == apexbench::ParetoObjective::MinFuel) ? "Fuel" : "Energy",
                                pt.secondary_obj,
                                secondary_obj_unit(res.pareto_objective)
                            );
                            mono_text(
                                state.mono_font,
                                "|gLat|: %.2f G | Vmax: %.1f kph | US/OS: %.1f/%.1f%%",
                                pt.summary.peak_lat_g,
                                pt.summary.max_speed_kph,
                                pt.summary.understeer_limit_fraction * 100.0,
                                pt.summary.oversteer_limit_fraction * 100.0
                            );
                            if (pt.on_pareto_front) {
                                ImGui::TextColored(state.palette.gain_text, "On Pareto front");
                            }
                        } else {
                            ImGui::TextColored(
                                state.palette.loss_text,
                                "%s",
                                pt.error.empty() ? "Not computed (cancelled)" : pt.error.c_str()
                            );
                        }
                        ImGui::TextColored(state.palette.muted_text, "Click to select");
                        ImGui::EndTooltip();

                        if (ImGui::IsMouseClicked(ImGuiMouseButton_Left) && !ImGui::IsMouseDragging(ImGuiMouseButton_Left, 4.0f)) {
                            ui2.selected_flat_idx = hovered_flat;
                        }
                    }

                    ImPlot::EndPlot();
                }

                ImGui::TableSetColumnIndex(1);
                double px_min = res.base_lap_time_s;
                double px_max = res.base_lap_time_s;
                double py_min = res.base_secondary_obj;
                double py_max = res.base_secondary_obj;

                std::vector<double> par_x;
                std::vector<double> par_y;
                par_x.reserve(res.pareto_indices.size());
                par_y.reserve(res.pareto_indices.size());

                for (const auto& pt : res.points) {
                    if (!pt.ok) {
                        continue;
                    }
                    px_min = std::min(px_min, pt.lap_time_s);
                    px_max = std::max(px_max, pt.lap_time_s);
                    py_min = std::min(py_min, pt.secondary_obj);
                    py_max = std::max(py_max, pt.secondary_obj);
                }
                for (const std::size_t idx : res.pareto_indices) {
                    const auto& pt = res.points[idx];
                    par_x.push_back(pt.lap_time_s);
                    par_y.push_back(pt.secondary_obj);
                }

                const double px_span = std::max(0.01, px_max - px_min);
                const double py_span = std::max(1e-5, py_max - py_min);

                if (ui2.reset_plot_limits) {
                    ImPlot::SetNextAxisLimits(ImAxis_X1, px_min - px_span * 0.10, px_max + px_span * 0.10, ImPlotCond_Always);
                    ImPlot::SetNextAxisLimits(ImAxis_Y1, py_min - py_span * 0.12, py_max + py_span * 0.12, ImPlotCond_Always);
                }

                if (ImPlot::BeginPlot("Pareto Trade-off##sw2d_pareto", ImVec2(-1.0f, 300.0f), ImPlotFlags_NoLegend)) {
                    ImPlot::SetupAxes("Lap Time [s]", secondary_obj_short(res.pareto_objective));
                    if (par_x.size() >= 2) {
                        ImPlot::PlotLine(
                            "Pareto Front",
                            par_x.data(),
                            par_y.data(),
                            static_cast<int>(par_x.size()),
                            line_spec(state.palette.gain_text, 2.0f)
                        );
                    }

                    ImPlot::PushPlotClipRect();
                    ImDrawList* dl = ImPlot::GetPlotDrawList();
                    const ImVec2 mouse_px = ImGui::GetMousePos();
                    const bool plot_hovered = ImPlot::IsPlotHovered();
                    int hovered_flat = -1;
                    float best_d2 = 14.0f * 14.0f;

                    const ImU32 dom_col = ImGui::ColorConvertFloat4ToU32(state.palette.muted_text);
                    const ImU32 par_col = ImGui::ColorConvertFloat4ToU32(state.palette.gain_text);
                    const ImU32 sel_col = ImGui::ColorConvertFloat4ToU32(state.palette.cursor);
                    const ImU32 ref_col = ImGui::ColorConvertFloat4ToU32(state.palette.trace_ref);

                    for (const auto& pt : res.points) {
                        if (!pt.ok) {
                            continue;
                        }
                        const ImVec2 p = ImPlot::PlotToPixels(pt.lap_time_s, pt.secondary_obj);
                        if (pt.on_pareto_front) {
                            dl->AddCircleFilled(p, 5.2f, par_col);
                        } else {
                            dl->AddCircleFilled(p, 3.2f, dom_col);
                        }
                        if (static_cast<int>(pt.flat_index) == ui2.selected_flat_idx) {
                            dl->AddCircle(p, 8.0f, sel_col, 0, 2.2f);
                        }
                        if (plot_hovered) {
                            const float dxp = mouse_px.x - p.x;
                            const float dyp = mouse_px.y - p.y;
                            const float d2 = dxp * dxp + dyp * dyp;
                            if (d2 < best_d2) {
                                best_d2 = d2;
                                hovered_flat = static_cast<int>(pt.flat_index);
                            }
                        }
                    }

                    const ImVec2 bp = ImPlot::PlotToPixels(res.base_lap_time_s, res.base_secondary_obj);
                    dl->AddLine(ImVec2(bp.x - 6.0f, bp.y), ImVec2(bp.x + 6.0f, bp.y), ref_col, 2.0f);
                    dl->AddLine(ImVec2(bp.x, bp.y - 6.0f), ImVec2(bp.x, bp.y + 6.0f), ref_col, 2.0f);
                    ImPlot::PopPlotClipRect();

                    if (hovered_flat >= 0) {
                        const auto& pt = res.points[static_cast<std::size_t>(hovered_flat)];
                        ImGui::BeginTooltip();
                        mono_text(state.mono_font, "%s=%.4f | %s=%.4f", res.x_id.c_str(), pt.x_value, res.y_id.c_str(), pt.y_value);
                        mono_text(
                            state.mono_font,
                            "Lap: %.3f s | %s: %.5f %s",
                            pt.lap_time_s,
                            (res.pareto_objective == apexbench::ParetoObjective::MinFuel) ? "Fuel" : "Energy",
                            pt.secondary_obj,
                            secondary_obj_unit(res.pareto_objective)
                        );
                        if (pt.on_pareto_front) {
                            ImGui::TextColored(state.palette.gain_text, "Pareto optimal");
                        }
                        ImGui::EndTooltip();

                        if (ImGui::IsMouseClicked(ImGuiMouseButton_Left) && !ImGui::IsMouseDragging(ImGuiMouseButton_Left, 4.0f)) {
                            ui2.selected_flat_idx = hovered_flat;
                        }
                    }

                    ImPlot::EndPlot();
                }

                ImGui::EndTable();
            }

            ui2.reset_plot_limits = false;
        }

        void draw_sweep_2d_table(AppState& state) {
            Sweep2DUiState& ui2 = state.sweep2d_ui;
            const apexbench::Sweep2DResult& res = ui2.result;

            const ImGuiTableFlags flags = ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_ScrollX | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingFixedFit;

            if (!ImGui::BeginTable("sweep2d_pts_tbl", 12, flags, ImVec2(0.0f, 210.0f))) {
                return;
            }

            ImGui::TableSetupScrollFreeze(3, 1);
            ImGui::TableSetupColumn("Tag", ImGuiTableColumnFlags_WidthFixed, 34.0f);
            ImGui::TableSetupColumn(res.x_label.c_str(), ImGuiTableColumnFlags_WidthFixed, 82.0f);
            ImGui::TableSetupColumn(res.y_label.c_str(), ImGuiTableColumnFlags_WidthFixed, 82.0f);
            ImGui::TableSetupColumn("Lap [s]", ImGuiTableColumnFlags_WidthFixed, 72.0f);
            ImGui::TableSetupColumn("dT [s]", ImGuiTableColumnFlags_WidthFixed, 74.0f);
            ImGui::TableSetupColumn(secondary_obj_short(res.pareto_objective), ImGuiTableColumnFlags_WidthFixed, 86.0f);
            ImGui::TableSetupColumn("Max [kph]", ImGuiTableColumnFlags_WidthFixed, 70.0f);
            ImGui::TableSetupColumn("|gLat|", ImGuiTableColumnFlags_WidthFixed, 54.0f);
            ImGui::TableSetupColumn("US %", ImGuiTableColumnFlags_WidthFixed, 52.0f);
            ImGui::TableSetupColumn("OS %", ImGuiTableColumnFlags_WidthFixed, 52.0f);
            ImGui::TableSetupColumn("Lift", ImGuiTableColumnFlags_WidthFixed, 42.0f);
            ImGui::TableSetupColumn("Sat", ImGuiTableColumnFlags_WidthFixed, 42.0f);
            ImGui::TableHeadersRow();

            std::vector<std::size_t> order;
            if (ui2.pareto_only_table) {
                order = res.pareto_indices;
            } else {
                order.reserve(res.points.size());
                for (std::size_t i = 0; i < res.points.size(); ++i) {
                    order.push_back(i);
                }
            }

            for (const std::size_t flat_idx : order) {
                const auto& pt = res.points[flat_idx];
                ImGui::PushID(static_cast<int>(flat_idx));
                ImGui::TableNextRow();

                ImGui::TableSetColumnIndex(0);
                const bool is_sel = (static_cast<int>(flat_idx) == ui2.selected_flat_idx);
                const char* tag = (pt.ok && flat_idx == res.best_index)
                    ? "*"
                    : ((pt.ok && pt.on_pareto_front) ? "P" : "-");
                if (ImGui::Selectable(tag, is_sel, ImGuiSelectableFlags_SpanAllColumns)) {
                    ui2.selected_flat_idx = static_cast<int>(flat_idx);
                }

                ImGui::TableSetColumnIndex(1);
                mono_text(state.mono_font, "%.4f", pt.x_value);
                ImGui::TableSetColumnIndex(2);
                mono_text(state.mono_font, "%.4f", pt.y_value);

                if (!pt.ok) {
                    ImGui::TableSetColumnIndex(3);
                    ImGui::TextColored(state.palette.loss_text, pt.error.empty() ? "SKIP" : "ERR");
                    if (ImGui::IsItemHovered() && !pt.error.empty()) {
                        ImGui::SetTooltip("%s", pt.error.c_str());
                    }
                    ImGui::PopID();
                    continue;
                }

                ImGui::TableSetColumnIndex(3);
                mono_text(state.mono_font, "%.3f", pt.lap_time_s);

                ImGui::TableSetColumnIndex(4);
                ImGui::PushStyleColor(
                    ImGuiCol_Text,
                    pt.delta_lap_time_s <= 0.0 ? state.palette.gain_text : state.palette.loss_text
                );
                mono_text(state.mono_font, "%+.3f", pt.delta_lap_time_s);
                ImGui::PopStyleColor();

                ImGui::TableSetColumnIndex(5);
                mono_text(state.mono_font, "%.5f", pt.secondary_obj);
                ImGui::TableSetColumnIndex(6);
                mono_text(state.mono_font, "%.1f", pt.summary.max_speed_kph);
                ImGui::TableSetColumnIndex(7);
                mono_text(state.mono_font, "%.2f", pt.summary.peak_lat_g);
                ImGui::TableSetColumnIndex(8);
                mono_text(state.mono_font, "%.1f", pt.summary.understeer_limit_fraction * 100.0);
                ImGui::TableSetColumnIndex(9);
                mono_text(state.mono_font, "%.1f", pt.summary.oversteer_limit_fraction * 100.0);
                ImGui::TableSetColumnIndex(10);
                mono_text(state.mono_font, "%zu", pt.summary.wheel_lift_events);
                ImGui::TableSetColumnIndex(11);
                mono_text(state.mono_font, "%zu", pt.summary.tire_saturated_events);

                ImGui::PopID();
            }

            ImGui::EndTable();
        }

        void render_sweep_1d_tab(AppState& state) {
            SweepUiState& ui = state.sweep_ui;
            const auto params = apexbench::all_sweep_parameters();
            ui.param_idx = std::clamp(ui.param_idx, 0, static_cast<int>(params.size()) - 1);

            if (!ui.range_initialized) {
                apply_auto_range_1d(state);
            }

            if (ImGui::BeginTable("sweep_split_1d", 2, ImGuiTableFlags_Resizable | ImGuiTableFlags_BordersInnerV, ImVec2(0.0f, 0.0f))) {
                ImGui::TableSetupColumn("Config", ImGuiTableColumnFlags_WidthStretch, 0.28f);
                ImGui::TableSetupColumn("Results", ImGuiTableColumnFlags_WidthStretch, 0.72f);
                ImGui::TableNextRow();

                ImGui::TableSetColumnIndex(0);
                if (ImGui::BeginChild("sweep1d_cfg_scroll", ImVec2(0.0f, 0.0f), false)) {
                    render_shared_inputs(state, "sw1d_inputs");

                    ImGui::SeparatorText("Sweep 1D");
                    const auto& cur_info = params[static_cast<std::size_t>(ui.param_idx)];
                    if (ImGui::BeginCombo("Parameter##sw_param", cur_info.label)) {
                        for (std::size_t i = 0; i < params.size(); ++i) {
                            const bool is_sel = (static_cast<int>(i) == ui.param_idx);
                            const std::string lbl = (params[i].unit[0] != '\0')
                                ? (std::string(params[i].label) + " [" + params[i].unit + "]")
                                : std::string(params[i].label);
                            if (ImGui::Selectable(lbl.c_str(), is_sel)) {
                                ui.param_idx = static_cast<int>(i);
                                apply_auto_range_1d(state);
                            }
                        }
                         ImGui::EndCombo();
                    }

                    ImGui::InputDouble("Min##sw1d_min", &ui.min_value, 0.0, 0.0, "%.4f");
                    ImGui::InputDouble("Max##sw1d_max", &ui.max_value, 0.0, 0.0, "%.4f");
                    ImGui::InputInt("Steps##sw1d_steps", &ui.steps, 1, 2);
                    ui.steps = std::clamp(ui.steps, 2, 101);

                    static const char* kModels[] = {"PointMass", "LoadTransfer"};
                    ImGui::Combo("Solver##sw1d_model", &ui.model_idx, kModels, 2);
                    ImGui::InputDouble("Target ds [m]##sw1d_ds", &ui.target_ds_m, 0.1, 0.5, "%.2f");
                    ui.target_ds_m = std::clamp(ui.target_ds_m, 0.25, 10.0);

                    if (ImGui::Button("Auto Range##sw1d_auto")) {
                        apply_auto_range_1d(state);
                    }
                    ImGui::SameLine();
                    if (ImGui::Button("Run Sweep##sw1d_run")) {
                        run_sweep_1d_from_ui(state);
                    }

                    ImGui::Combo("Secondary##sw_sec", &ui.secondary_metric_idx, kSecondaryMetrics, 5);

                    ImGui::SeparatorText("Actions");
                    const bool can_apply_best = (ui.has_result && ui.result.valid_count > 0);
                    ImGui::BeginDisabled(!can_apply_best);
                    if (ImGui::Button("Apply Best to Editor##sw1d_best")) {
                        apply_sweep_1d_point_to_editor(state, ui.result.best_index);
                    }
                    ImGui::EndDisabled();

                    const bool can_apply_sel = (ui.has_result && ui.selected_row_idx >= 0 && static_cast<std::size_t>(ui.selected_row_idx) < ui.result.points.size() && ui.result.points[static_cast<std::size_t>(ui.selected_row_idx)].ok);
                    ImGui::BeginDisabled(!can_apply_sel);
                    if (ImGui::Button("Apply Selected to Editor##sw1d_sel")) {
                        apply_sweep_1d_point_to_editor(state, static_cast<std::size_t>(ui.selected_row_idx));
                    }
                    ImGui::EndDisabled();

                    ImGui::BeginDisabled(!ui.has_result);
                    if (ImGui::Button("Export Sweep CSV...##sw1d_csv")) {
                        const std::string v_part = sanitize_filename_part(ui.result.vehicle_name, "vehicle");
                        const std::string def_name = v_part + "_" + ui.result.parameter_id + "_sweep.csv";
                        const auto picked = save_csv_dialog("Export 1D sweep CSV", default_export_dir(state), def_name);
                        if (picked.has_value()) {
                            try {
                                apexbench::export_sweep_1d_csv(*picked, ui.result);
                                ui.status = "Exported " + path_to_utf8(picked->filename());
                                ui.status_is_error = false;
                            } catch (const std::exception& ex) {
                                ui.status = std::string("Export error: ") + ex.what();
                                ui.status_is_error = true;
                            }
                        }
                    }
                    ImGui::EndDisabled();

                    if (!ui.status.empty()) {
                        ImGui::Spacing();
                        ImGui::PushStyleColor(
                            ImGuiCol_Text,
                            ui.status_is_error ? state.palette.loss_text : state.palette.gain_text
                        );
                        ImGui::TextWrapped("%s", ui.status.c_str());
                        ImGui::PopStyleColor();
                    }

                    if (ui.has_result && !ui.result.warnings.empty()) {
                        ImGui::Spacing();
                        ImGui::TextColored(state.palette.loss_text, "Warnings:");
                        for (const std::string& w : ui.result.warnings) {
                            ImGui::Bullet();
                            ImGui::TextWrapped("%s", w.c_str());
                        }
                    }
                }
                ImGui::EndChild();

                ImGui::TableSetColumnIndex(1);
                if (ImGui::BeginChild("sweep1d_res_scroll", ImVec2(0.0f, 0.0f), false)) {
                    if (!ui.has_result) {
                        ImGui::TextColored(
                            state.palette.muted_text,
                            "Configure vehicle, track, parameter range, and press Run Sweep."
                        );
                    } else {
                        const auto& res = ui.result;
                        const auto& best = res.points[res.best_index];
                        mono_text(
                            state.mono_font,
                            "%s | Base: %.4f %s (%.3f s) | Best: %.4f %s (%.3f s, %+.3f s)",
                            res.parameter_label.c_str(),
                            res.base_param_value,
                            res.parameter_unit.c_str(),
                            res.base_lap_time_s,
                            best.value,
                            res.parameter_unit.c_str(),
                            best.lap_time_s,
                            best.delta_lap_time_s
                        );
                        ImGui::Separator();
                        draw_sweep_1d_plots(state);
                        draw_sweep_1d_table(state);
                    }
                }
                ImGui::EndChild();

                ImGui::EndTable();
            }
        }

        void render_sweep_2d_tab(AppState& state) {
            SweepUiState& ui = state.sweep_ui;
            Sweep2DUiState& ui2 = state.sweep2d_ui;
            const auto params = apexbench::all_sweep_parameters();
            ui2.x_param_idx = std::clamp(ui2.x_param_idx, 0, static_cast<int>(params.size()) - 1);
            ui2.y_param_idx = std::clamp(ui2.y_param_idx, 0, static_cast<int>(params.size()) - 1);

            if (!ui2.x_range_initialized) {
                apply_auto_range_2d_x(state);
            }
            if (!ui2.y_range_initialized) {
                apply_auto_range_2d_y(state);
            }

            const bool running = (ui2.active_job != nullptr);

            if (ImGui::BeginTable("sweep_split_2d", 2, ImGuiTableFlags_Resizable | ImGuiTableFlags_BordersInnerV, ImVec2(0.0f, 0.0f))) {
                ImGui::TableSetupColumn("Config", ImGuiTableColumnFlags_WidthStretch, 0.28f);
                ImGui::TableSetupColumn("Results", ImGuiTableColumnFlags_WidthStretch, 0.72f);
                ImGui::TableNextRow();

                ImGui::TableSetColumnIndex(0);
                if (ImGui::BeginChild("sweep2d_cfg_scroll", ImVec2(0.0f, 0.0f), false)) {
                    ImGui::BeginDisabled(running);
                    render_shared_inputs(state, "sw2d_inputs");

                    ImGui::SeparatorText("Axis X");
                    const auto& x_info = params[static_cast<std::size_t>(ui2.x_param_idx)];
                    if (ImGui::BeginCombo("Param X##sw2d_px", x_info.label)) {
                        for (std::size_t i = 0; i < params.size(); ++i) {
                            const bool is_sel = (static_cast<int>(i) == ui2.x_param_idx);
                            const std::string lbl = (params[i].unit[0] != '\0')
                                ? (std::string(params[i].label) + " [" + params[i].unit + "]")
                                : std::string(params[i].label);
                            if (ImGui::Selectable(lbl.c_str(), is_sel)) {
                                ui2.x_param_idx = static_cast<int>(i);
                                apply_auto_range_2d_x(state);
                            }
                        }
                        ImGui::EndCombo();
                    }
                    ImGui::InputDouble("Min X##sw2d_xmin", &ui2.x_min, 0.0, 0.0, "%.4f");
                    ImGui::InputDouble("Max X##sw2d_xmax", &ui2.x_max, 0.0, 0.0, "%.4f");
                    ImGui::InputInt("Steps X##sw2d_xs", &ui2.x_steps, 1, 2);
                    ui2.x_steps = std::clamp(ui2.x_steps, 2, 50);
                    if (ImGui::SmallButton("Auto X##sw2d_ax")) {
                        apply_auto_range_2d_x(state);
                    }

                    ImGui::SeparatorText("Axis Y");
                    const auto& y_info = params[static_cast<std::size_t>(ui2.y_param_idx)];
                    if (ImGui::BeginCombo("Param Y##sw2d_py", y_info.label)) {
                        for (std::size_t i = 0; i < params.size(); ++i) {
                            const bool is_sel = (static_cast<int>(i) == ui2.y_param_idx);
                            const std::string lbl = (params[i].unit[0] != '\0')
                                ? (std::string(params[i].label) + " [" + params[i].unit + "]")
                                : std::string(params[i].label);
                            if (ImGui::Selectable(lbl.c_str(), is_sel)) {
                                ui2.y_param_idx = static_cast<int>(i);
                                apply_auto_range_2d_y(state);
                            }
                        }
                        ImGui::EndCombo();
                    }
                    ImGui::InputDouble("Min Y##sw2d_ymin", &ui2.y_min, 0.0, 0.0, "%.4f");
                    ImGui::InputDouble("Max Y##sw2d_ymax", &ui2.y_max, 0.0, 0.0, "%.4f");
                    ImGui::InputInt("Steps Y##sw2d_ys", &ui2.y_steps, 1, 2);
                    ui2.y_steps = std::clamp(ui2.y_steps, 2, 50);
                    if (ImGui::SmallButton("Auto Y##sw2d_ay")) {
                        apply_auto_range_2d_y(state);
                    }

                    ImGui::SeparatorText("Solver & Pareto");
                    static const char* kModels[] = {"PointMass", "LoadTransfer"};
                    ImGui::Combo("Solver##sw2d_model", &ui.model_idx, kModels, 2);
                    ImGui::InputDouble("Target ds [m]##sw2d_ds", &ui.target_ds_m, 0.1, 0.5, "%.2f");
                    ui.target_ds_m = std::clamp(ui.target_ds_m, 0.25, 10.0);
                    ImGui::Combo("Pareto 2nd##sw2d_obj", &ui2.pareto_obj_idx, kParetoObjectives, 2);
                    ImGui::InputInt("Threads (0=auto)##sw2d_thr", &ui2.threads, 1, 2);
                    ui2.threads = std::clamp(ui2.threads, 0, 32);

                    if (ImGui::Button("Run 2D Sweep")) {
                        start_sweep_2d_job(state);
                    }
                    ImGui::EndDisabled();

                    if (running && ui2.active_job) {
                        ImGui::SameLine();
                        if (ImGui::Button("Cancel")) {
                            ui2.active_job->cancel.store(true, std::memory_order_relaxed);
                            ui2.status = "Cancelling...";
                            ui2.status_is_error = false;
                        }
                        const std::size_t done = ui2.active_job->completed.load(std::memory_order_relaxed);
                        const std::size_t total = std::max<std::size_t>(1, ui2.active_job->total);
                        const float frac = static_cast<float>(done) / static_cast<float>(total);
                        char prog_buf[48]{};
                        std::snprintf(prog_buf, sizeof(prog_buf), "%zu / %zu (%.0f%%)", done, total, frac * 100.0f);
                        ImGui::ProgressBar(frac, ImVec2(-1.0f, 0.0f), prog_buf);
                    }

                    ImGui::SeparatorText("Display");
                    ImGui::Combo("Heatmap##sw2d_hm_metric", &ui2.heatmap_metric_idx, kHeatmapMetrics, 6);
                    ImGui::Checkbox("Show Pareto markers", &ui2.show_pareto_overlay);
                    ImGui::Checkbox("Show cell values", &ui2.show_cell_values);
                    ImGui::Checkbox("Table: Pareto only", &ui2.pareto_only_table);
                    if (ui2.has_result && ImGui::SmallButton("Reset plot zoom")) {
                        ui2.reset_plot_limits = true;
                    }

                    ImGui::SeparatorText("Actions");
                    const bool can_apply_best = (ui2.has_result && ui2.result.valid_count > 0);
                    ImGui::BeginDisabled(!can_apply_best);
                    if (ImGui::Button("Apply Best to Editor##sw2d_best")) {
                        apply_sweep_2d_point_to_editor(state, ui2.result.best_index);
                    }
                    ImGui::EndDisabled();

                    const bool can_apply_sel = (ui2.has_result && ui2.selected_flat_idx >= 0 && static_cast<std::size_t>(ui2.selected_flat_idx) < ui2.result.points.size() && ui2.result.points[static_cast<std::size_t>(ui2.selected_flat_idx)].ok);
                    ImGui::BeginDisabled(!can_apply_sel);
                    if (ImGui::Button("Apply Selected to Editor##sw2d_sel")) {
                        apply_sweep_2d_point_to_editor(state, static_cast<std::size_t>(ui2.selected_flat_idx));
                    }
                    ImGui::EndDisabled();

                    ImGui::BeginDisabled(!ui2.has_result);
                    if (ImGui::Button("Export 2D Sweep CSV...")) {
                        const std::string v_part = sanitize_filename_part(ui2.result.vehicle_name, "vehicle");
                        const std::string def_name = v_part + "_" + ui2.result.x_id + "_vs_" + ui2.result.y_id + "_sweep2d.csv";
                        const auto picked = save_csv_dialog("Export 2D sweep CSV", default_export_dir(state), def_name);
                        if (picked.has_value()) {
                            try {
                                apexbench::export_sweep_2d_csv(*picked, ui2.result);
                                ui2.status = "Exported " + path_to_utf8(picked->filename());
                                ui2.status_is_error = false;
                            } catch (const std::exception& ex) {
                                ui2.status = std::string("Export error: ") + ex.what();
                                ui2.status_is_error = true;
                            }
                        }
                    }
                    ImGui::EndDisabled();

                    if (!ui2.status.empty()) {
                        ImGui::Spacing();
                        ImGui::PushStyleColor(
                            ImGuiCol_Text,
                            ui2.status_is_error ? state.palette.loss_text : state.palette.gain_text
                        );
                        ImGui::TextWrapped("%s", ui2.status.c_str());
                        ImGui::PopStyleColor();
                    }

                    if (ui2.has_result && !ui2.result.warnings.empty()) {
                        ImGui::Spacing();
                        ImGui::TextColored(state.palette.loss_text, "Warnings:");
                        for (const std::string& w : ui2.result.warnings) {
                            ImGui::Bullet();
                            ImGui::TextWrapped("%s", w.c_str());
                        }
                    }
                }
                ImGui::EndChild();

                ImGui::TableSetColumnIndex(1);
                if (ImGui::BeginChild("sweep2d_res_scroll", ImVec2(0.0f, 0.0f), false)) {
                    if (!ui2.has_result) {
                        ImGui::TextColored(
                            state.palette.muted_text,
                            "Pick distinct X and Y parameters and press Run 2D Sweep (runs asynchronously)."
                        );
                    } else {
                        const auto& res = ui2.result;
                        const auto& best = res.points[res.best_index];
                        mono_text(
                            state.mono_font,
                            "%s vs %s | Best: (%.4f, %.4f) -> %.3f s (%+.3f s) | Pareto: %zu/%zu | %zu thr",
                            res.x_label.c_str(),
                            res.y_label.c_str(),
                            best.x_value,
                            best.y_value,
                            best.lap_time_s,
                            best.delta_lap_time_s,
                            res.pareto_indices.size(),
                            res.valid_count,
                            res.threads_used
                        );
                        ImGui::Separator();
                        draw_sweep_2d_heatmap_and_pareto(state);
                        draw_sweep_2d_table(state);
                    }
                }
                ImGui::EndChild();

                ImGui::EndTable();
            }

        }
    }

    void render_sweep_window(AppState& state) {

        poll_sweep_2d_job(state);

        const auto& txt = apex::ui_text();
        if (!ImGui::Begin(txt.win_sweep)) {
            ImGui::End();
            return;
        }

        ensure_default_paths(state);

        if (ImGui::BeginTabBar("sweep_mode_tabs")) {
            if (ImGui::BeginTabItem("Sweep 1D")) {
                render_sweep_1d_tab(state);
                ImGui::EndTabItem();
            }
            if (ImGui::BeginTabItem("2D Heatmap & Pareto")) {
                render_sweep_2d_tab(state);
                ImGui::EndTabItem();
            }
            ImGui::EndTabBar();
        }

        ImGui::End();
    }
}