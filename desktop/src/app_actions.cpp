#include "app_actions.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <string>
#include "apexbench/io.hpp"
#include "core_bridge.hpp"
#include "data_loader.hpp"
#include "file_dialog.hpp"

namespace apex {

    void refresh_comparison(AppState& state) {
        state.comparison = {};
        const auto n = static_cast<int>(state.session.runs.size());
        if (n >= 2 && state.cand_idx >= 0 && state.cand_idx < n && state.ref_idx >= 0 && state.ref_idx < n && state.cand_idx != state.ref_idx) {
            state.comparison = apex::compare_laps(
                state.session.runs[static_cast<std::size_t>(state.ref_idx)].telemetry,
                state.session.runs[static_cast<std::size_t>(state.cand_idx)].telemetry
            );
        }
        if (!state.comparison.valid() && state.color_mode == TrackColorMode::DeltaT) {
            state.color_mode = TrackColorMode::Phase;
        }
        if (state.cand_idx >= 0 && state.cand_idx < n) {
            const auto& tel = state.session.runs[static_cast<std::size_t>(state.cand_idx)].telemetry;
            const bool can_elev = tel.has_elevation && tel.elevation_m.size() == tel.size();
            const bool can_grade = tel.has_elevation && tel.grade_deg.size() == tel.size();
            const bool can_thermal = tel.has_tire_thermal && tel.tire_thermal_active && tel.tire_temp_front_C.size() == tel.size() && tel.tire_temp_rear_C.size() == tel.size();
            if ((!can_grade && state.color_mode == TrackColorMode::Grade) || (!can_elev && state.color_mode == TrackColorMode::Elevation) || (!can_thermal && state.color_mode == TrackColorMode::TireTemp)) {
                state.color_mode = TrackColorMode::Phase;
            } else if (state.color_mode == TrackColorMode::Grade || state.color_mode == TrackColorMode::Elevation || state.color_mode == TrackColorMode::TireTemp) {
                state.color_mode = TrackColorMode::Phase;
            }
        }
    }

    void reload_session(AppState& state) {
        state.session = apex::load_session_from_dir(state.output_dir);
        state.cand_idx = 0;
        state.ref_idx = 0;

        const auto& runs = state.session.runs;
        if (!runs.empty()) {
            state.cand_idx = static_cast<int>(runs.size() - 1);
            for (std::size_t i = 0; i < runs.size(); ++i) {
                if (runs[i].key == "pacejka") state.cand_idx = static_cast<int>(i);
                if (runs[i].key == "baseline") state.ref_idx = static_cast<int>(i);
            }
            if (state.ref_idx == state.cand_idx && runs.size() >= 2) {
                state.ref_idx = (state.cand_idx == 0) ? 1 : 0;
            }
            const auto& tel = runs[static_cast<std::size_t>(state.cand_idx)].telemetry;
            state.x_min = 0.0;
            state.x_max = std::max(1.0, tel.total_length_m);
            state.cursor_s_m = 0.0;
        }

        state.reset_x_limits = true;
        state.reset_track_limits = true;
        state.reset_gg_limits = true;
        refresh_comparison(state);
    }

    void refresh_asset_lists(AppState& state) {
        const std::filesystem::path repo_dir(APEXBENCH_REPO_DIR);
        state.vehicle_files = apex::scan_json_files({
            repo_dir / "data" / "vehicles",
            repo_dir / "engine" / "data" / "vehicles"
        });
        state.track_files = apex::scan_json_files({
            repo_dir / "data" / "tracks",
            repo_dir / "engine" / "data" / "tracks"
        });

        if (state.selected_vehicle_path.empty() && !state.vehicle_files.empty()) {
            state.selected_vehicle_path = state.vehicle_files.front();
            for (const auto& p : state.vehicle_files) {
                if (apex::path_to_utf8(p.filename()) == "fsae_pacejka.json") {
                    state.selected_vehicle_path = p;
                    break;
                }
            }
        }
        if (state.selected_track_path.empty() && !state.track_files.empty()) {
            state.selected_track_path = state.track_files.front();
        }
    }

    void save_live_telemetry_dialog(AppState& state) {
        if (!state.last_artifact.valid) {
            return;
        }
        const auto out_path = apex::save_csv_dialog(
            "Save telemetry CSV",
            state.output_dir,
            "telemetry_live.csv"
        );
        if (!out_path) {
            return;
        }
        try {
            apexbench::write_telemetry_csv(*out_path, state.last_artifact.result);
            state.solver_status = "Saved telemetry: " + apex::path_to_utf8(out_path->filename());
            state.solver_status_is_error = false;
        } catch (const std::exception& ex) {
            state.solver_status = std::string("Save failed: ") + ex.what();
            state.solver_status_is_error = true;
        }
    }

    void run_solver_from_ui(AppState& state) {
        const auto model = (state.solver_model_idx == 0)
        ? apexbench::SolverModel::PointMass
        : apexbench::SolverModel::LoadTransfer;

        const char* model_tag = (model == apexbench::SolverModel::PointMass) ? "pm" : "lt";
        const char* model_short = (model == apexbench::SolverModel::PointMass) ? "PM" : "LT";

        const std::string veh_stem = apex::path_to_utf8(state.selected_vehicle_path.stem());
        std::string key = "live_" + veh_stem + "_" + model_tag;
        std::string label = "[Live] " + veh_stem + " (" + model_short + ")";
        if (state.append_live_run) {
            ++state.live_run_counter;
            key += "_" + std::to_string(state.live_run_counter);
            label += " #" + std::to_string(state.live_run_counter);
        }

        apex::LiveRunArtifact artifact{};
        apex::RunEntry run{};
        std::string err;
        if (!apex::execute_live_simulation(
            state.selected_vehicle_path,
            state.selected_track_path,
            model,
            state.target_ds_m,
            key,
            label,
            artifact,
            run,
            err
        )) {
            state.solver_status = err;
            state.solver_status_is_error = true;
            return;
        }

        std::string prev_ref_key;
        if (!state.session.runs.empty() && state.ref_idx >= 0 && state.ref_idx < static_cast<int>(state.session.runs.size())) {
            prev_ref_key = state.session.runs[static_cast<std::size_t>(state.ref_idx)].key;
        }

        int target_idx = -1;
        if (!state.append_live_run) {
            for (std::size_t i = 0; i < state.session.runs.size(); ++i) {
                if (state.session.runs[i].key == key) {
                    state.session.runs[i] = std::move(run);
                    target_idx = static_cast<int>(i);
                    break;
                }
            }
        }
        if (target_idx < 0) {
            state.session.runs.push_back(std::move(run));
            target_idx = static_cast<int>(state.session.runs.size() - 1);
        }

        state.cand_idx = target_idx;
        if (state.session.runs.size() >= 2) {
            int restored_ref = -1;
            for (std::size_t i = 0; i < state.session.runs.size(); ++i) {
                if (state.session.runs[i].key == prev_ref_key && static_cast<int>(i) != state.cand_idx) {
                    restored_ref = static_cast<int>(i);
                    break;
                }
            }
            state.ref_idx = (restored_ref >= 0) ? restored_ref : ((state.cand_idx == 0) ? 1 : 0);
        } else {
            state.ref_idx = 0;
        }

        state.last_artifact = std::move(artifact);
        const auto& tel = state.session.runs[static_cast<std::size_t>(state.cand_idx)].telemetry;
        state.cursor_s_m = std::clamp(state.cursor_s_m, 0.0, std::max(0.0, tel.total_length_m));
        state.reset_x_limits = true;
        state.reset_track_limits = true;
        state.reset_gg_limits = true;
        refresh_comparison(state);

        char msg[192];
        std::snprintf(
            msg,
            sizeof(msg),
            "Done in %.1f ms | Lap %.3f s | %zu pts",
            state.last_artifact.elapsed_ms,
            state.last_artifact.result.summary.lap_time_s,
            state.last_artifact.result.samples.size()
        );
        state.solver_status = msg;
        state.solver_status_is_error = false;
    }

}
