#include "panels/panels.hpp"

#include <algorithm>
#include <cstddef>
#include <exception>
#include <filesystem>
#include <string>
#include <vector>

#include "imgui.h"
#include "implot.h"

#include "apexbench/io.hpp"
#include "apexbench/stint.hpp"
#include "file_dialog.hpp"
#include "strings.hpp"
#include "ui_helpers.hpp"


namespace apex {

    namespace {
        

        void sync_default_paths(AppState& state) {
            StintUiState& ui = state.stint_ui;
            if (ui.vehicle_path.empty()) {
                if (!state.selected_vehicle_path.empty()) {
                    ui.vehicle_path = state.selected_vehicle_path;
                } else if (!state.vehicle_files.empty()) {
                    ui.vehicle_path = state.vehicle_files.front();
                }
            }
            if (ui.track_path.empty()) {
                if (!state.selected_track_path.empty()) {
                    ui.track_path = state.selected_track_path;
                } else if (!state.track_files.empty()) {
                    ui.track_path = state.track_files.front();
                }
            }
        }

        void draw_path_combo(
            const char* label,
            const std::vector<std::filesystem::path>& files,
            std::filesystem::path& selected
        ) {
            const std::string preview = selected.empty()
                ? "(none)"
                : path_to_utf8(selected.filename());
            if (ImGui::BeginCombo(label, preview.c_str())) {
                for (const std::filesystem::path& p : files) {
                    const bool is_sel = (p == selected);
                    const std::string name = path_to_utf8(p.filename());
                    ImGui::PushID(path_to_utf8(p).c_str());
                    if (ImGui::Selectable(name.c_str(), is_sel)) {
                        selected = p;
                    }
                    if (ImGui::IsItemHovered()) {
                        ImGui::SetTooltip("%s", path_to_utf8(p).c_str());
                    }
                    if (is_sel) {
                        ImGui::SetItemDefaultFocus();
                    }
                    ImGui::PopID();
                }
                ImGui::EndCombo();
            }
        }

        void run_stint_from_ui(AppState& state) {
            StintUiState& ui = state.stint_ui;
            try {
                if (ui.laps < 1) {
                    throw std::runtime_error("El numero de vueltas debe ser >= 1.");
                }

                apexbench::VehicleConfig vehicle{};
                if (ui.use_editor_vehicle) {
                    if (!state.vehicle_editor_loaded) {
                        throw std::runtime_error("No hay vehiculo cargado en Vehicle Editor.");
                    }
                    vehicle = state.editor_vehicle;
                } else {
                    if (ui.vehicle_path.empty()) {
                        throw std::runtime_error("Selecciona un archivo JSON de vehiculo.");
                    }
                    vehicle = apexbench::load_vehicle_json(ui.vehicle_path);
                }

                apexbench::TrackConfig track{};
                if (ui.use_editor_track) {
                    if (!state.track_editor_loaded) {
                        throw std::runtime_error("No hay pista cargada en Track Editor.");
                    }
                    track = state.editor_track;
                } else {
                    if (ui.track_path.empty()) {
                        throw std::runtime_error("Selecciona un archivo JSON de circuito.");
                    }
                    track = apexbench::load_track_json(ui.track_path);
                }

                apexbench::StintConfig cfg{};
                cfg.laps = static_cast<std::size_t>(ui.laps);
                cfg.model = (ui.model_idx == 0)
                    ? apexbench::SolverModel::PointMass
                    : apexbench::SolverModel::LoadTransfer;
                cfg.target_ds_m = ui.target_ds_m;
                cfg.grip_drop_per_lap = ui.grip_drop_per_lap;
                cfg.grip_drop_per_kWh = ui.grip_drop_per_kWh;
                cfg.min_grip_scale = ui.min_grip_scale;
                cfg.update_fuel_mass = ui.update_fuel_mass;
                cfg.initial_fuel_L = ui.initial_fuel_L;
                cfg.min_soc_cutoff = ui.min_soc_cutoff;

                ui.result = apexbench::run_stint(vehicle, track, cfg);
                ui.tracked_soc = (vehicle.energy_mode == apexbench::EnergyMode::Electric && vehicle.battery_capacity_kWh > 0.0);
                ui.is_fuel = (vehicle.energy_mode == apexbench::EnergyMode::Fuel);
                ui.tracked_thermal = vehicle.tire_thermal.enabled;
                ui.has_result = true;
                ui.reset_plot_limits = true;
                ui.status_is_error = false;

                ui.status = "OK: " + std::to_string(ui.result.completed_laps) + " / " + std::to_string(cfg.laps) + " vueltas completadas.";
                if (ui.result.stopped_low_soc) {
                    ui.status += " (Detenido por bajo SOC)";
                } else if (ui.result.stopped_out_of_fuel) {
                    ui.status += " (Detenido: sin combustible)";
                }
            } catch (const std::exception& ex) {
                ui.status = std::string("Error: ") + ex.what();
                ui.status_is_error = true;
            }
        }

        void export_stint_from_ui(AppState& state) {
            StintUiState& ui = state.stint_ui;
            if (!ui.has_result) {
                ui.status = "Ejecuta primero un stint para exportar el CSV.";
                ui.status_is_error = true;
                return;
            }
            const std::filesystem::path init_dir = state.output_dir.empty()
                ? std::filesystem::current_path()
                : std::filesystem::path(state.output_dir);
            const auto out = save_csv_dialog("Export Stint CSV", init_dir, "stint.csv");
            if (!out.has_value()) {
                return;
            }
            try {
                apexbench::export_stint_csv(*out, ui.result);
                ui.status = "Exportado: " + path_to_utf8(*out);
                ui.status_is_error = false;
            } catch (const std::exception& ex) {
                ui.status = std::string("Error al exportar: ") + ex.what();
                ui.status_is_error = true;
            }
        }

        void draw_stint_plots(AppState& state, float plot_h) {
            StintUiState& ui = state.stint_ui;
            const apexbench::StintResult& res = ui.result;
            const Palette& pal = state.palette;
            const int n = static_cast<int>(res.laps.size());
            if (n <= 0) {
                return;
            }

            std::vector<double> xs;
            std::vector<double> lap_time;
            std::vector<double> delta_l1;
            std::vector<double> grip;
            std::vector<double> mass;
            std::vector<double> energy_net;
            std::vector<double> energy_regen;
            std::vector<double> soc_end_pct;
            std::vector<double> temp_f_end;
            std::vector<double> temp_r_end;
            std::vector<double> temp_f_peak;
            std::vector<double> temp_r_peak;
            xs.reserve(res.laps.size());
            lap_time.reserve(res.laps.size());
            delta_l1.reserve(res.laps.size());
            grip.reserve(res.laps.size());
            mass.reserve(res.laps.size());
            energy_net.reserve(res.laps.size());
            energy_regen.reserve(res.laps.size());
            soc_end_pct.reserve(res.laps.size());
            temp_f_end.reserve(res.laps.size());
            temp_r_end.reserve(res.laps.size());
            temp_f_peak.reserve(res.laps.size());
            temp_r_peak.reserve(res.laps.size());

            for (const apexbench::StintLapResult& r : res.laps) {
                xs.push_back(static_cast<double>(r.lap_index));
                lap_time.push_back(r.lap_time_s);
                delta_l1.push_back(r.delta_to_lap1_s);
                grip.push_back(r.grip_multiplier);
                mass.push_back(r.start_mass_kg);
                energy_net.push_back(r.net_energy_kWh);
                energy_regen.push_back(r.regen_energy_kWh);
                soc_end_pct.push_back(r.end_soc * 100.0);
                temp_f_end.push_back(r.end_tire_temp_front_C);
                temp_r_end.push_back(r.end_tire_temp_rear_C);
                temp_f_peak.push_back(r.peak_tire_temp_front_C);
                temp_r_peak.push_back(r.peak_tire_temp_rear_C);
            }

            const char* chart_modes[] = {
                "Lap Time / Delta",
                "Grip / Mass",
                "Energy / SOC",
                "Tire Temp [C]"
            };
            ui.chart_mode_idx = std::clamp(ui.chart_mode_idx, 0, 3);
            ImGui::SetNextItemWidth(190.0f);
            if (ImGui::Combo("##StintChartMode", &ui.chart_mode_idx, chart_modes, 4)) {
                ui.reset_plot_limits = true;
            }
            ImGui::SameLine();
            if (ImGui::Button("Fit##StintFit")) {
                ui.reset_plot_limits = true;
            }

            if (ui.reset_plot_limits) {
                ImPlot::SetNextAxesToFit();
                ui.reset_plot_limits = false;
            }

            if (ui.chart_mode_idx == 0) {
                if (ImPlot::BeginPlot("##StintTimePlot", ImVec2(-1.0f, plot_h))) {
                    ImPlot::SetupAxis(ImAxis_X1, "Lap");
                    ImPlot::SetupAxis(ImAxis_Y1, "Lap time [s]");
                    ImPlot::SetupAxis(ImAxis_Y2, "Delta vs L1 [s]", ImPlotAxisFlags_AuxDefault);

                    ImPlot::SetAxis(ImAxis_Y1);
                    ImPlot::PlotLine("Lap time [s]", xs.data(), lap_time.data(), n, line_spec(pal.phase_accel, 2.2f));
                    ImPlot::PlotScatter("Lap time [s]", xs.data(), lap_time.data(), n, marker_spec(ImPlotMarker_Circle, 4.0f, pal.phase_accel, 1.0f, pal.phase_accel));

                    ImPlot::SetAxis(ImAxis_Y2);
                    ImPlot::PlotLine("Delta vs L1 [s]", xs.data(), delta_l1.data(), n, line_spec(pal.phase_brake, 1.8f));
                    ImPlot::PlotScatter("Delta vs L1 [s]", xs.data(), delta_l1.data(), n, marker_spec(ImPlotMarker_Diamond, 4.0f, pal.phase_brake, 1.0f, pal.phase_brake));

                    ImPlot::EndPlot();
                }
            } else if (ui.chart_mode_idx == 1) {
                if (ImPlot::BeginPlot("##StintGripMassPlot", ImVec2(-1.0f, plot_h))) {
                    ImPlot::SetupAxis(ImAxis_X1, "Lap");
                    ImPlot::SetupAxis(ImAxis_Y1, "Grip multiplier");
                    ImPlot::SetupAxis(ImAxis_Y2, "Start mass [kg]", ImPlotAxisFlags_AuxDefault);

                    ImPlot::SetAxis(ImAxis_Y1);
                    ImPlot::PlotLine("Grip mult", xs.data(), grip.data(), n, line_spec(pal.phase_corner, 2.2f));
                    ImPlot::PlotScatter("Grip mult", xs.data(), grip.data(), n, marker_spec(ImPlotMarker_Circle, 4.0f, pal.phase_corner, 1.0f, pal.phase_corner));

                    ImPlot::SetAxis(ImAxis_Y2);
                    ImPlot::PlotLine("Mass [kg]", xs.data(), mass.data(), n, line_spec(pal.phase_top_speed, 1.8f));
                    ImPlot::PlotScatter("Mass [kg]", xs.data(), mass.data(), n, marker_spec(ImPlotMarker_Square, 4.0f, pal.phase_top_speed, 1.0f, pal.phase_top_speed));

                    ImPlot::EndPlot();
                }
            } else if (ui.chart_mode_idx == 2) {
                if (ImPlot::BeginPlot("##StintEnergyPlot", ImVec2(-1.0f, plot_h))) {
                    ImPlot::SetupAxis(ImAxis_X1, "Lap");
                    ImPlot::SetupAxis(ImAxis_Y1, "Energy [kWh]");
                    if (ui.tracked_soc) {
                        ImPlot::SetupAxis(ImAxis_Y2, "SOC end [%]", ImPlotAxisFlags_AuxDefault);
                    }

                    ImPlot::SetAxis(ImAxis_Y1);
                    ImPlot::PlotLine("E net [kWh]", xs.data(), energy_net.data(), n, line_spec(pal.phase_brake, 2.0f));
                    ImPlot::PlotScatter("E net [kWh]", xs.data(), energy_net.data(), n, marker_spec(ImPlotMarker_Circle, 4.0f, pal.phase_brake, 1.0f, pal.phase_brake));

                    ImPlot::PlotLine("Regen [kWh]", xs.data(), energy_regen.data(), n, line_spec(pal.phase_accel, 1.8f));

                    if (ui.tracked_soc) {
                        ImPlot::SetAxis(ImAxis_Y2);
                        ImPlot::PlotLine("SOC end [%]", xs.data(), soc_end_pct.data(), n, line_spec(pal.phase_top_speed, 2.2f));
                        ImPlot::PlotScatter("SOC end [%]", xs.data(), soc_end_pct.data(), n, marker_spec(ImPlotMarker_Diamond, 4.0f, pal.phase_top_speed, 1.0f, pal.phase_top_speed));
                    }

                    ImPlot::EndPlot();
                }
            } else {
                if (!ui.tracked_thermal) {
                    ImGui::TextColored(
                        pal.muted_text,
                        "Thermal model disabled in this stint. Enable Tires -> Tire Thermal Model and re-run."
                    );
                } else if (ImPlot::BeginPlot("##StintTireTempPlot", ImVec2(-1.0f, plot_h))) {
                    ImPlot::SetupAxis(ImAxis_X1, "Lap");
                    ImPlot::SetupAxis(ImAxis_Y1, "Temperature [C]");
                    ImPlot::SetupLegend(ImPlotLocation_NorthWest);

                    ImPlot::PlotLine("Front end [C]", xs.data(), temp_f_end.data(), n, line_spec(pal.trace_alpha_f, 2.2f));
                    ImPlot::PlotScatter("Front end [C]", xs.data(), temp_f_end.data(), n, marker_spec(ImPlotMarker_Circle, 4.0f, pal.trace_alpha_f, 1.0f, pal.trace_alpha_f));

                    ImPlot::PlotLine("Rear end [C]", xs.data(), temp_r_end.data(), n, line_spec(pal.trace_alpha_r, 2.2f));
                    ImPlot::PlotScatter("Rear end [C]", xs.data(), temp_r_end.data(), n, marker_spec(ImPlotMarker_Square, 4.0f, pal.trace_alpha_r, 1.0f, pal.trace_alpha_r));

                    ImPlot::PlotLine("Front peak [C]", xs.data(), temp_f_peak.data(), n, line_spec(pal.phase_top_speed, 1.6f));
                    ImPlot::PlotScatter("Front peak [C]", xs.data(), temp_f_peak.data(), n, marker_spec(ImPlotMarker_Diamond, 3.5f, pal.phase_top_speed, 1.0f, pal.phase_top_speed));

                    ImPlot::PlotLine("Rear peak [C]", xs.data(), temp_r_peak.data(), n, line_spec(pal.phase_brake, 1.6f));
                    ImPlot::PlotScatter("Rear peak [C]", xs.data(), temp_r_peak.data(), n, marker_spec(ImPlotMarker_Diamond, 3.5f, pal.phase_brake, 1.0f, pal.phase_brake));

                    ImPlot::EndPlot();
                }
            }
        }

        void draw_stint_table(AppState& state) {
            const StintUiState& ui = state.stint_ui;
            const ImGuiTableFlags flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollX | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingFixedFit;

            if (!ImGui::BeginTable("##StintLapTable", 17, flags, ImVec2(0.0f, -1.0f))) {
                return;
            }

            ImGui::TableSetupScrollFreeze(0, 1);
            ImGui::TableSetupColumn("Lap");
            ImGui::TableSetupColumn("Grip");
            ImGui::TableSetupColumn("Mass [kg]");
            ImGui::TableSetupColumn("Time [s]");
            ImGui::TableSetupColumn("Delta L1 [s]");
            ImGui::TableSetupColumn("Avg [kph]");
            ImGui::TableSetupColumn("|gLat| [G]");
            ImGui::TableSetupColumn("E gross [kWh]");
            ImGui::TableSetupColumn("Regen [kWh]");
            ImGui::TableSetupColumn("E net [kWh]");
            ImGui::TableSetupColumn("Fuel [L]");
            ImGui::TableSetupColumn("SOC end [%]");
            ImGui::TableSetupColumn("SOC min [%]");
            ImGui::TableSetupColumn("Tf end [C]");
            ImGui::TableSetupColumn("Tr end [C]");
            ImGui::TableSetupColumn("Tf pk [C]");
            ImGui::TableSetupColumn("Tr pk [C]");
            ImGui::TableHeadersRow();

            for (const apexbench::StintLapResult& r : ui.result.laps) {
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                mono_text(state.mono_font, "%zu", r.lap_index);
                ImGui::TableSetColumnIndex(1);
                mono_text(state.mono_font, "%.3f", r.grip_multiplier);
                ImGui::TableSetColumnIndex(2);
                mono_text(state.mono_font, "%.2f", r.start_mass_kg);
                ImGui::TableSetColumnIndex(3);
                mono_text(state.mono_font, "%.3f", r.lap_time_s);
                ImGui::TableSetColumnIndex(4);
                mono_text(state.mono_font, "%+.3f", r.delta_to_lap1_s);
                ImGui::TableSetColumnIndex(5);
                mono_text(state.mono_font, "%.2f", r.avg_speed_kph);
                ImGui::TableSetColumnIndex(6);
                mono_text(state.mono_font, "%.2f", r.peak_lat_g);
                ImGui::TableSetColumnIndex(7);
                mono_text(state.mono_font, "%.4f", r.energy_kWh);
                ImGui::TableSetColumnIndex(8);
                mono_text(state.mono_font, "%.4f", r.regen_energy_kWh);
                ImGui::TableSetColumnIndex(9);
                mono_text(state.mono_font, "%.4f", r.net_energy_kWh);
                ImGui::TableSetColumnIndex(10);
                if (ui.is_fuel || r.fuel_used_L > 0.0) {
                    mono_text(state.mono_font, "%.3f", r.fuel_used_L);
                } else {
                    ImGui::TextDisabled("--");
                } 
                ImGui::TableSetColumnIndex(11);
                if (ui.tracked_soc) {
                     mono_text(state.mono_font, "%.1f", r.end_soc * 100.0);
                } else {
                    ImGui::TextDisabled("--");
                }
                ImGui::TableSetColumnIndex(12);
                if (ui.tracked_soc) {
                    mono_text(state.mono_font, "%.1f", r.min_soc * 100.0);
                } else {
                    ImGui::TextDisabled("--");
                }
                ImGui::TableSetColumnIndex(13);
                if (ui.tracked_thermal) {
                    mono_text(state.mono_font, "%.1f", r.end_tire_temp_front_C);
                } else {
                    ImGui::TextDisabled("--");
                } 
                ImGui::TableSetColumnIndex(14);
                if (ui.tracked_thermal) {
                    mono_text(state.mono_font, "%.1f", r.end_tire_temp_rear_C);
                } else {
                    ImGui::TextDisabled("--");
                }
                ImGui::TableSetColumnIndex(15);
                if (ui.tracked_thermal) {
                    mono_text(state.mono_font, "%.1f", r.peak_tire_temp_front_C);
                } else {
                    ImGui::TextDisabled("--");
                }
                ImGui::TableSetColumnIndex(16);
                if (ui.tracked_thermal) {
                    mono_text(state.mono_font, "%.1f", r.peak_tire_temp_rear_C);
                } else {
                    ImGui::TextDisabled("--");
                }
            }

            ImGui::EndTable();
        }   
    }

    void render_stint_window(AppState& state) {
        if (!ImGui::Begin(ui_text().win_stint)) {
            ImGui::End();
            return;
        }

        sync_default_paths(state);
        StintUiState& ui = state.stint_ui;

        const ImGuiTableFlags split_flags = ImGuiTableFlags_Resizable | ImGuiTableFlags_BordersInnerV;
        if (!ImGui::BeginTable("##StintLayout", 2, split_flags)) {
            ImGui::End();
            return;
        }

        ImGui::TableSetupColumn("Controls", ImGuiTableColumnFlags_WidthFixed, 320.0f);
        ImGui::TableSetupColumn("Results", ImGuiTableColumnFlags_WidthStretch);
        ImGui::TableNextRow();

        ImGui::TableSetColumnIndex(0);
        ImGui::TextUnformatted("Sources");
        ImGui::Checkbox("Use Vehicle Editor", &ui.use_editor_vehicle);
        if (!ui.use_editor_vehicle) {
            draw_path_combo("Vehicle", state.vehicle_files, ui.vehicle_path);
        } else if (!state.vehicle_editor_loaded) {
            ImGui::TextColored(ImVec4(0.95f, 0.55f, 0.25f, 1.0f), "Vehicle Editor vacio");
        }

        ImGui::Checkbox("Use Track Editor", &ui.use_editor_track);
        if (!ui.use_editor_track) {
            draw_path_combo("Track", state.track_files, ui.track_path);
        } else if (!state.track_editor_loaded) {
            ImGui::TextColored(ImVec4(0.95f, 0.55f, 0.25f, 1.0f), "Track Editor vacio");
        }

        

        ImGui::Separator();
        ImGui::TextUnformatted("Solver & Stint");
        const char* models[] = { "point_mass", "load_transfer" };
        ImGui::Combo("Model", &ui.model_idx, models, 2);
        ImGui::InputDouble("ds [m]", &ui.target_ds_m, 0.25, 1.0, "%.2f");
        ImGui::InputInt("Laps", &ui.laps);
        ui.laps = std::clamp(ui.laps, 1, 200);

        ImGui::Separator();
        ImGui::TextUnformatted("Degradation");
        ImGui::InputDouble("Grip drop / lap", &ui.grip_drop_per_lap, 0.005, 0.02, "%.4f");
        ImGui::InputDouble("Grip drop / kWh", &ui.grip_drop_per_kWh, 0.005, 0.02, "%.4f");
        ImGui::InputDouble("Min grip scale", &ui.min_grip_scale, 0.05, 0.1, "%.2f");

        ImGui::Separator();
        ImGui::TextUnformatted("Fuel / Battery");
        ImGui::Checkbox("Update fuel mass", &ui.update_fuel_mass);
        ImGui::InputDouble("Init fuel [L]", &ui.initial_fuel_L, 0.5, 2.0, "%.2f");
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("0 = sin limite de tanque");
        }
        ImGui::InputDouble("Min SOC cutoff", &ui.min_soc_cutoff, 0.05, 0.1, "%.2f");
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("[0, 1) — aplica en EV con battery_capacity_kWh > 0");
        }

        ImGui::Spacing();
        if (ImGui::Button("Run Stint", ImVec2(140.0f, 0.0f))) {
            run_stint_from_ui(state);
        }
        ImGui::SameLine();
        if (ImGui::Button("Export CSV", ImVec2(140.0f, 0.0f))) {
            export_stint_from_ui(state);
        }

        if (!ui.status.empty()) {
            ImGui::Spacing();
            const ImVec4 col = ui.status_is_error
                ? state.palette.loss_text
                : state.palette.gain_text;
            ImGui::PushStyleColor(ImGuiCol_Text, col);
            ImGui::TextWrapped("%s", ui.status.c_str());
            ImGui::PopStyleColor();
            if (ui.status_is_error) {
                ImGui::TextColored(col, "Check parameters / sources.");
            }
        }

        ImGui::TableSetColumnIndex(1);
        if (!ui.has_result) {
            ImGui::TextDisabled("Configure the stint and click Run Stint.");
        } else {
            const apexbench::StintResult& res = ui.result;
            mono_text(
                state.mono_font,
                "%s  |  %s  |  Laps: %zu  |  Total: %.3f s (%.1f m)  |  Deg: %+.3f s",
                res.vehicle_name.c_str(),
                res.track_name.c_str(),
                res.completed_laps,
                res.total_time_s,
                res.total_distance_m,
                res.lap_time_degradation_s
            );
            mono_text(
                state.mono_font,
                "E gross: %.4f kWh  |  Regen: %.4f kWh  |  E net: %.4f kWh  |  Final grip: %.3f  |  Final mass: %.2f kg",
                res.total_energy_kWh,
                res.total_regen_kWh,
                res.total_net_energy_kWh,
                res.final_grip_multiplier,
                res.final_mass_kg
            );
            if (ui.tracked_soc) {
                mono_text(
                    state.mono_font,
                    "SOC final: %.2f%%  |  SOC min: %.2f%%%s",
                    res.final_soc * 100.0,
                    res.min_soc * 100.0,
                    res.stopped_low_soc ? "  [STOPPED: LOW SOC]" : ""
                );
            } else if (ui.is_fuel || res.total_fuel_L > 0.0) {
                mono_text(
                    state.mono_font,
                    "Fuel total: %.3f L%s",
                    res.total_fuel_L,
                    res.stopped_out_of_fuel ? "  [STOPPED: OUT OF FUEL]" : ""
                );
            } 

            if (ui.tracked_thermal && !res.laps.empty()) {
                double peak_f_C = res.laps.front().peak_tire_temp_front_C;
                double peak_r_C = res.laps.front().peak_tire_temp_rear_C;
                for (const apexbench::StintLapResult& r : res.laps) {
                    peak_f_C = std::max(peak_f_C, r.peak_tire_temp_front_C);
                    peak_r_C = std::max(peak_r_C, r.peak_tire_temp_rear_C);
                }
                const apexbench::StintLapResult& last = res.laps.back();
                mono_text(
                    state.mono_font,
                    "Tire T final F/R: %.1f / %.1f C  |  Peak F/R: %.1f / %.1f C",
                    last.end_tire_temp_front_C,
                    last.end_tire_temp_rear_C,
                    peak_f_C,
                    peak_r_C
                );
            }

            ImGui::Separator();
            const float avail_h = ImGui::GetContentRegionAvail().y;
            const float plot_h = std::max(180.0f, avail_h * 0.54f);
            draw_stint_plots(state, plot_h);
            ImGui::Spacing();
            draw_stint_table(state);
        } 

        ImGui::EndTable();
        ImGui::End();
    }
}

