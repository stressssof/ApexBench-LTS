#include "panels/panels.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <string>
#include <vector>

#include "imgui.h"
#include "implot.h"

#include "apexbench/drivetrain.hpp"
#include "apexbench/io.hpp"
#include "app_actions.hpp"
#include "file_dialog.hpp"
#include "fixture_guard.hpp"
#include "strings.hpp"
#include "ui_helpers.hpp"


namespace apex {

    namespace {

        constexpr double kPreviewAirDensity = 1.225;
        constexpr double kRpmToRadps = 3.14159265358979323846 / 30.0;

        std::filesystem::path default_vehicles_dir() {
            const std::filesystem::path repo_dir(APEXBENCH_REPO_DIR);
            const std::filesystem::path p = repo_dir / "engine" / "data" / "vehicles";
            std::error_code ec;
            if (std::filesystem::exists(p, ec) && std::filesystem::is_directory(p, ec)) {
                return p;
            }
            return repo_dir;
        }

        apexbench::VehicleConfig make_default_vehicle() {
            apexbench::VehicleConfig v{};
            v.schema_version = "1.0";
            v.name = "Custom FSAE Vehicle";
            v.mass_kg = 280.0;
            v.wheelbase_m = 1.55;
            v.cg_height_m = 0.28;
            v.front_weight_dist = 0.45;
            v.track_front_m = 1.22;
            v.track_rear_m = 1.18;
            v.lltd_front = 0.48;
            v.brake_bias_front = 0.66;
            v.frontal_area_m2 = 1.10;
            v.cl = 1.80;
            v.cd = 1.05;
            v.aero_balance_front = 0.42;
            v.cl_min = 0.0;
            v.cl_min = 0.0;
            v.cd_min = 0.0;
            v.cd_max = 10.0;
            v.aero_balance_front_min = 0.0;
            v.aero_balance_front_max = 1.0;
            v.tire_model = apexbench::TireModelType::LinearLoadSensitive;
            v.mu_lat = 1.45;
            v.mu_long_accel = 1.25;
            v.mu_long_brake = 1.45;
            v.load_sensitivity = 0.00015;
            v.max_power_W = 60000.0;
            v.drivetrain_efficiency = 0.90;
            v.max_speed_mps = 35.0;
            v.rolling_resistance_coeff = 0.015;
            v.drive_layout = apexbench::DriveLayout::Rwd;
            v.powertrain_mode = apexbench::PowertrainMode::ConstantPower;
            v.diff_type = apexbench::DiffType::Locked;
            v.energy_mode = apexbench::EnergyMode::Mechanical;
            return v;
        }

        void seed_torque_curve_defaults(apexbench::VehicleConfig& v) {
            if (v.wheel_radius_m <= 0.0) {
                v.wheel_radius_m = 0.2286;
            }
            if (v.final_drive <= 0.0 || v.final_drive == 1.0) {
                v.final_drive = 7.50;
            }
            if (v.gear_ratios.empty()) {
                v.gear_ratios = {2.58, 1.94, 1.55, 1.31, 1.15};
            }
            if (v.max_rpm <= 0.0) {
                v.idle_rpm = 3000.0;
                v.max_rpm = 12000.0;
                v.shift_rpm = 0.0;
            }
            if (v.torque_curve.size() < 2) {
                v.torque_curve = {
                    {3000.0, 36.0},
                    {5000.0, 46.0},
                    {7000.0, 54.0},
                    {8500.0, 58.0},
                    {10000.0, 56.0},
                    {11000.0, 52.0},
                    {12000.0, 45.0}
                };
            }
        }

        void set_editor_status(AppState& state, const std::string& msg, bool is_error) {
            state.editor_status = msg;
            state.editor_status_is_error = is_error;
        }

        bool load_vehicle_into_editor(AppState& state, const std::filesystem::path& path) {
            try {
                state.editor_vehicle = apexbench::load_vehicle_json(path);
                state.editor_vehicle_path = path;
                state.vehicle_editor_loaded = true;
                state.vehicle_editor_dirty = false;
                set_editor_status(state, "Loaded " + path_to_utf8(path.filename()), false);
                return true;
            } catch (const std::exception& ex) {
                set_editor_status(state, std::string("Load error: ") + ex.what(), true);
                return false;
            }
        }

        bool save_editor_vehicle(AppState& state, bool force_dialog) {
            std::filesystem::path target = state.editor_vehicle_path;
            const bool current_is_protected = is_protected_vehicle_fixture(target);
            if (force_dialog || target.empty() || current_is_protected) {
                const std::string default_name = target.empty()
                    ? "custom_vehicle.json"
                    : (current_is_protected
                        ? make_copy_filename(target, "custom_vehicle.json")
                        : path_to_utf8(target.filename()));
                const auto picked = save_json_dialog("Save vehicle JSON", default_vehicles_dir(), default_name);
                if (!picked.has_value()) {
                    return false;
                }
                target = *picked;
            }

            if (is_protected_vehicle_fixture(target)) {
                set_editor_status(
                    state,
                    "Protected fixture: cannot overwrite " + path_to_utf8(target.filename()) + ". Save under a different filename.",
                    true
                );
                return false;
            }

            try {
                apexbench::VehicleConfig& v = state.editor_vehicle;
                if (v.powertrain_mode == apexbench::PowertrainMode::TorqueCurve) {
                    const apexbench::DrivetrainModel dt = apexbench::build_drivetrain_model(v);
                    v.max_power_W = dt.peak_power_W;
                    if (v.max_speed_mps <= 0.0) {
                        v.max_speed_mps = dt.redline_speed_mps;
                    }
                }
                apexbench::save_vehicle_json(target, v);
                state.editor_vehicle_path = target;
                state.selected_vehicle_path = target;
                state.vehicle_editor_dirty = false;
                refresh_asset_lists(state);
                set_editor_status(state, "Saved " + path_to_utf8(target.filename()), false);
                return true;
            } catch (const std::exception& ex) {
                set_editor_status(state, std::string("Save error: ") + ex.what(), true);
                return false;
            }
        }

        void ensure_editor_initialized(AppState& state) {
            if (state.vehicle_editor_loaded) {
                return;
            }
            if (state.vehicle_files.empty()) {
                refresh_asset_lists(state);
            }
            std::filesystem::path candidate = state.selected_vehicle_path;
            if (candidate.empty() && !state.vehicle_files.empty()) {
                candidate = state.vehicle_files.front();
            }
            if (!candidate.empty() && load_vehicle_into_editor(state, candidate)) {
                return;
            }
            state.editor_vehicle = make_default_vehicle();
            state.editor_vehicle_path.clear();
            state.vehicle_editor_loaded = true;
            state.vehicle_editor_dirty = false;
        }

        bool input_double_clamped(
            const char* label,
            double& value,
            double step,
            double step_fast,
            const char* fmt
        ) {
            return ImGui::InputDouble(label, &value, step, step_fast, fmt);
        }
        
    }

    void render_vehicle_editor_window(AppState& state) {
        const auto& txt = apex::ui_text();
        if (!ImGui::Begin(txt.win_vehicle_editor)) {
            ImGui::End();
            return;
        }

        ensure_editor_initialized(state);
        apexbench::VehicleConfig& v = state.editor_vehicle;
        bool changed = false;

        if (ImGui::Button("Open JSON...")) {
            const auto picked = open_json_dialog("Open vehicle JSON", default_vehicles_dir());
            if (picked.has_value()) {
                load_vehicle_into_editor(state, *picked);
            }
        }
        ImGui::SameLine();
        if (ImGui::Button("Load Solver Selected")) {
            if (!state.selected_vehicle_path.empty()) {
                load_vehicle_into_editor(state, state.selected_vehicle_path);
            } else {
                set_editor_status(state, "No vehicle selected in Solver panel.", true);
            }
        }

        const bool is_protected = is_protected_vehicle_fixture(state.editor_vehicle_path);
        ImGui::SameLine();
        ImGui::BeginDisabled(is_protected);
        if (ImGui::Button("Save")) {
            save_editor_vehicle(state, false);
        }
        if (is_protected && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
            ImGui::SetTooltip("Protected base fixture. Use \"Save As...\" to create a copy.");
        }
        ImGui::EndDisabled();
        ImGui::SameLine();
        if (ImGui::Button("Save As...")) {
            save_editor_vehicle(state, true);
        }
        ImGui::SameLine();
        if (ImGui::Button(is_protected ? "Save Copy & Run" : "Save & Run")) {
            if (is_protected && !state.vehicle_editor_dirty) {
                state.selected_vehicle_path = state.editor_vehicle_path;
                run_solver_from_ui(state);
            } else if (save_editor_vehicle(state, is_protected)) {
                run_solver_from_ui(state);
            }
        }
        if (is_protected && ImGui::IsItemHovered()) {
            ImGui::SetTooltip(
                state.vehicle_editor_dirty
                    ? "Opens Save As before running so the base fixture stays untouched."
                    : "Runs the solver with this fixture without rewriting the file."
            );
        }

        const std::string file_label = state.editor_vehicle_path.empty()
            ? "(unsaved new vehicle)"
            : path_to_utf8(state.editor_vehicle_path.filename());
        ImGui::SameLine(0.0f, 14.0f);
        ImGui::TextColored(
            state.vehicle_editor_dirty ? state.palette.loss_text : state.palette.muted_text,
            "%s%s",
            file_label.c_str(),
            state.vehicle_editor_dirty ? " *" : ""
        );
        if (is_protected) {
            ImGui::SameLine(0.0f, 8.0f);
            ImGui::TextColored(state.palette.loss_text, "[FIXTURE]");
        }
    

        ImGui::SameLine(0.0f, 14.0f);
        ImGui::TextColored(state.vehicle_editor_dirty ? state.palette.loss_text : state.palette.muted_text, "%s%s", file_label.c_str(), state.vehicle_editor_dirty ? " *" : "");

        if (!state.editor_status.empty()) {
            ImGui::TextColored(state.editor_status_is_error ? state.palette.loss_text : state.palette.gain_text, "%s", state.editor_status.c_str());
        }

        ImGui::Separator();

        if (ImGui::BeginTable("ve_split", 2, ImGuiTableFlags_Resizable | ImGuiTableFlags_BordersInnerV)) {
            ImGui::TableSetupColumn("Params", ImGuiTableColumnFlags_WidthStretch, 0.46f);
            ImGui::TableSetupColumn("Curves", ImGuiTableColumnFlags_WidthStretch, 0.54f);
            ImGui::TableNextRow();

            ImGui::TableSetColumnIndex(0);
            if (ImGui::BeginChild("ve_params_scroll", ImVec2(0.0f, 0.0f), false)) {
                if (ImGui::CollapsingHeader("Identity & Chassis", ImGuiTreeNodeFlags_DefaultOpen)) {
                    char name_buf[128]{};
                    std::snprintf(name_buf, sizeof(name_buf), "%s", v.name.c_str());
                    if (ImGui::InputText("Name", name_buf, sizeof(name_buf))) {
                        v.name = name_buf;
                        changed = true;
                    }
                    changed |= input_double_clamped("Mass [kg]", v.mass_kg, 1.0, 10.0, "%.2f");
                    changed |= input_double_clamped("Wheelbase [m]", v.wheelbase_m, 0.01, 0.1, "%.3f");
                    changed |= input_double_clamped("CG height [m]", v.cg_height_m, 0.01, 0.05, "%.3f");
                    changed |= input_double_clamped("Front weight dist", v.front_weight_dist, 0.01, 0.05, "%.3f");
                    changed |= input_double_clamped("Track front [m]", v.track_front_m, 0.01, 0.05, "%.3f");
                    changed |= input_double_clamped("Track rear [m]", v.track_rear_m, 0.01, 0.05, "%.3f");
                    changed |= input_double_clamped("LLTD front", v.lltd_front, 0.01, 0.05, "%.3f");
                    changed |= input_double_clamped("Brake bias front", v.brake_bias_front, 0.01, 0.05, "%.3f");
                }

                if (ImGui::CollapsingHeader("Aerodynamics", ImGuiTreeNodeFlags_DefaultOpen)) {
                    changed |= input_double_clamped("Frontal area [m^2]", v.frontal_area_m2, 0.05, 0.2, "%.3f");
                    changed |= input_double_clamped("CL (downforce)", v.cl, 0.05, 0.25, "%.3f");
                    changed |= input_double_clamped("CD (drag)", v.cd, 0.02, 0.1, "%.3f");
                    changed |= input_double_clamped("Aero balance front", v.aero_balance_front, 0.01, 0.05, "%.3f");
                }

                if (ImGui::CollapsingHeader("Tires", ImGuiTreeNodeFlags_DefaultOpen)) {
                    static const char* kTireModels[] = {
                        "Linear Load-Sensitive",
                        "Pacejka Combined",
                        "Simple G (const mu * Fz)"
                    };
                    int tire_idx = 0;
                    if (v.tire_model == apexbench::TireModelType::PacejkaCombined) {
                        tire_idx = 1;
                    } else if (v.tire_model == apexbench::TireModelType::SimpleG) {
                        tire_idx = 2;
                    }
                    if (ImGui::Combo("Tire model", &tire_idx, kTireModels, 3)) {
                        if (tire_idx == 0) v.tire_model = apexbench::TireModelType::LinearLoadSensitive;
                        else if (tire_idx == 1) v.tire_model = apexbench::TireModelType::PacejkaCombined;
                        else v.tire_model = apexbench::TireModelType::SimpleG;
                        changed = true;
                    }
                    changed |= input_double_clamped("mu lat", v.mu_lat, 0.05, 0.1, "%.3f");
                    changed |= input_double_clamped("mu long accel", v.mu_long_accel, 0.05, 0.1, "%.3f");
                    changed |= input_double_clamped("mu long brake", v.mu_long_brake, 0.05, 0.1, "%.3f");

                    const bool is_simple = (v.tire_model == apexbench::TireModelType::SimpleG);
                    ImGui::BeginDisabled(is_simple);
                    changed |= input_double_clamped("Load sensitivity [1/N]", v.load_sensitivity, 0.00001, 0.0001, "%.6f");
                    ImGui::EndDisabled();
                    if (is_simple) {
                        ImGui::TextColored(state.palette.muted_text, "Simple G keeps constant mu and retains downforce + Fz transfer.");
                    } else if (v.tire_model == apexbench::TireModelType::PacejkaCombined) {
                        ImGui::TextColored(state.palette.muted_text, "Per-axle Pacejka B/C/E values are preserved on save.");
                    }
                }

                if (ImGui::CollapsingHeader("Powertrain & Drivetrain", ImGuiTreeNodeFlags_DefaultOpen)) {
                    static const char* kPtModes[] = {"Constant Power", "Torque Curve"};
                    int pt_idx = (v.powertrain_mode == apexbench::PowertrainMode::TorqueCurve) ? 1 : 0;
                    if (ImGui::Combo("Mode", &pt_idx, kPtModes, 2)) {
                        v.powertrain_mode = (pt_idx == 1)
                            ? apexbench::PowertrainMode::TorqueCurve
                            : apexbench::PowertrainMode::ConstantPower;
                        if (v.powertrain_mode == apexbench::PowertrainMode::TorqueCurve) {
                            seed_torque_curve_defaults(v);
                        }
                        changed = true;
                    }

                    static const char* kLayouts[] = {"RWD", "FWD", "AWD"};
                    int lay_idx = 0;
                    if (v.drive_layout == apexbench::DriveLayout::Fwd) lay_idx = 1;
                    else if (v.drive_layout == apexbench::DriveLayout::Awd) lay_idx = 2;
                    if (ImGui::Combo("Drive layout", &lay_idx, kLayouts, 3)) {
                        v.drive_layout = (lay_idx == 1) ? apexbench::DriveLayout::Fwd
                            : (lay_idx == 2) ? apexbench::DriveLayout::Awd
                            : apexbench::DriveLayout::Rwd;
                        changed = true;
                    }

                    changed |= input_double_clamped("Drivetrain eff.", v.drivetrain_efficiency, 0.01, 0.05, "%.3f");
                    changed |= input_double_clamped("Rolling resist. Crr", v.rolling_resistance_coeff, 0.001, 0.005, "%.4f");
                    changed |= input_double_clamped("Speed cap [m/s]", v.max_speed_mps, 0.5, 2.0, "%.2f");

                    if (v.powertrain_mode == apexbench::PowertrainMode::ConstantPower) {
                        double power_kW = v.max_power_W / 1000.0;
                        if (input_double_clamped("Max power [kW]", power_kW, 1.0, 10.0, "%.2f")) {
                            v.max_power_W = power_kW * 1000.0;
                            changed = true;
                        }
                        changed |= input_double_clamped("Wheel radius [m]", v.wheel_radius_m, 0.005, 0.02, "%.4f");
                    } else {
                        changed |= input_double_clamped("Wheel radius [m]", v.wheel_radius_m, 0.005, 0.02, "%.4f");
                        changed |= input_double_clamped("Final drive", v.final_drive, 0.05, 0.25, "%.3f");
                        changed |= input_double_clamped("Idle RPM", v.idle_rpm, 100.0, 500.0, "%.0f");
                        changed |= input_double_clamped("Max RPM", v.max_rpm, 100.0, 500.0, "%.0f");
                        changed |= input_double_clamped("Shift RPM (0=opt)", v.shift_rpm, 100.0, 500.0, "%.0f");

                        ImGui::Spacing();
                        ImGui::TextColored(state.palette.muted_text, "Gear ratios");
                        if (ImGui::BeginTable("ve_gears", 3, ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_SizingStretchProp)) {
                            ImGui::TableSetupColumn("Gear", ImGuiTableColumnFlags_WidthFixed, 44.0f);
                            ImGui::TableSetupColumn("Ratio");
                            ImGui::TableSetupColumn("Top [km/h]", ImGuiTableColumnFlags_WidthFixed, 88.0f);
                            ImGui::TableHeadersRow();
                            int remove_gear = -1;
                            for (std::size_t i = 0; i < v.gear_ratios.size(); ++i) {
                                ImGui::PushID(static_cast<int>(i) + 1000);
                                ImGui::TableNextRow();
                                ImGui::TableSetColumnIndex(0);
                                ImGui::Text("G%zu", i + 1);
                                ImGui::TableSetColumnIndex(1);
                                ImGui::SetNextItemWidth(-1.0f);
                                changed |= ImGui::InputDouble("##gr", &v.gear_ratios[i], 0.05, 0.2, "%.3f");
                                ImGui::TableSetColumnIndex(2);
                                const double top_kph = (v.gear_ratios[i] > 0.0 && v.final_drive > 0.0 && v.wheel_radius_m > 0.0)
                                    ? apexbench::rpm_to_speed_mps(v.max_rpm, v.gear_ratios[i], v.final_drive, v.wheel_radius_m) * 3.6
                                    : 0.0;
                                mono_text(state.mono_font, "%.1f", top_kph);
                                if (v.gear_ratios.size() > 1) {
                                    ImGui::SameLine();
                                    if (ImGui::SmallButton("x")) {
                                        remove_gear = static_cast<int>(i);
                                    }
                                }
                                ImGui::PopID();
                            }
                            ImGui::EndTable();
                            if (remove_gear >= 0) {
                                v.gear_ratios.erase(v.gear_ratios.begin() + remove_gear);
                                changed = true;
                            }
                        }
                        if (ImGui::SmallButton("+ Add gear")) {
                            const double next_ratio = v.gear_ratios.empty()
                                ? 2.0
                                : std::max(0.5, v.gear_ratios.back() * 0.85);
                            v.gear_ratios.push_back(next_ratio);
                            changed = true;
                        }

                        ImGui::Spacing();
                        ImGui::TextColored(state.palette.muted_text, "Torque curve T(RPM)");
                        if (ImGui::BeginTable("ve_tc", 3, ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_SizingStretchProp)) {
                            ImGui::TableSetupColumn("RPM");
                            ImGui::TableSetupColumn("Torque [Nm]");
                            ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, 28.0f);
                            ImGui::TableHeadersRow();
                            int remove_tp = -1;
                            for (std::size_t i = 0; i < v.torque_curve.size(); ++i) {
                                ImGui::PushID(static_cast<int>(i) + 2000);
                                ImGui::TableNextRow();
                                ImGui::TableSetColumnIndex(0);
                                ImGui::SetNextItemWidth(-1.0f);
                                changed |= ImGui::InputDouble("##rpm", &v.torque_curve[i].rpm, 100.0, 500.0, "%.0f");
                                ImGui::TableSetColumnIndex(1);
                                ImGui::SetNextItemWidth(-1.0f);
                                changed |= ImGui::InputDouble("##tq", &v.torque_curve[i].torque_Nm, 1.0, 5.0, "%.2f");
                                ImGui::TableSetColumnIndex(2);
                                if (v.torque_curve.size() > 2 && ImGui::SmallButton("x")) {
                                    remove_tp = static_cast<int>(i);
                                }
                                ImGui::PopID();
                            }
                            ImGui::EndTable();
                            if (remove_tp >= 0) {
                                v.torque_curve.erase(v.torque_curve.begin() + remove_tp);
                                changed = true;
                            }
                        }
                        if (ImGui::SmallButton("+ Add point")) {
                            const double next_rpm = v.torque_curve.empty()
                                ? 3000.0
                                : v.torque_curve.back().rpm + 1000.0;
                            const double next_tq = v.torque_curve.empty()
                                ? 40.0
                                : v.torque_curve.back().torque_Nm;
                            v.torque_curve.push_back({next_rpm, next_tq});
                            changed = true;
                        }
                        ImGui::SameLine();
                        if (ImGui::SmallButton("Sort by RPM")) {
                            std::sort(
                                v.torque_curve.begin(),
                                v.torque_curve.end(),
                                [](const apexbench::TorquePoint& a, const apexbench::TorquePoint& b) {
                                    return a.rpm < b.rpm;
                                }
                            );
                            changed = true;
                        }
                    }
                }

                if (ImGui::CollapsingHeader("Differential & Energy", ImGuiTreeNodeFlags_DefaultOpen)) {
                    static const char* kDiffs[] = {"Locked", "Open", "LSD"};
                    int diff_idx = 0;
                    if (v.diff_type == apexbench::DiffType::Open) diff_idx = 1;
                    else if (v.diff_type == apexbench::DiffType::Lsd) diff_idx = 2;
                    if (ImGui::Combo("Differential", &diff_idx, kDiffs, 3)) {
                        v.diff_type = (diff_idx == 1) ? apexbench::DiffType::Open
                            : (diff_idx == 2) ? apexbench::DiffType::Lsd
                            : apexbench::DiffType::Locked;
                        changed = true;
                    }
                    if (v.diff_type == apexbench::DiffType::Lsd) {
                        changed |= input_double_clamped("Torque bias ratio", v.diff_torque_bias_ratio, 0.1, 0.5, "%.2f");
                        changed |= input_double_clamped("Preload [Nm]", v.diff_preload_Nm, 1.0, 5.0, "%.1f");
                    }

                    static const char* kEnergy[] = {"Mechanical", "Electric", "Fuel"};
                    int en_idx = 0;
                    if (v.energy_mode == apexbench::EnergyMode::Electric) en_idx = 1;
                    else if (v.energy_mode == apexbench::EnergyMode::Fuel) en_idx = 2;
                    if (ImGui::Combo("Energy mode", &en_idx, kEnergy, 3)) {
                        v.energy_mode = (en_idx == 1) ? apexbench::EnergyMode::Electric
                            : (en_idx == 2) ? apexbench::EnergyMode::Fuel
                            : apexbench::EnergyMode::Mechanical;
                        changed = true;
                    }
                    if (v.energy_mode == apexbench::EnergyMode::Electric) {
                        changed |= input_double_clamped("Motor eff.", v.motor_efficiency, 0.01, 0.05, "%.3f");
                    } else if (v.energy_mode == apexbench::EnergyMode::Fuel) {
                        changed |= input_double_clamped("BSFC [g/kWh]", v.bsfc_g_per_kWh, 5.0, 20.0, "%.1f");
                        changed |= input_double_clamped("Fuel density [kg/L]", v.fuel_density_kg_per_L, 0.005, 0.02, "%.3f");
                    }
                }
            }
            ImGui::EndChild();

            ImGui::TableSetColumnIndex(1);
            if (ImGui::BeginChild("ve_plots_scroll", ImVec2(0.0f, 0.0f), false)) {
                bool dt_valid = false;
                apexbench::DrivetrainModel dt{};
                std::string val_error;
                try {
                    if (v.drivetrain_efficiency <= 0.0 || v.drivetrain_efficiency > 1.0) {
                        throw std::runtime_error("drivetrain_efficiency must be in (0, 1].");
                    }
                    dt = apexbench::build_drivetrain_model(v);
                    dt_valid = true;
                } catch (const std::exception& ex) {
                    val_error = ex.what();
                }

                if (!dt_valid) {
                    ImGui::TextColored(state.palette.loss_text, "Validation error:");
                    ImGui::TextWrapped("%s", val_error.c_str());
                } else {
                    const double speed_cap_mps = (v.powertrain_mode == apexbench::PowertrainMode::TorqueCurve)
                        ? std::min(v.max_speed_mps, dt.redline_speed_mps)
                        : v.max_speed_mps;
                    
                    if (v.powertrain_mode == apexbench::PowertrainMode::TorqueCurve) {
                        mono_text(
                            state.mono_font,
                            "Peak T: %.1f Nm @ %.0f RPM  |  Peak P: %.2f kW @ %.0f RPM  |  Redline: %.1f km/h",
                            dt.peak_torque_Nm,
                            dt.peak_torque_rpm,
                            dt.peak_power_W / 1000.0,
                            dt.peak_power_rpm,
                            dt.redline_speed_mps * 3.6
                        );
                        if (ImGui::SmallButton("Match speed cap to redline")) {
                            v.max_speed_mps = dt.redline_speed_mps;
                            changed = true;
                        }
                    } else {
                        mono_text(
                            state.mono_font,
                            "Engine P: %.2f kW  |  Wheel P: %.2f kW  |  Speed cap: %.1f km/h",
                            v.max_power_W / 1000.0,
                            dt.constant_wheel_power_W / 1000.0,
                            speed_cap_mps * 3.6
                        );
                    }

                    constexpr int kSamples = 120;
                    if (v.powertrain_mode == apexbench::PowertrainMode::TorqueCurve) {
                        std::vector<double> rpms(kSamples);
                        std::vector<double> torques(kSamples);
                        std::vector<double> powers_kW(kSamples);
                        const double r_span = std::max(1.0, dt.max_rpm - dt.idle_rpm);
                        for (int i = 0; i < kSamples; ++i) {
                            const double rpm = dt.idle_rpm + r_span * (static_cast<double>(i) / (kSamples - 1));
                            const double tq = apexbench::interpolate_torque_Nm(dt.torque_curve, rpm);
                            rpms[static_cast<std::size_t>(i)] = rpm;
                            torques[static_cast<std::size_t>(i)] = tq;
                            powers_kW[static_cast<std::size_t>(i)] = (tq * rpm * kRpmToRadps) / 1000.0;
                        }

                        if (ImPlot::BeginPlot("Engine torque curve##ve_torque", ImVec2(-1.0f, 185.0f))) {
                            ImPlot::SetupAxes("RPM", "Torque [Nm]");
                            ImPlot::PlotLine(
                                "T(RPM)",
                                rpms.data(),
                                torques.data(),
                                kSamples,
                                line_spec(state.palette.trace_primary, 2.2f)
                            );
                            ImPlot::EndPlot();
                        }

                         if (ImPlot::BeginPlot("Engine power curve##ve_power", ImVec2(-1.0f, 185.0f))) {
                            ImPlot::SetupAxes("RPM", "Power [kW]");
                            ImPlot::PlotLine(
                                "P(RPM)",
                                rpms.data(),
                                powers_kW.data(),
                                kSamples,
                                line_spec(state.palette.trace_long, 2.2f)
                            );
                            ImPlot::EndPlot();
                         }
                    }

                    const double v_max_plot = std::max(10.0, speed_cap_mps * 1.05);
                    const double v_min_plot = (v.powertrain_mode == apexbench::PowertrainMode::TorqueCurve) ? 0.5 : 3.0;
                    std::vector<double> speeds_kph(kSamples);
                    std::vector<double> f_env(kSamples);
                    std::vector<double> f_resist(kSamples);
                    for (int i = 0; i < kSamples; ++i) {
                        const double spd = v_min_plot + (v_max_plot - v_min_plot) * (static_cast<double>(i) / (kSamples - 1));
                        speeds_kph[static_cast<std::size_t>(i)] = spd * 3.6;
                        f_env[static_cast<std::size_t>(i)] = apexbench::evaluate_drivetrain(dt, spd).wheel_force_N;
                        const double q = 0.5 * kPreviewAirDensity * v.frontal_area_m2 * spd * spd;
                        const double df = q * v.cl;
                        const double drag = q * v.cd;
                        f_resist[static_cast<std::size_t>(i)] = drag + v.rolling_resistance_coeff * (v.mass_kg * apexbench::kGravityMps2 + df);
                    }

                    const std::array<ImVec4, 8> gear_colors = {
                        state.palette.trace_fz_fl,
                        state.palette.trace_fz_fr,
                        state.palette.trace_fz_rl,
                        state.palette.trace_fz_rr,
                        state.palette.trace_alpha_f,
                        state.palette.trace_alpha_r,
                        state.palette.trace_lat,
                        state.palette.trace_df
                    };

                    if (ImPlot::BeginPlot("Tractive force vs resistance##ve_force", ImVec2(-1.0f, 240.0f))) {
                        ImPlot::SetupAxes("Speed [km/h]", "Force [N]");
                        ImPlot::SetupLegend(ImPlotLocation_NorthEast);
                        if (v.powertrain_mode == apexbench::PowertrainMode::TorqueCurve) {
                            for (std::size_t g = 0; g < dt.gear_ratios.size(); ++g) {
                                std::vector<double> g_spd;
                                std::vector<double> g_frc;
                                g_spd.reserve(kSamples);
                                g_frc.reserve(kSamples);
                                for (int i = 0; i < kSamples; ++i) {
                                    const double spd = speeds_kph[static_cast<std::size_t>(i)] / 3.6;
                                    const double f = apexbench::drivetrain_force_in_gear_N(dt, g, spd);
                                    if (f > 0.0) {
                                        g_spd.push_back(speeds_kph[static_cast<std::size_t>(i)]);
                                        g_frc.push_back(f);
                                    }
                                }
                                if (!g_spd.empty()) {
                                    char lbl[16]{};
                                    std::snprintf(lbl, sizeof(lbl), "G%zu", g + 1);
                                    ImPlot::PlotLine(
                                        lbl,
                                        g_spd.data(),
                                        g_frc.data(),
                                        static_cast<int>(g_spd.size()),
                                        line_spec(gear_colors[g % gear_colors.size()], 1.4f)
                                    );
                                }
                            }
                        }
                        ImPlot::PlotLine(
                            "Optimal envelope",
                            speeds_kph.data(),
                            f_env.data(),
                            kSamples,
                            line_spec(state.palette.trace_primary, 2.3f)
                        );
                        ImPlot::PlotLine(
                            "Drag + Crr",
                            speeds_kph.data(),
                            f_resist.data(),
                            kSamples,
                            line_spec(state.palette.trace_drag, 2.0f)
                        );
                        ImPlot::EndPlot();
                    }
                }
            }
            ImGui::EndChild();

            ImGui::EndTable();
        }

        if (changed) {
            state.vehicle_editor_dirty = true;
        }

        ImGui::End();
    }
}
