#include "panels/panels.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <vector>

#include "imgui.h"
#include "implot.h"

#include "apexbench/drivetrain.hpp"
#include "apexbench/io.hpp"
#include "apexbench/solver.hpp"
#include "apexbench/tire_model.hpp"
#include "app_actions.hpp"
#include "file_dialog.hpp"
#include "fixture_guard.hpp"
#include "strings.hpp"
#include "ui_helpers.hpp"




namespace apex {

    namespace {

        constexpr double kPreviewAirDensity = 1.225;
        constexpr double kPi = 3.14159265358979323846;
        constexpr double kRpmToRadps = kPi / 30.0;
        constexpr double kDegToRad = kPi / 180.0;
        constexpr double kRadToDeg = 180.0 / kPi;

        std::filesystem::path default_vehicles_dir() {
            const std::filesystem::path repo_dir(APEXBENCH_REPO_DIR);
            const std::filesystem::path p = repo_dir / "engine" / "data" / "vehicles";
            std::error_code ec;
            if (std::filesystem::exists(p, ec) && std::filesystem::is_directory(p, ec)) {
                return p;
            }
            return repo_dir;
        }

        double static_corner_load_N(const apexbench::VehicleConfig& v, bool front) {
            if (v.mass_kg <= 0.0) {
                return 686.0;
            }
            const double dist = front ? v.front_weight_dist : (1.0 - v.front_weight_dist);
            return std::max(100.0, 0.5 * v.mass_kg * apexbench::kGravityMps2 * std::clamp(dist, 0.1, 0.9));
        }

        void reset_pacejka_bce(apexbench::PacejkaAxleConfig& axle) {
            axle.B_lat = 13.5;
            axle.C_lat = 1.30;
            axle.E_lat = -0.50;
            axle.B_long = 11.0;
            axle.C_long = 1.65;
            axle.E_long = -0.20;
        }

        void copy_global_to_pacejka_axle(
            apexbench::PacejkaAxleConfig& axle,
            const apexbench::VehicleConfig& v,
            bool front
        ) {
            axle.mu_lat = v.mu_lat;
            axle.mu_long_accel = v.mu_long_accel;
            axle.mu_long_brake = v.mu_long_brake;
            axle.load_sensitivity = v.load_sensitivity;
            axle.reference_load_N = static_corner_load_N(v, front);
            if (axle.B_lat <= 0.0 || axle.C_lat <= 0.0 || axle.B_long <= 0.0 || axle.C_long <= 0.0) {
                reset_pacejka_bce(axle);
            }
        }

        void copy_global_to_pacejka_axles(apexbench::VehicleConfig& v) {
            copy_global_to_pacejka_axle(v.pacejka_front, v, true);
            copy_global_to_pacejka_axle(v.pacejka_rear, v, false);
        }

        void zero_aero_derivatives(apexbench::VehicleConfig& v) {
            v.dcl_dh_front_1pm = 0.0;
            v.dcl_dh_rear_1pm = 0.0;
            v.dcl_dpitch_1pdeg = 0.0;
            v.dcd_dh_front_1pm = 0.0;
            v.dcd_dh_rear_1pm = 0.0;
            v.dcd_dpitch_1pdeg = 0.0;
            v.dbal_dh_front_1pm = 0.0;
            v.dbal_dh_rear_1pm = 0.0;
            v.dbal_dpitch_1pdeg = 0.0;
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
            v.cl_max = 10.0;
            v.cd_min = 0.0;
            v.cd_max = 10.0;
            v.aero_balance_front_min = 0.0;
            v.aero_balance_front_max = 1.0;
            v.tire_model = apexbench::TireModelType::LinearLoadSensitive;
            v.mu_lat = 1.45;
            v.mu_long_accel = 1.25;
            v.mu_long_brake = 1.45;
            v.load_sensitivity = 0.00015;
            copy_global_to_pacejka_axles(v);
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
                if (v.cl_min > v.cl_max) {
                    throw std::runtime_error("cl_min must be <= cl_max.");
                }
                if (v.cd_min > v.cd_max) {
                    throw std::runtime_error("cd_min must be <= cd_max.");   
                }
                if (v.aero_balance_front_min < 0.0 || v.aero_balance_front_max > 1.0 || v.aero_balance_front_min > v.aero_balance_front_max) {
                    throw std::runtime_error("aero_balance_front clamps must satisfy 0 <= min <= max <= 1.");
                }
                if (v.min_ride_height_m < 0.0) {
                    throw std::runtime_error("min_ride_height_m must be >= 0.");
                }
                if (v.tire_model == apexbench::TireModelType::PacejkaCombined) {
                    apexbench::validate_pacejka_axle_config(v.pacejka_front, "pacejka_front");
                    apexbench::validate_pacejka_axle_config(v.pacejka_rear, "pacejka_rear");
                }
                const apexbench::TireThermalConfig& th = v.tire_thermal;
                if (!std::isfinite(th.ambient_temp_C) || !std::isfinite(th.initial_temp_front_C) || !std::isfinite(th.initial_temp_rear_C) || !std::isfinite(th.optimal_temp_C) || !std::isfinite(th.temp_window_C) || !std::isfinite(th.min_grip_factor) || !std::isfinite(th.thermal_capacity_J_per_C) || !std::isfinite(th.cooling_base_W_per_C) || !std::isfinite(th.cooling_speed_W_per_C_mps) || !std::isfinite(th.heating_coeff)) {
                    throw std::runtime_error("tire_thermal parameters must be finite.");
                }
                if (th.temp_window_C <= 0.0) {
                    throw std::runtime_error("tire_thermal.temp_window_C must be > 0.");
                }
                if (th.min_grip_factor <= 0.0 || th.min_grip_factor > 1.0) {
                    throw std::runtime_error("tire_thermal.min_grip_factor must be in (0, 1].");
                }
                if (th.thermal_capacity_J_per_C <= 0.0) {
                    throw std::runtime_error("tire_thermal.thermal_capacity_J_per_C must be > 0.");
                }
                if (th.cooling_base_W_per_C < 0.0 || th.cooling_speed_W_per_C_mps < 0.0 || th.heating_coeff < 0.0) {
                    throw std::runtime_error("tire_thermal cooling and heating parameters must be >= 0.");
                }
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

        bool input_mm_from_m(const char* label, double& value_m, double step_mm, double step_fast_mm) {
            double value_mm = value_m * 1000.0;
            if (ImGui::InputDouble(label, &value_mm, step_mm, step_fast_mm, "%.2f")) {
                value_m = value_mm * 0.001;
                return true;
            }
            return false;
        }

        bool edit_pacejka_axle(
            const char* header_label,
            const char* id_prefix,
            apexbench::PacejkaAxleConfig& axle,
            double fallback_fz_ref_N,
            const AppState& state
        ) {
            bool changed = false;
            ImGui::PushID(id_prefix);
            if (ImGui::TreeNodeEx(header_label, ImGuiTreeNodeFlags_DefaultOpen)) {
                changed |= input_double_clamped("mu lat", axle.mu_lat, 0.05, 0.1, "%.3f");
                changed |= input_double_clamped("mu long accel", axle.mu_long_accel, 0.05, 0.1, "%.3f");
                changed |= input_double_clamped("mu long brake", axle.mu_long_brake, 0.05, 0.1, "%.3f");
                changed |= input_double_clamped("Load sensitivity [1/N]", axle.load_sensitivity, 0.00001, 0.0001, "%.6f");
                changed |= input_double_clamped("Ref load Fz0 [N]", axle.reference_load_N, 25.0, 100.0, "%.1f");

                ImGui::SeparatorText("Lateral Magic Formula");
                changed |= input_double_clamped("B lat (stiffness)", axle.B_lat, 0.25, 1.0, "%.3f");
                changed |= input_double_clamped("C lat (shape)", axle.C_lat, 0.05, 0.1, "%.3f");
                changed |= input_double_clamped("E lat (curvature)", axle.E_lat, 0.05, 0.2, "%.3f");

                ImGui::SeparatorText("Longitudinal Magic Formula");
                changed |= input_double_clamped("B long (stiffness)", axle.B_long, 0.25, 1.0, "%.3f");
                changed |= input_double_clamped("C long (shape)", axle.C_long, 0.05, 0.1, "%.3f");
                changed |= input_double_clamped("E long (curvature)", axle.E_long, 0.05, 0.2, "%.3f");

                if (ImGui::SmallButton("Reset B/C/E defaults")) {
                    reset_pacejka_bce(axle);
                    changed = true;
                }

                try {
                    const apexbench::PacejkaAxleModel m = apexbench::build_pacejka_axle_model(axle, fallback_fz_ref_N);
                    mono_text(
                        state.mono_font,
                        "Peak slip: alpha=%.2f deg | kappa=%.3f",
                        m.alpha_peak_rad * kRadToDeg,
                        m.kappa_peak
                    );
                } catch (const std::exception& ex) {
                    ImGui::TextColored(state.palette.loss_text, "Invalid: %s", ex.what());
                }

                ImGui::TreePop();
            }
            ImGui::PopID();
            return changed;
        }

        void render_powertrain_preview_tab(
            AppState& state,
            apexbench::VehicleConfig& v,
            bool& changed
        ) {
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
                return;
            }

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

        bool edit_tire_thermal(apexbench::TireThermalConfig& th, const AppState& state) {
            bool changed = false;
            ImGui::Separator();
            ImGui::PushID("tire_thermal");
            ImGui::TextUnformatted("Tire Thermal Model (per-axle)");
            changed |= ImGui::Checkbox("Enable thermal model", &th.enabled);
            if (!th.enabled) {
                ImGui::TextColored(
                    state.palette.muted_text,
                    "Disabled: thermal grip multiplier stays at 1.000."
                );
            }

            ImGui::BeginDisabled(!th.enabled);
            if (input_double_clamped("Ambient temp [C]", th.ambient_temp_C, 1.0, 5.0, "%.1f")) {
                th.ambient_temp_C = std::clamp(th.ambient_temp_C, -50.0, 150.0);
                changed = true;
            }
            if (input_double_clamped("Initial front temp [C]", th.initial_temp_front_C, 1.0, 5.0, "%.1f")) {
                th.initial_temp_front_C = std::clamp(th.initial_temp_front_C, -50.0, 300.0);
                changed = true;
            }
            if (input_double_clamped("Initial rear temp [C]", th.initial_temp_rear_C, 1.0, 5.0, "%.1f")) {
                th.initial_temp_rear_C = std::clamp(th.initial_temp_rear_C, -50.0, 300.0);
                changed = true;
            }
            if (ImGui::SmallButton("Copy ambient -> initial temps")) {
                th.initial_temp_front_C = th.ambient_temp_C;
                th.initial_temp_rear_C = th.ambient_temp_C;
                changed = true;
            }
            ImGui::SameLine();
            if (ImGui::SmallButton("Reset thermal defaults")) {
                const bool was_enabled = th.enabled;
                th = apexbench::TireThermalConfig{};
                th.enabled = was_enabled;
                changed = true;
            }

            if (input_double_clamped("Optimal temp [C]", th.optimal_temp_C, 1.0, 5.0, "%.1f")) {
                th.optimal_temp_C = std::clamp(th.optimal_temp_C, -20.0, 250.0);
                changed = true;
            }
            if (input_double_clamped("Temp half-window [C]", th.temp_window_C, 1.0, 5.0, "%.1f")) {
                th.temp_window_C = std::max(0.1, th.temp_window_C);
                changed = true;
            }
            if (input_double_clamped("Min grip factor [-]", th.min_grip_factor, 0.01, 0.05, "%.3f")) {
                th.min_grip_factor = std::clamp(th.min_grip_factor, 0.05, 1.0);
                changed = true;
            }
            if (input_double_clamped("Thermal capacity [J/C]", th.thermal_capacity_J_per_C, 50.0, 200.0, "%.1f")) {
                th.thermal_capacity_J_per_C = std::max(1.0, th.thermal_capacity_J_per_C);
                changed = true;
            }
            if (input_double_clamped("Cooling base [W/C]", th.cooling_base_W_per_C, 0.5, 2.0, "%.2f")) {
                th.cooling_base_W_per_C = std::max(0.0, th.cooling_base_W_per_C);
                changed = true;
            }
            if (input_double_clamped("Cooling speed coeff [W/(C*m/s)]", th.cooling_speed_W_per_C_mps, 0.05, 0.2, "%.3f")) {
                th.cooling_speed_W_per_C_mps = std::max(0.0, th.cooling_speed_W_per_C_mps);
                changed = true;
            }
            if (input_double_clamped("Heating coeff [-]", th.heating_coeff, 0.005, 0.02, "%.4f")) {
                th.heating_coeff = std::max(0.0, th.heating_coeff);
                changed = true;
            }
            ImGui::EndDisabled();
            ImGui::PopID();
            return changed;
        }

        void render_tire_thermal_preview(const AppState& state, const apexbench::VehicleConfig& v) {
            const apexbench::TireThermalConfig& th = v.tire_thermal;
            ImGui::Separator();
            ImGui::TextUnformatted("Thermal Grip Window (Live)");
            if (!th.enabled) {
                ImGui::TextColored(
                    state.palette.muted_text,
                    "Thermal model disabled. Enable it under Tires -> Tire Thermal Model to preview the grip factor curve."
                );
                return;
            }
            if (th.temp_window_C <= 0.0 || th.min_grip_factor <= 0.0 || th.min_grip_factor > 1.0) {
                ImGui::TextColored(state.palette.loss_text, "Invalid thermal window or min_grip_factor.");
                return;
            }

            const double span_w = 1.4 * th.temp_window_C;
            double t_min = std::min({
                th.optimal_temp_C - span_w,
                th.ambient_temp_C - 5.0,
                th.initial_temp_front_C - 5.0,
                th.initial_temp_rear_C - 5.0
            });
            double t_max = std::max({
                th.optimal_temp_C + span_w,
                th.ambient_temp_C + 5.0,
                th.initial_temp_front_C + 5.0,
                th.initial_temp_rear_C + 5.0
            });
            if (t_max <= t_min + 1.0) {
                t_max = t_min + 20.0;
            }

            const int kN = 121;
            std::vector<double> temps(static_cast<std::size_t>(kN));
            std::vector<double> mults(static_cast<std::size_t>(kN));
            for (int i = 0; i < kN; ++i) {
                const double t = t_min + (t_max - t_min) * (static_cast<double>(i) / (kN - 1));
                temps[static_cast<std::size_t>(i)] = t;
                mults[static_cast<std::size_t>(i)] = apexbench::tire_thermal_grip_factor(th, t);
            }

            const double f_init_mult = apexbench::tire_thermal_grip_factor(th, th.initial_temp_front_C);
            const double r_init_mult = apexbench::tire_thermal_grip_factor(th, th.initial_temp_rear_C);
            mono_text(
                state.mono_font,
                "T_opt: %.1f C  |  Half-window: +/-%.1f C  |  Min grip: %.3f  |  Init mult F/R: %.3f / %.3f",
                th.optimal_temp_C,
                th.temp_window_C,
                th.min_grip_factor,
                f_init_mult,
                r_init_mult
            );

            if (ImPlot::BeginPlot("Thermal grip factor vs Temperature##ve_therm_grip", ImVec2(-1.0f, 195.0f))) {
                ImPlot::SetupAxes("Tire temperature [C]", "Grip multiplier [-]");
                ImPlot::SetupLegend(ImPlotLocation_SouthEast);
                ImPlot::PlotLine("Grip mult(T)", temps.data(), mults.data(), kN, line_spec(state.palette.trace_primary, 2.2f));

                const double y_lo = std::max(0.0, th.min_grip_factor - 0.03);
                const double y_hi = 1.02;
                const double opt_x[2] = {th.optimal_temp_C, th.optimal_temp_C};
                const double opt_y[2] = {y_lo, y_hi};
                ImPlot::PlotLine("T_opt", opt_x, opt_y, 2, line_spec(state.palette.gain_text, 1.4f));

                const double init_f_x[2] = {th.initial_temp_front_C, th.initial_temp_front_C};
                const double init_f_y[2] = {y_lo, f_init_mult};
                ImPlot::PlotLine("Init Front", init_f_x, init_f_y, 2, line_spec(state.palette.trace_alpha_f, 1.6f));

                const double init_r_x[2] = {th.initial_temp_rear_C, th.initial_temp_rear_C};
                const double init_r_y[2] = {y_lo, r_init_mult};
                ImPlot::PlotLine("Init Rear", init_r_x, init_r_y, 2, line_spec(state.palette.trace_lat, 1.6f));
                ImPlot::EndPlot();
            }
        }

        void render_tire_preview_tab(const AppState& state, const apexbench::VehicleConfig& v) {
            if (v.tire_model == apexbench::TireModelType::PacejkaCombined) {
                static bool show_fz_family = true;
                static int family_axle = 0;  // 0 = Front, 1 = Rear
                static float fz_scale = 1.0f;
                static float combined_kappa = 0.0f;
                static float combined_alpha_deg = 0.0f;

                ImGui::Checkbox("Show Fz family (0.5x / 1.0x / 1.5x)", &show_fz_family);
                ImGui::SameLine();
                if (show_fz_family) {
                    ImGui::RadioButton("Front", &family_axle, 0);
                    ImGui::SameLine();
                    ImGui::RadioButton("Rear", &family_axle, 1);
                } else {
                    ImGui::SetNextItemWidth(130.0f);
                    ImGui::SliderFloat("Fz scale", &fz_scale, 0.25f, 2.25f, "%.2fx");
                }

                ImGui::SetNextItemWidth(160.0f);
                ImGui::SliderFloat("kappa @ Fy plot", &combined_kappa, -0.25f, 0.25f, "%.3f");
                ImGui::SameLine();
                ImGui::SetNextItemWidth(160.0f);
                ImGui::SliderFloat("alpha @ Fx plot [deg]", &combined_alpha_deg, -12.0f, 12.0f, "%.1f");

                const double fz_f_static = static_corner_load_N(v, true);
                const double fz_r_static = static_corner_load_N(v, false);
                
                apexbench::PacejkaAxleModel m_front{};
                apexbench::PacejkaAxleModel m_rear{};
                try {
                    m_front = apexbench::build_pacejka_axle_model(v.pacejka_front, fz_f_static);
                    m_rear = apexbench::build_pacejka_axle_model(v.pacejka_rear, fz_r_static);
                } catch (const std::exception& ex) {
                    ImGui::TextColored(state.palette.loss_text, "Pacejka error: %s", ex.what());
                    return;
                }

                mono_text(
                    state.mono_font,
                    "Front: Fz0=%.0f N, alpha_pk=%.2f deg, k_pk=%.3f  |  Rear: Fz0=%.0f N, alpha_pk=%.2f deg, k_pk=%.3f",
                    m_front.params.reference_load_N,
                    m_front.alpha_peak_rad * kRadToDeg,
                    m_front.kappa_peak,
                    m_rear.params.reference_load_N,
                    m_rear.alpha_peak_rad * kRadToDeg,
                    m_rear.kappa_peak
                );

                constexpr int kN = 121;
                std::vector<double> alphas(kN);
                std::vector<double> kappas(kN);
                for (int i = 0; i < kN; ++i) {
                    const double t = static_cast<double>(i) / (kN - 1);
                    alphas[static_cast<std::size_t>(i)] = -15.0 + 30.0 * t;
                    kappas[static_cast<std::size_t>(i)] = -0.25 + 0.50 * t;
                }

                const std::array<double, 3> scales = {0.5, 1.0, 1.5};
                const std::array<ImVec4, 3> fam_cols = {
                    state.palette.trace_fz_fl,
                    state.palette.trace_primary,
                    state.palette.trace_lat
                };

                if (ImPlot::BeginPlot("Lateral force Fy(alpha)##ve_pacejka_fy", ImVec2(-1.0f, 235.0f))) {
                    ImPlot::SetupAxes("Slip angle alpha [deg]", "Fy [N]");
                    ImPlot::SetupLegend(ImPlotLocation_NorthWest);
                    std::vector<double> fy(kN);

                    if (show_fz_family) {
                        const apexbench::PacejkaAxleModel& m = (family_axle == 0) ? m_front : m_rear;
                        const double fz_base = (family_axle == 0) ? fz_f_static : fz_r_static;
                        const char* ax_name = (family_axle == 0) ? "F" : "R";
                        for (std::size_t s = 0; s < scales.size(); ++s) {
                            const double fz = fz_base * scales[s];
                            for (int i = 0; i < kN; ++i) {
                                fy[static_cast<std::size_t>(i)] = apexbench::evaluate_pacejka_combined(
                                    m,
                                    fz,
                                    alphas[static_cast<std::size_t>(i)] * kDegToRad,
                                    static_cast<double>(combined_kappa)
                                ).fy_N;
                            }
                            char lbl[40]{};
                            std::snprintf(lbl, sizeof(lbl), "%s %.1fx (%.0f N)", ax_name, scales[s], fz);
                            ImPlot::PlotLine(lbl, alphas.data(), fy.data(), kN, line_spec(fam_cols[s], 2.0f));
                        }
                    } else {
                        const double fz_f = fz_f_static * static_cast<double>(fz_scale);
                        const double fz_r = fz_r_static * static_cast<double>(fz_scale);
                        for (int i = 0; i < kN; ++i) {
                            fy[static_cast<std::size_t>(i)] = apexbench::evaluate_pacejka_combined(
                                m_front,
                                fz_f,
                                alphas[static_cast<std::size_t>(i)] * kDegToRad,
                                static_cast<double>(combined_kappa)
                            ).fy_N;
                        }
                        ImPlot::PlotLine("Front Fy", alphas.data(), fy.data(), kN, line_spec(state.palette.trace_alpha_f, 2.2f));
                        for (int i = 0; i < kN; ++i) {
                            fy[static_cast<std::size_t>(i)] = apexbench::evaluate_pacejka_combined(
                                m_rear,
                                fz_r,
                                alphas[static_cast<std::size_t>(i)] * kDegToRad,
                                static_cast<double>(combined_kappa)
                            ).fy_N;
                        }
                        ImPlot::PlotLine("Rear Fy", alphas.data(), fy.data(), kN, line_spec(state.palette.trace_alpha_r, 2.2f));
                    }
                    ImPlot::EndPlot();
                }

                if (ImPlot::BeginPlot("Longitudinal force Fx(kappa)##ve_pacejka_fx", ImVec2(-1.0f, 235.0f))) {
                    ImPlot::SetupAxes("Slip ratio kappa [-]", "Fx [N]");
                    ImPlot::SetupLegend(ImPlotLocation_NorthWest);
                    std::vector<double> fx(kN);

                    if (show_fz_family) {
                        const apexbench::PacejkaAxleModel& m = (family_axle == 0) ? m_front : m_rear;
                        const double fz_base = (family_axle == 0) ? fz_f_static : fz_r_static;
                        const char* ax_name = (family_axle == 0) ? "F" : "R";
                        for (std::size_t s = 0; s < scales.size(); ++s) {
                            const double fz = fz_base * scales[s];
                            for (int i = 0; i < kN; ++i) {
                                fx[static_cast<std::size_t>(i)] = apexbench::evaluate_pacejka_combined(
                                    m,
                                    fz,
                                    static_cast<double>(combined_alpha_deg) * kDegToRad,
                                    kappas[static_cast<std::size_t>(i)]
                                ).fx_N;
                            }
                            char lbl[40]{};
                            std::snprintf(lbl, sizeof(lbl), "%s %.1fx (%.0f N)", ax_name, scales[s], fz);
                            ImPlot::PlotLine(lbl, kappas.data(), fx.data(), kN, line_spec(fam_cols[s], 2.0f));
                        }
                    } else {
                        const double fz_f = fz_f_static * static_cast<double>(fz_scale);
                        const double fz_r = fz_r_static * static_cast<double>(fz_scale);
                        for (int i = 0; i < kN; ++i) {
                            fx[static_cast<std::size_t>(i)] = apexbench::evaluate_pacejka_combined(
                                m_front,
                                fz_f,
                                static_cast<double>(combined_alpha_deg) * kDegToRad,
                                kappas[static_cast<std::size_t>(i)]
                            ).fx_N;
                        }
                        ImPlot::PlotLine("Front Fx", kappas.data(), fx.data(), kN, line_spec(state.palette.trace_alpha_f, 2.2f));
                        for (int i = 0; i < kN; ++i) {
                            fx[static_cast<std::size_t>(i)] = apexbench::evaluate_pacejka_combined(
                                m_rear,
                                fz_r,
                                static_cast<double>(combined_alpha_deg) * kDegToRad,
                                kappas[static_cast<std::size_t>(i)]
                            ).fx_N;
                        }
                        ImPlot::PlotLine("Rear Fx", kappas.data(), fx.data(), kN, line_spec(state.palette.trace_alpha_r, 2.2f));
                    }
                    ImPlot::EndPlot();
                }
                return;
            }

            const bool is_simple = (v.tire_model == apexbench::TireModelType::SimpleG);
            const double sens = is_simple ? 0.0 : v.load_sensitivity;
            const double fz_ref = std::max(100.0, 0.25 * v.mass_kg * apexbench::kGravityMps2);
            const double fz_max = std::max(1200.0, fz_ref * 3.0);

            ImGui::TextColored(
                state.palette.muted_text,
                "Model: %s (Fz_ref = %.0f N/wheel). Switch to Pacejka Combined for B/C/E slip curves.", 
                is_simple ? "Simple G" : "Linear Load-Sensitive", 
                fz_ref
            );

            constexpr int kN = 100;
            std::vector<double> fz(kN), mu_lat(kN), mu_acc(kN), mu_brk(kN);
            std::vector<double> fy_pk(kN), fx_acc(kN), fx_brk(kN);
            for (int i = 0; i < kN; ++i) {
                const double load = 50.0 + (fz_max - 50.0) * (static_cast<double>(i) / (kN - 1));
                fz[static_cast<std::size_t>(i)] = load;
                mu_lat[static_cast<std::size_t>(i)] = apexbench::effective_tire_mu(v.mu_lat, load, fz_ref, sens);
                mu_acc[static_cast<std::size_t>(i)] = apexbench::effective_tire_mu(v.mu_long_accel, load, fz_ref, sens);
                mu_brk[static_cast<std::size_t>(i)] = apexbench::effective_tire_mu(v.mu_long_brake, load, fz_ref, sens);
                fy_pk[static_cast<std::size_t>(i)] = mu_lat[static_cast<std::size_t>(i)] * load;
                fx_acc[static_cast<std::size_t>(i)] = mu_acc[static_cast<std::size_t>(i)] * load;
                fx_brk[static_cast<std::size_t>(i)] = mu_brk[static_cast<std::size_t>(i)] * load;
            }

            if (ImPlot::BeginPlot("Effective mu vs Fz##ve_lin_mu", ImVec2(-1.0f, 210.0f))) {
                ImPlot::SetupAxes("Wheel load Fz [N]", "mu_eff [-]");
                ImPlot::SetupLegend(ImPlotLocation_NorthEast);
                ImPlot::PlotLine("mu lat", fz.data(), mu_lat.data(), kN, line_spec(state.palette.trace_lat, 2.1f));
                ImPlot::PlotLine("mu accel", fz.data(), mu_acc.data(), kN, line_spec(state.palette.trace_long, 2.0f));
                ImPlot::PlotLine("mu brake", fz.data(), mu_brk.data(), kN, line_spec(state.palette.trace_drag, 2.0f));
                ImPlot::EndPlot();
            }

            if (ImPlot::BeginPlot("Peak tire force vs Fz##ve_lin_force", ImVec2(-1.0f, 210.0f))) {
                ImPlot::SetupAxes("Wheel load Fz [N]", "Peak force [N]");
                ImPlot::SetupLegend(ImPlotLocation_NorthWest);
                ImPlot::PlotLine("Fy peak", fz.data(), fy_pk.data(), kN, line_spec(state.palette.trace_lat, 2.1f));
                ImPlot::PlotLine("Fx accel", fz.data(), fx_acc.data(), kN, line_spec(state.palette.trace_long, 2.0f));
                ImPlot::PlotLine("Fx brake", fz.data(), fx_brk.data(), kN, line_spec(state.palette.trace_drag, 2.0f));
                ImPlot::EndPlot();
            }
        }

        void render_aero_preview_tab(const AppState& state, const apexbench::VehicleConfig& v) {
            static float test_ax_g = 0.0f;
            static float test_ay_g = 0.0f;
            ImGui::SetNextItemWidth(150.0f);
            ImGui::SliderFloat("ax [G]", &test_ax_g, -2.5f, 1.5f, "%.2f");
            ImGui::SameLine();
            ImGui::SetNextItemWidth(150.0f);
            ImGui::SliderFloat("ay [G]", &test_ay_g, 0.0f, 2.5f, "%.2f");
            ImGui::SameLine();
            if (ImGui::SmallButton("0 G")) {
                test_ax_g = 0.0f;
                test_ay_g = 0.0f;
            }

            if (v.mass_kg <= 0.0 || v.wheelbase_m <= 0.0 || v.track_front_m <= 0.0 || v.track_rear_m <= 0.0) {
                ImGui::TextColored(state.palette.loss_text, "Mass, wheelbase, and tracks must be > 0.");
                return;
            }

            apexbench::TrackConfig preview_track{};
            preview_track.air_density_kgpm3 = kPreviewAirDensity;

            constexpr int kN = 100;
            const double v_max = std::max(20.0, v.max_speed_mps * 1.05);
            std::vector<double> spd_kph(kN), cl_eff(kN), cd_eff(kN), bal_eff(kN);
            std::vector<double> rh_f_mm(kN), rh_r_mm(kN), rh_min_mm(kN), df_N(kN), drag_N(kN);
            int non_conv = 0;
            bool bottomed = false;
            double max_pitch_abs = 0.0;
            double end_pitch = 0.0;

            try {
                for (int i = 0; i < kN; ++i) {
                    const double spd = v_max * (static_cast<double>(i) / (kN - 1));
                    const apexbench::WheelLoads wl = apexbench::compute_wheel_loads(
                        v,
                        preview_track,
                        spd,
                        static_cast<double>(test_ax_g) * apexbench::kGravityMps2,
                        static_cast<double>(test_ay_g) * apexbench::kGravityMps2
                    );
                    const std::size_t idx = static_cast<std::size_t>(i);
                    spd_kph[idx] = spd * 3.6;
                    cl_eff[idx] = wl.cl_eff;
                    cd_eff[idx] = wl.cd_eff;
                    bal_eff[idx] = wl.aero_balance_front_eff;
                    rh_f_mm[idx] = wl.ride_height_front_m * 1000.0;
                    rh_r_mm[idx] = wl.ride_height_rear_m * 1000.0;
                    rh_min_mm[idx] = v.min_ride_height_m * 1000.0;
                    df_N[idx] = wl.downforce_N;
                    drag_N[idx] = wl.drag_N;
                    if (!wl.aero_converged) {
                        ++non_conv;
                    }
                    if (v.min_ride_height_m > 0.0 && (wl.ride_height_front_m <= v.min_ride_height_m + 1e-6 || wl.ride_height_rear_m <= v.min_ride_height_m + 1e-6)) {
                        bottomed = true;
                    }
                    max_pitch_abs = std::max(max_pitch_abs, std::abs(wl.pitch_deg));
                    end_pitch = wl.pitch_deg;
                }
            } catch (const std::exception& ex) {
                ImGui::TextColored(state.palette.loss_text, "Aero evaluation error: %s", ex.what());
                return;
            }

            mono_text(
                state.mono_font,
                "At %.0f km/h: DF=%.0f N | Drag=%.0f N | Pitch=%.2f deg (max |p|=%.2f)",
                spd_kph.back(),
                df_N.back(),
                drag_N.back(),
                end_pitch,
                max_pitch_abs
            );
            if (non_conv > 0 || bottomed) {
                ImGui::TextColored(
                    state.palette.loss_text,
                    "%s%s",
                    bottomed ? "Hits min_ride_height. " : "",
                    (non_conv > 0) ? "Aero iteration did not converge on some speeds." : ""
                );
            }

            if (ImPlot::BeginPlot("Dynamic CL / CD / Balance##ve_aero_coeffs", ImVec2(-1.0f, 195.0f))) {
                ImPlot::SetupAxes("Speed [km/h]", "Coeff / Fraction");
                ImPlot::SetupLegend(ImPlotLocation_NorthWest);
                ImPlot::PlotLine("CL eff", spd_kph.data(), cl_eff.data(), kN, line_spec(state.palette.trace_df, 2.2f));
                ImPlot::PlotLine("CD eff", spd_kph.data(), cd_eff.data(), kN, line_spec(state.palette.trace_drag, 2.0f));
                ImPlot::PlotLine("Aero bal F", spd_kph.data(), bal_eff.data(), kN, line_spec(state.palette.trace_primary, 2.0f));
                ImPlot::EndPlot();
            }

            if (ImPlot::BeginPlot("Ride heights vs speed##ve_aero_rh", ImVec2(-1.0f, 195.0f))) {
                ImPlot::SetupAxes("Speed [km/h]", "Ride height [mm]");
                ImPlot::SetupLegend(ImPlotLocation_NorthEast);
                ImPlot::PlotLine("Front RH", spd_kph.data(), rh_f_mm.data(), kN, line_spec(state.palette.trace_alpha_f, 2.2f));
                ImPlot::PlotLine("Rear RH", spd_kph.data(), rh_r_mm.data(), kN, line_spec(state.palette.trace_alpha_r, 2.2f));
                if (v.min_ride_height_m > 0.0) {
                    ImPlot::PlotLine("Min RH", spd_kph.data(), rh_min_mm.data(), kN, line_spec(state.palette.loss_text, 1.5f));
                }
                ImPlot::EndPlot();
            }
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
                state.selected_vehicle_path = state.editor_vehicle_path;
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

        if (!state.editor_status.empty()) {
            ImGui::TextColored(
                state.editor_status_is_error ? state.palette.loss_text : state.palette.gain_text,
                "%s",
                state.editor_status.c_str()
            );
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

                if (ImGui::CollapsingHeader("Suspension & Ride Heights")) {
                    changed |= input_mm_from_m("Static RH front [mm]", v.ride_height_front_static_m, 1.0, 5.0);
                    changed |= input_mm_from_m("Static RH rear [mm]", v.ride_height_rear_static_m, 1.0, 5.0);
                    changed |= input_mm_from_m("Min ride height [mm]", v.min_ride_height_m, 0.5, 2.0);
                    changed |= input_double_clamped("Heave stiff front [N/m]", v.heave_stiffness_front_Npm, 1000.0, 5000.0, "%.0f");
                    changed |= input_double_clamped("Heave stiff rear [N/m]", v.heave_stiffness_rear_Npm, 1000.0, 5000.0, "%.0f");
                    mono_text(
                        state.mono_font,
                        "Heave: F %.1f N/mm | R %.1f N/mm | Static Fz/wheel: F %.0f N, R %.0f N",
                        v.heave_stiffness_front_Npm * 0.001,
                        v.heave_stiffness_rear_Npm * 0.001,
                        static_corner_load_N(v, true),
                        static_corner_load_N(v, false)
                    );
                    if (v.min_ride_height_m > 0.0 && ((v.ride_height_front_static_m > 0.0 && v.ride_height_front_static_m < v.min_ride_height_m) || (v.ride_height_rear_static_m > 0.0 && v.ride_height_rear_static_m < v.min_ride_height_m))) {
                        ImGui::TextColored(
                            state.palette.loss_text,
                            "Static ride height is below min_ride_height."
                        );
                    }
                }

                if (ImGui::CollapsingHeader("Aerodynamics", ImGuiTreeNodeFlags_DefaultOpen)) {
                    changed |= input_double_clamped("Frontal area [m^2]", v.frontal_area_m2, 0.05, 0.2, "%.3f");
                    changed |= input_double_clamped("CL (downforce)", v.cl, 0.05, 0.25, "%.3f");
                    changed |= input_double_clamped("CD (drag)", v.cd, 0.02, 0.1, "%.3f");
                    changed |= input_double_clamped("Aero balance front", v.aero_balance_front, 0.01, 0.05, "%.3f");

                    if (ImGui::TreeNode("Dynamic Aero Derivatives & Clamps")) {
                        ImGui::SeparatorText("CL derivatives");
                        changed |= input_double_clamped("dCL/dh front [1/m]", v.dcl_dh_front_1pm, 0.5, 2.0, "%.3f");
                        changed |= input_double_clamped("dCL/dh rear [1/m]", v.dcl_dh_rear_1pm, 0.5, 2.0, "%.3f");
                        changed |= input_double_clamped("dCL/dpitch [1/deg]", v.dcl_dpitch_1pdeg, 0.01, 0.05, "%.4f");

                        ImGui::SeparatorText("CD derivatives");
                        changed |= input_double_clamped("dCD/dh front [1/m]", v.dcd_dh_front_1pm, 0.2, 1.0, "%.3f");
                        changed |= input_double_clamped("dCD/dh rear [1/m]", v.dcd_dh_rear_1pm, 0.2, 1.0, "%.3f");
                        changed |= input_double_clamped("dCD/dpitch [1/deg]", v.dcd_dpitch_1pdeg, 0.01, 0.05, "%.4f");

                        ImGui::SeparatorText("Balance derivatives");
                        changed |= input_double_clamped("dBal/dh front [1/m]", v.dbal_dh_front_1pm, 0.1, 0.5, "%.3f");
                        changed |= input_double_clamped("dBal/dh rear [1/m]", v.dbal_dh_rear_1pm, 0.1, 0.5, "%.3f");
                        changed |= input_double_clamped("dBal/dpitch [1/deg]", v.dbal_dpitch_1pdeg, 0.005, 0.02, "%.4f");

                        ImGui::SeparatorText("Dynamic Clamps");
                        changed |= input_double_clamped("CL min", v.cl_min, 0.1, 0.5, "%.3f");
                        changed |= input_double_clamped("CL max", v.cl_max, 0.1, 0.5, "%.3f");
                        changed |= input_double_clamped("CD min", v.cd_min, 0.05, 0.2, "%.3f");
                        changed |= input_double_clamped("CD max", v.cd_max, 0.05, 0.2, "%.3f");
                        changed |= input_double_clamped("Aero bal F min", v.aero_balance_front_min, 0.02, 0.1, "%.3f");
                        changed |= input_double_clamped("Aero bal F max", v.aero_balance_front_max, 0.02, 0.1, "%.3f");

                        if (ImGui::SmallButton("Zero aero derivatives")) {
                            zero_aero_derivatives(v);
                            changed = true;
                        }
                        ImGui::TreePop();
                    }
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
                        if (tire_idx == 0) {
                            v.tire_model = apexbench::TireModelType::LinearLoadSensitive;
                        } else if (tire_idx == 1) {
                            v.tire_model = apexbench::TireModelType::PacejkaCombined;
                            if (v.pacejka_front.mu_lat <= 0.0) {
                                copy_global_to_pacejka_axle(v.pacejka_front, v, true);
                            }
                            if (v.pacejka_rear.mu_lat <= 0.0) {
                                copy_global_to_pacejka_axle(v.pacejka_rear, v, false);
                            }
                        } else {
                            v.tire_model = apexbench::TireModelType::SimpleG;
                        }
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
                        ImGui::TextColored(
                            state.palette.muted_text,
                            "Simple G keeps constant mu and retains downforce + Fz transfer."
                        );
                    } else if (v.tire_model == apexbench::TireModelType::PacejkaCombined) {
                        ImGui::TextColored(
                            state.palette.muted_text,
                            "Per-axle Pacejka parameters below update the Tire Curves tab live."
                        );
                        if (ImGui::SmallButton("Copy global mu/sens -> Axles")) {
                            copy_global_to_pacejka_axles(v);
                            changed = true;
                        }
                        ImGui::SameLine();
                        if (ImGui::SmallButton("Copy Front -> Rear")) {
                            v.pacejka_rear = v.pacejka_front;
                            changed = true;
                        }
                        changed |= edit_pacejka_axle(
                            "Pacejka Front Axle",
                            "p_front",
                            v.pacejka_front,
                            static_corner_load_N(v, true),
                            state
                        );
                        changed |= edit_pacejka_axle(
                            "Pacejka Rear Axle",
                            "p_rear",
                            v.pacejka_rear,
                            static_corner_load_N(v, false),
                            state
                        );
                    }
                    changed |= edit_tire_thermal(v.tire_thermal, state);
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
                        ImGui::BeginDisabled(v.wheel_radius_m <= 0.0);  
                        if (input_double_clamped("Wheel inertia [kg*m^2]", v.wheel_inertia_total_kgm2, 0.05, 0.2, "%.3f")) {
                            v.wheel_inertia_total_kgm2 = std::max(0.0, v.wheel_inertia_total_kgm2);
                            changed = true;
                        }
                        ImGui::EndDisabled();
                        if (v.wheel_radius_m <= 0.0 && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
                            ImGui::SetTooltip("Requiere Wheel radius > 0 m");
                        }
                    } else {
                        changed |= input_double_clamped("Wheel radius [m]", v.wheel_radius_m, 0.005, 0.02, "%.4f");
                        changed |= input_double_clamped("Final drive", v.final_drive, 0.05, 0.25, "%.3f");
                        changed |= input_double_clamped("Idle RPM", v.idle_rpm, 100.0, 500.0, "%.0f");
                        changed |= input_double_clamped("Max RPM", v.max_rpm, 100.0, 500.0, "%.0f");
                        changed |= input_double_clamped("Shift RPM (0=opt)", v.shift_rpm, 100.0, 500.0, "%.0f");
                        if (input_double_clamped("Shift time [s]", v.shift_time_s, 0.01, 0.05, "%.3f")) {
                            v.shift_time_s = std::clamp(v.shift_time_s, 0.0, 2.0);
                            changed = true;
                        }
                        if (input_double_clamped("Engine inertia [kg*m^2]", v.engine_inertia_kgm2, 0.005, 0.02, "%.4f")) {
                            v.engine_inertia_kgm2 = std::max(0.0, v.engine_inertia_kgm2);
                            changed = true;
                        }
                        ImGui::BeginDisabled(v.wheel_radius_m <= 0.0);
                        if (input_double_clamped("Wheel inertia [kg*m^2]", v.wheel_inertia_total_kgm2, 0.05, 0.2, "%.3f")) {
                            v.wheel_inertia_total_kgm2 = std::max(0.0, v.wheel_inertia_total_kgm2);
                            changed = true;
                        }
                        ImGui::EndDisabled();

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
                        if (input_double_clamped("Battery [kWh]", v.battery_capacity_kWh, 0.5, 2.0, "%.2f")) {
                            v.battery_capacity_kWh = std::max(0.0, v.battery_capacity_kWh);
                            changed = true;
                        }
                        if (ImGui::IsItemHovered()) {
                            ImGui::SetTooltip("0 = bateria ilimitada (sin seguimiento de SOC)");
                        }
                        double regen_kw = v.regen_max_power_W / 1000.0;
                        if (input_double_clamped("Regen max [kW]", regen_kw, 1.0, 5.0, "%.2f")) {
                            v.regen_max_power_W = std::max(0.0, regen_kw) * 1000.0;
                            changed = true;
                        }
                        if (input_double_clamped("Regen eff.", v.regen_efficiency, 0.02, 0.05, "%.3f")) {
                            v.regen_efficiency = std::clamp(v.regen_efficiency, 0.0, 1.0);
                            changed = true;
                        }
                        double soc_pct = v.initial_soc * 100.0;
                        if (input_double_clamped("Initial SOC [%]", soc_pct, 1.0, 5.0, "%.1f")) {
                            v.initial_soc = std::clamp(soc_pct, 0.0, 100.0) / 100.0;
                            changed = true;
                        }
                    } else if (v.energy_mode == apexbench::EnergyMode::Fuel) {
                        changed |= input_double_clamped("BSFC [g/kWh]", v.bsfc_g_per_kWh, 5.0, 20.0, "%.1f");
                        changed |= input_double_clamped("Fuel density [kg/L]", v.fuel_density_kg_per_L, 0.005, 0.02, "%.3f");
                    }
                }

            }
            ImGui::EndChild();



            ImGui::TableSetColumnIndex(1);
            if (ImGui::BeginChild("ve_plots_scroll", ImVec2(0.0f, 0.0f), false)) {
                if (ImGui::BeginTabBar("ve_preview_tabs")) {
                    if (ImGui::BeginTabItem("Powertrain & Force")) {
                        render_powertrain_preview_tab(state, v, changed);
                        ImGui::EndTabItem();
                    }
                    if (ImGui::BeginTabItem("Tire Curves (Live)")) {
                        render_tire_preview_tab(state, v);
                        render_tire_thermal_preview(state, v);
                        ImGui::EndTabItem();
                    }
                    if (ImGui::BeginTabItem("Dynamic Aero")) {
                        render_aero_preview_tab(state, v);
                        ImGui::EndTabItem();
                    }
                    ImGui::EndTabBar();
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
