#include "apexbench/drivetrain.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>

namespace apexbench {

    namespace {
        constexpr double kMinSpeedForPowerMps = 1e-3;
        constexpr double kRpmToRadps = std::numbers::pi / 30.0;
        constexpr double kRpmTol = 1e-9;
        constexpr double kJoulesPerKWh = 3.6e6;

        double shaft_power_W(double torque_Nm, double rpm) {
            return torque_Nm * rpm * kRpmToRadps;
        }

        void consider_power_point(
            double rpm,
            double torque_Nm,
            double& peak_power_W,
            double& peak_power_rpm
        ) {
            const double p_W = shaft_power_W(torque_Nm, rpm);
            if (p_W > peak_power_W) {
                peak_power_W = p_W;
                peak_power_rpm = rpm;
            }
        }
    }

    void validate_drivetrain_config(const VehicleConfig& vehicle, const std::string& context) {
        if (vehicle.diff_type == DiffType::Lsd) {
            if (!std::isfinite(vehicle.diff_torque_bias_ratio) || vehicle.diff_torque_bias_ratio < 1.0) {
                throw std::runtime_error(context + ": diff_torque_bias_ratio debe ser >= 1.0");
            }
            if (!std::isfinite(vehicle.diff_preload_Nm) || vehicle.diff_preload_Nm < 0.0) {
                throw std::runtime_error(context + ": diff_preload_Nm debe ser >= 0.0");
            }
        }

        if (vehicle.diff_type == DiffType::Lsd && vehicle.diff_preload_Nm > 0.0 && (!std::isfinite(vehicle.wheel_radius_m) || vehicle.wheel_radius_m <= 0.0)) {
            throw std::runtime_error(
                context + ": wheel_radius_m debe ser mayor que 0 cuando diff_preload_Nm > 0"
            );
        }

        if (!std::isfinite(vehicle.battery_capacity_kWh) || vehicle.battery_capacity_kWh < 0.0) {
            throw std::runtime_error(context + ": battery_capacity_kWh debe ser >= 0");
        }
        if (!std::isfinite(vehicle.initial_soc) || vehicle.initial_soc < 0.0 || vehicle.initial_soc > 1.0) {
            throw std::runtime_error(context + ": initial_soc debe estar en [0, 1]");
        }
        if (!std::isfinite(vehicle.regen_max_power_W) || vehicle.regen_max_power_W < 0.0) {
            throw std::runtime_error(context + ": regen_max_power_W debe ser >= 0");
        }
        if (!std::isfinite(vehicle.regen_efficiency) || vehicle.regen_efficiency <= 0.0 || vehicle.regen_efficiency > 1.0) {
            throw std::runtime_error(context + ": regen_efficiency debe estar en (0, 1]");
        }
        if (!std::isfinite(vehicle.regen_bias_front) || (std::abs(vehicle.regen_bias_front + 1.0) > 1e-12 && (vehicle.regen_bias_front < 0.0 || vehicle.regen_bias_front > 1.0))) {
            throw std::runtime_error(context + ": regen_bias_front debe ser -1.0 (auto) o estar en [0, 1]");
        }

        if (vehicle.energy_mode == EnergyMode::Electric) {
            if (!std::isfinite(vehicle.motor_efficiency) || vehicle.motor_efficiency <= 0.0 || vehicle.motor_efficiency > 1.0) {
                throw std::runtime_error(context + ": motor_efficiency debe estar en (0, 1]");
            }
        } else {
            if (vehicle.battery_capacity_kWh > 0.0 || vehicle.regen_max_power_W > 0.0) {
                throw std::runtime_error(
                    context + ": battery_capacity_kWh y regen_max_power_W > 0 requieren energy.mode = electric"
                );
            }
            if (vehicle.energy_mode == EnergyMode::Fuel) {
                if (!std::isfinite(vehicle.bsfc_g_per_kWh) || vehicle.bsfc_g_per_kWh <= 0.0) {
                    throw std::runtime_error(context + ": bsfc_g_per_kWh debe ser mayor que 0");
                }
                if (!std::isfinite(vehicle.fuel_density_kg_per_L) || vehicle.fuel_density_kg_per_L <= 0.0) {
                    throw std::runtime_error(context + ": fuel_density_kg_per_L debe ser mayor que 0");
                }
            }
        }

        if (!std::isfinite(vehicle.shift_time_s) || vehicle.shift_time_s < 0.0 || vehicle.shift_time_s > 2.0) {
            throw std::runtime_error(context + ": shift_time_s debe estar en [0, 2.0] s");
        }
        if (!std::isfinite(vehicle.engine_inertia_kgm2) || vehicle.engine_inertia_kgm2 < 0.0) {
            throw std::runtime_error(context + ": engine_inertia_kgm2 debe ser >= 0");
        }
        if (!std::isfinite(vehicle.wheel_inertia_total_kgm2) || vehicle.wheel_inertia_total_kgm2 < 0.0) {
            throw std::runtime_error(context + ": wheel_inertia_total_kgm2 debe ser >= 0");
        }
        if (vehicle.wheel_inertia_total_kgm2 > 0.0 && (!std::isfinite(vehicle.wheel_radius_m) || vehicle.wheel_radius_m <= 0.0)) {
            throw std::runtime_error(context + ": wheel_radius_m debe ser mayor que 0 cuando wheel_inertia_total_kgm2 > 0");
        }
        if (vehicle.powertrain_mode != PowertrainMode::TorqueCurve) {
            if (vehicle.shift_time_s > 0.0) {
                throw std::runtime_error(context + ": shift_time_s > 0 requiere powertrain.mode = torque_curve");
            }
            if (vehicle.engine_inertia_kgm2 > 0.0) {
                throw std::runtime_error(context + ": engine_inertia_kgm2 > 0 requiere powertrain.mode = torque_curve");
            }
            return;
        }

        if (vehicle.torque_curve.size() < 2) {
            throw std::runtime_error(context + ": torque_curve requiere al menos 2 puntos");
        }
        for (std::size_t i = 0; i < vehicle.torque_curve.size(); ++i) {
            const TorquePoint& pt = vehicle.torque_curve[i];
            if (!std::isfinite(pt.rpm) || !std::isfinite(pt.torque_Nm)) {
                throw std::runtime_error(context + ": torque_curve contiene valores no finitos");
            }
            if (pt.rpm < 0.0 || pt.torque_Nm < 0.0) {
                throw std::runtime_error(context + ": rpm y torque_Nm en torque_curve deben ser >= 0");
            }
            if (i > 0 && pt.rpm <= vehicle.torque_curve[i - 1].rpm) {
                throw std::runtime_error(context + ": torque_curve debe estar ordenada con rpm estrictamente creciente");
            }
        }

        if (vehicle.gear_ratios.empty()) {
            throw std::runtime_error(context + ": gear_ratios no puede estar vacio en modo torque_curve");
        }
        for (double ratio : vehicle.gear_ratios) {
            if (!std::isfinite(ratio) || ratio <= 0.0) {
                throw std::runtime_error(context + ": cada relacion en gear_ratios debe ser mayor que 0");
            }
        }

        if (!std::isfinite(vehicle.final_drive) || vehicle.final_drive <= 0.0) {
            throw std::runtime_error(context + ": final_drive debe ser mayor que 0");
        }
        if (!std::isfinite(vehicle.wheel_radius_m) || vehicle.wheel_radius_m <= 0.0) {
            throw std::runtime_error(context + ": wheel_radius_m debe ser mayor que 0");
        }
        if (!std::isfinite(vehicle.max_rpm) || vehicle.max_rpm <= 0.0) {
            throw std::runtime_error(context + ": max_rpm debe ser mayor que 0");
        }
        if (!std::isfinite(vehicle.idle_rpm) || vehicle.idle_rpm < 0.0 || vehicle.idle_rpm >= vehicle.max_rpm) {
            throw std::runtime_error(context + ": idle_rpm debe cumplir 0 <= idle_rpm < max_rpm");
        }
        if (!std::isfinite(vehicle.shift_rpm) || (vehicle.shift_rpm != 0.0 && (vehicle.shift_rpm < vehicle.idle_rpm || vehicle.shift_rpm > vehicle.max_rpm))) {
            throw std::runtime_error(context + ": shift_rpm debe ser 0 (optimo) o estar en [idle_rpm, max_rpm]");
        }
        if (vehicle.torque_curve.front().rpm > vehicle.max_rpm || vehicle.torque_curve.back().rpm < vehicle.idle_rpm) {
            throw std::runtime_error(context + ": torque_curve no solapa el rango [idle_rpm, max_rpm]");
        }
    }

    DrivetrainModel build_drivetrain_model(const VehicleConfig& vehicle) {
        DrivetrainModel m{};
        m.mode = vehicle.powertrain_mode;
        m.drivetrain_efficiency = vehicle.drivetrain_efficiency;
        m.constant_wheel_power_W = vehicle.max_power_W * vehicle.drivetrain_efficiency;
        m.wheel_radius_m = vehicle.wheel_radius_m;
        m.shift_time_s = vehicle.shift_time_s;
        m.engine_inertia_kgm2 = vehicle.engine_inertia_kgm2;
        m.wheel_inertia_total_kgm2 = vehicle.wheel_inertia_total_kgm2;

        if (m.mode != PowertrainMode::TorqueCurve) {
            m.peak_power_W = vehicle.max_power_W;
            m.redline_speed_mps = vehicle.max_speed_mps;
            return m;
        }

        validate_drivetrain_config(vehicle, vehicle.name.empty() ? "vehicle" : vehicle.name);

        m.torque_curve = vehicle.torque_curve;
        m.gear_ratios = vehicle.gear_ratios;
        m.final_drive = vehicle.final_drive;
        m.wheel_radius_m = vehicle.wheel_radius_m;
        m.idle_rpm = vehicle.idle_rpm;
        m.max_rpm = vehicle.max_rpm;
        m.shift_rpm = vehicle.shift_rpm;

        m.top_gear_index = 0;
        for (std::size_t i = 1; i < m.gear_ratios.size(); ++i) {
            if (m.gear_ratios[i] < m.gear_ratios[m.top_gear_index]) {
                m.top_gear_index = i;
            }
        }
        m.redline_speed_mps = rpm_to_speed_mps(
            m.max_rpm,
            m.gear_ratios[m.top_gear_index],
            m.final_drive,
            m.wheel_radius_m
        );

        for (std::size_t i = 0; i < m.torque_curve.size(); ++i) {
            const TorquePoint& pt = m.torque_curve[i];
            if (pt.rpm >= m.idle_rpm && pt.rpm <= m.max_rpm) {
                if (pt.torque_Nm > m.peak_torque_Nm) {
                    m.peak_torque_Nm = pt.torque_Nm;
                    m.peak_torque_rpm = pt.rpm;
                }
                consider_power_point(pt.rpm, pt.torque_Nm, m.peak_power_W, m.peak_power_rpm);
            }
            if (i + 1 < m.torque_curve.size()) {
                const TorquePoint& nxt = m.torque_curve[i + 1];
                const double r_lo = std::max(pt.rpm, m.idle_rpm);
                const double r_hi = std::min(nxt.rpm, m.max_rpm);
                if (r_lo < r_hi) {
                    const double t_lo = interpolate_torque_Nm(m.torque_curve, r_lo);
                    const double t_hi = interpolate_torque_Nm(m.torque_curve, r_hi);
                    if (t_lo > m.peak_torque_Nm) {
                        m.peak_torque_Nm = t_lo;
                        m.peak_torque_rpm = r_lo;
                    }
                    if (t_hi > m.peak_torque_Nm) {
                        m.peak_torque_Nm = t_hi;
                        m.peak_torque_rpm = r_hi;
                    }
                    consider_power_point(r_lo, t_lo, m.peak_power_W, m.peak_power_rpm);
                    consider_power_point(r_hi, t_hi, m.peak_power_W, m.peak_power_rpm);
                    const double slope = (t_hi - t_lo) / (r_hi - r_lo);
                    if (slope < -1e-12) {
                        const double intercept = t_lo - slope * r_lo;
                        const double r_star = -intercept / (2.0 * slope);
                        if (r_star > r_lo && r_star < r_hi) {
                            const double t_star = interpolate_torque_Nm(m.torque_curve, r_star);
                            consider_power_point(r_star, t_star, m.peak_power_W, m.peak_power_rpm);
                        }
                    }
                }
            }
        }
        return m;
    }

    double interpolate_torque_Nm(const std::vector<TorquePoint>& curve, double rpm) {
        if (curve.empty()) {
            return 0.0;
        }
        if (rpm <= curve.front().rpm) {
            return curve.front().torque_Nm;
        }
        if (rpm >= curve.back().rpm) {
            return curve.back().torque_Nm;
        }
        for (std::size_t i = 0; i + 1 < curve.size(); ++i) {
            const TorquePoint& a = curve[i];
            const TorquePoint& b = curve[i + 1];
            if (rpm <= b.rpm) {
                const double span = b.rpm - a.rpm;
                const double t = (span > 0.0) ? (rpm - a.rpm) / span : 0.0;
                return a.torque_Nm + t * (b.torque_Nm - a.torque_Nm);
            }
        }
        return curve.back().torque_Nm;
    }

    double speed_to_rpm(
        double speed_mps,
        double gear_ratio,
        double final_drive,
        double wheel_radius_m
    ) {
        if (wheel_radius_m <= 0.0) {
            return 0.0;
        }
        return (speed_mps * gear_ratio * final_drive) / (wheel_radius_m * kRpmToRadps);
    }

    double rpm_to_speed_mps(
        double rpm,
        double gear_ratio,
        double final_drive,
        double wheel_radius_m
    ) {
        const double total_ratio = gear_ratio * final_drive;
        if (total_ratio <= 0.0) {
            return 0.0;
        }
        return (rpm * kRpmToRadps * wheel_radius_m) / total_ratio;
    }

    double drivetrain_force_in_gear_N(
        const DrivetrainModel& model,
        std::size_t gear_index,
        double speed_mps
    ) {
        if (model.mode != PowertrainMode::TorqueCurve || gear_index >= model.gear_ratios.size()) {
            return 0.0;
        }
        const double v = std::max(0.0, speed_mps);
        const double ratio = model.gear_ratios[gear_index];
        const double raw_rpm = speed_to_rpm(v, ratio, model.final_drive, model.wheel_radius_m);
        if (raw_rpm > model.max_rpm + kRpmTol) {
            return 0.0;
        }
        const double eval_rpm = std::clamp(raw_rpm, model.idle_rpm, model.max_rpm);
        const double torque_Nm = interpolate_torque_Nm(model.torque_curve, eval_rpm);
        const double total_ratio = ratio * model.final_drive;
        return (torque_Nm * total_ratio * model.drivetrain_efficiency) / model.wheel_radius_m;
    }

    double effective_mass_kg(
        double base_mass_kg,
        const DrivetrainModel& model,
        int gear_1based,
        bool include_engine_inertia
    ) {
        double m_eff = base_mass_kg;
        if (model.wheel_radius_m <= 0.0) {
            return m_eff;
        }
        const double inv_r2 = 1.0 / (model.wheel_radius_m * model.wheel_radius_m);
        if (model.wheel_inertia_total_kgm2 > 0.0) {
            m_eff += model.wheel_inertia_total_kgm2 * inv_r2;
        }
        if (include_engine_inertia && model.mode == PowertrainMode::TorqueCurve && model.engine_inertia_kgm2 > 0.0 && gear_1based >= 1) {
            const std::size_t idx = static_cast<std::size_t>(gear_1based - 1);
            if (idx < model.gear_ratios.size()) {
                const double total_ratio = model.gear_ratios[idx] * model.final_drive;
                m_eff += model.engine_inertia_kgm2 * total_ratio * total_ratio * inv_r2;
            }
        }
        return m_eff;
    }

    DrivetrainEval evaluate_drivetrain(const DrivetrainModel& model, double speed_mps) {
        DrivetrainEval out{};
        if (model.mode != PowertrainMode::TorqueCurve) {
            out.wheel_force_N = (speed_mps <= kMinSpeedForPowerMps)
                ? std::numeric_limits<double>::infinity()
                : (model.constant_wheel_power_W / speed_mps);
            out.engine_power_W = model.constant_wheel_power_W / model.drivetrain_efficiency;
            return out;
        }

        const double v = std::max(0.0, speed_mps);
        bool found = false;
        double best_force = -1.0;

        for (std::size_t i = 0; i < model.gear_ratios.size(); ++i) {
            const double ratio = model.gear_ratios[i];
            const double raw_rpm = speed_to_rpm(v, ratio, model.final_drive, model.wheel_radius_m);
            const double limit_rpm = (model.shift_rpm > 0.0 && i != model.top_gear_index)
                ? model.shift_rpm
                : model.max_rpm;
            if (raw_rpm > limit_rpm + kRpmTol) {
                continue;
            }
            const double eval_rpm = std::clamp(raw_rpm, model.idle_rpm, model.max_rpm);
            const double torque_Nm = interpolate_torque_Nm(model.torque_curve, eval_rpm);
            const double total_ratio = ratio * model.final_drive;
            const double f_wheel = (torque_Nm * total_ratio * model.drivetrain_efficiency) / model.wheel_radius_m;

            if (!found || f_wheel > best_force) {
                found = true;
                best_force = f_wheel;
                out.wheel_force_N = f_wheel;
                out.engine_torque_Nm = torque_Nm;
                out.engine_power_W = shaft_power_W(torque_Nm, eval_rpm);
                out.rpm = eval_rpm;
                out.gear = static_cast<int>(i + 1);
            }
        }

        if (!found && !model.gear_ratios.empty()) {
            out.wheel_force_N = 0.0;
            out.gear = static_cast<int>(model.top_gear_index + 1);
            out.rpm = speed_to_rpm(
                v,
                model.gear_ratios[model.top_gear_index],
                model.final_drive,
                model.wheel_radius_m
            );
        }

        return out;
    }

    double compute_energy_step_kWh(
        const VehicleConfig& vehicle,
        double applied_drive_force_N,
        double ds_m,
        double& out_fuel_L
    ) {
        out_fuel_L = 0.0;
        if (applied_drive_force_N <= 0.0 || ds_m <= 0.0) {
            return 0.0;
        }
        const double wheel_J = applied_drive_force_N * ds_m;
        const double shaft_J = wheel_J / vehicle.drivetrain_efficiency;
        const double shaft_kWh = shaft_J / kJoulesPerKWh;

        if (vehicle.energy_mode == EnergyMode::Electric) {
            return shaft_kWh / vehicle.motor_efficiency;
        }
        if (vehicle.energy_mode == EnergyMode::Fuel) {
            out_fuel_L = (shaft_kWh * vehicle.bsfc_g_per_kWh) / (1000.0 * vehicle.fuel_density_kg_per_L);
            return shaft_kWh;
        }
        return shaft_kWh;
    }
}