#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "apexbench/types.hpp"

namespace apexbench {

    struct DrivetrainEval {
        double wheel_force_N = 0.0;
        double engine_torque_Nm = 0.0;
        double engine_power_W = 0.0;
        double rpm = 0.0;
        int gear = 0;  // 1-based en torque_curve, 0 en constant_power
    };

    struct DrivetrainModel {
        PowertrainMode mode = PowertrainMode::ConstantPower;
        double constant_wheel_power_W = 0.0;
        double drivetrain_efficiency = 1.0;

        std::vector<TorquePoint> torque_curve{};
        std::vector<double> gear_ratios{};
        double final_drive = 1.0;
        double wheel_radius_m = 0.0;
        double idle_rpm = 0.0;
        double max_rpm = 0.0;
        double shift_rpm = 0.0;
        double shift_time_s = 0.0;
        double engine_inertia_kgm2 = 0.0;
        double wheel_inertia_total_kgm2 = 0.0;

        std::size_t top_gear_index = 0;
        double redline_speed_mps = 0.0;
        double peak_torque_Nm = 0.0;
        double peak_torque_rpm = 0.0;
        double peak_power_W = 0.0;
        double peak_power_rpm = 0.0;
    };

    void validate_drivetrain_config(const VehicleConfig& vehicle, const std::string& context);
    DrivetrainModel build_drivetrain_model(const VehicleConfig& vehicle);

    double interpolate_torque_Nm(const std::vector<TorquePoint>& curve, double rpm);
    double speed_to_rpm(
        double speed_mps,
        double gear_ratio,
        double final_drive,
        double wheel_radius_m
    );

    double rpm_to_speed_mps(
        double rpm,
        double gear_ratio,
        double final_drive,
        double wheel_radius_m
    );

    DrivetrainEval evaluate_drivetrain(const DrivetrainModel& model, double speed_mps);
    double drivetrain_force_in_gear_N(
        const DrivetrainModel& model,
        std::size_t gear_index,
        double speed_mps
    );

    double effective_mass_kg(
        double base_mass_kg,
        const DrivetrainModel& model,
        int gear_1based,
        bool include_engine_inertia = true
    );

    double compute_energy_step_kWh(
        const VehicleConfig& vehicle,
        double applied_drive_force_N,
        double ds_m,
        double& out_fuel_L
    );


}