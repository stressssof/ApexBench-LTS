#pragma once

#include <filesystem>
#include <string>

#include "apexbench/types.hpp"


namespace apexbench {

    struct PacejkaAxleModel {
        PacejkaAxleConfig params {};
        double alpha_peak_rad = 0.0;
        double kappa_peak = 0.0;
    };

    struct TireForceResult {
        double fx_N = 0.0;
        double fy_N = 0.0;
        double mu_x_eff = 0.0;
        double mu_y_eff = 0.0;
        double normalized_slip = 0.0;
        bool saturated = false;
    };

    struct AxleSlipState {
        double alpha_rad = 0.0;
        double alpha_deg = 0.0;
        double kappa = 0.0;
        double normalized_slip = 0.0;
        bool saturated = false;
    };

    void validate_pacejka_axle_config(const PacejkaAxleConfig& axle, const std::string& context);

        PacejkaAxleModel build_pacejka_axle_model(
            const PacejkaAxleConfig& params,
            double fallback_fz_ref_N
    );
   
    double effective_tire_mu(
        double base_mu,
        double fz_N,
        double fz_ref_N,
        double load_sensitivity
    );

    double magic_formula_peak_slip(double b, double c, double e);

    double magic_formula_unit(double slip, double b, double c, double e);

    TireForceResult evaluate_pacejka_combined(
        const PacejkaAxleModel& model,
        double fz_N,
        double alpha_rad,
        double kappa
    );

    double pacejka_axle_peak_fy_N(
        const PacejkaAxleModel& model,
        double fz_left_N,
        double fz_right_N
    );

    double pacejka_axle_peak_fx_N( 
        const PacejkaAxleModel& model,
        double fz_left_N,
        double fz_right_N,
        bool is_accel
    );

    double pacejka_axle_long_cap_N(
        const PacejkaAxleModel& model,
        double fz_left_N,
        double fz_right_N,
        double fy_req_N,
        bool is_accel
    );

    AxleSlipState invert_pacejka_axle_slip(
        const PacejkaAxleModel& model,
        double fz_left_N,
        double fz_right_N,
        double fx_req_N,
        double fy_req_N
    );

    double tire_thermal_grip_factor(
        const TireThermalConfig& cfg,
        double temp_C
    );

    double step_axle_temp_C(
        const TireThermalConfig& cfg,
        double temp_C,
        double power_heat_W,
        double speed_mps,
        double dt_s
    );

    void export_tire_curves_csv(
        const std::filesystem::path& path,
        const VehicleConfig& vehicle
    );
       
}