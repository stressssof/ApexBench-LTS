#include "apexbench/tire_model.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>

namespace apexbench {

    namespace {

        constexpr double kMinMuScale = 0.55;
        constexpr double kMaxMuScale = 1.22;
        constexpr double kSlipEps = 1e-12;
        constexpr double kForceEps = 1e-12;
        constexpr double kRadToDeg = 180.0 / std::numbers::pi;
        constexpr double kDegToRad = std::numbers::pi / 180.0;
        constexpr int kPeakBisectionIterations = 64;
        constexpr int kInvertBisectionIterations = 60;

        void ensure_parent_dir(const std::filesystem::path& path) {
            if (!path.parent_path().empty()) {
                std::filesystem::create_directories(path.parent_path());
            }
        }

        double shape_factor_arg(double u, double e) {
            return u - e * (u - std::atan(u));
        }

        double single_wheel_peak_force_N(
            double base_mu,
            double fz_N,
            double fz_ref_N,
            double load_sensitivity
        ) {
            if (fz_N <= 0.0) {
                return 0.0;
            }
            return effective_tire_mu(base_mu, fz_N, fz_ref_N, load_sensitivity) * fz_N;
        }

        void write_curve_row(
            std::ofstream& out,
            const char* axle_name,
            const char* mode_name,
            double fz_N,
            double alpha_deg,
            double kappa,
            const TireForceResult& res
        ) {
            out << axle_name << ','
                << mode_name << ','
                << fz_N << ','
                << alpha_deg << ','
                << kappa << ','
                << res.fx_N << ','
                << res.fy_N << ','
                << res.mu_x_eff << ','
                << res.mu_y_eff << ','
                << res.normalized_slip << ','
                << (res.saturated ? 1 : 0) << '\n';
        }
    }

    void validate_pacejka_axle_config(const PacejkaAxleConfig& axle, const std::string& context) {
        if (!std::isfinite(axle.mu_lat) || axle.mu_lat <= 0.0 ||
            !std::isfinite(axle.mu_long_accel) || axle.mu_long_accel <= 0.0 ||
            !std::isfinite(axle.mu_long_brake) || axle.mu_long_brake <= 0.0) {
            throw std::runtime_error(context + ": coeficientes mu deben ser finitos y mayores que 0");
        }
        if (!std::isfinite(axle.load_sensitivity) || axle.load_sensitivity < 0.0) {
            throw std::runtime_error(context + ": load_sensitivity debe ser finito y >= 0");
        }
        if (!std::isfinite(axle.reference_load_N) || axle.reference_load_N < 0.0) {
            throw std::runtime_error(context + ": reference_load_N debe ser finito y >= 0");
        }
        if (!std::isfinite(axle.B_lat) || axle.B_lat <= 0.0 ||
            !std::isfinite(axle.B_long) || axle.B_long <= 0.0) {
            throw std::runtime_error(context + ": B_lat y B_long deben ser finitos y mayores que 0");
        }
        if (!std::isfinite(axle.C_lat) || axle.C_lat <= 1.0 || axle.C_lat >= 2.0 ||
            !std::isfinite(axle.C_long) || axle.C_long <= 1.0 || axle.C_long >= 2.0) {
            throw std::runtime_error(context + ": C_lat y C_long deben estar estrictamente en (1, 2)");
        }
        if (!std::isfinite(axle.E_lat) || axle.E_lat >= 1.0 ||
            !std::isfinite(axle.E_long) || axle.E_long >= 1.0) {
            throw std::runtime_error(context + ": E_lat y E_long deben ser finitos y menores que 1");
        }
    }

    double effective_tire_mu(
        double base_mu,
        double fz_N,
        double fz_ref_N,
        double load_sensitivity
    ) {
        if (load_sensitivity <= 0.0) {
            return base_mu;
        }
        const double scale = std::clamp(
            1.0 - load_sensitivity * (fz_N - fz_ref_N),
            kMinMuScale,
            kMaxMuScale
        );
        return base_mu * scale;
    }

    double magic_formula_peak_slip(double b, double c, double e) {
        if (!std::isfinite(b) || b <= 0.0) {
            throw std::invalid_argument("Magic Formula: B debe ser finito y mayor que 0");
        }
        if (!std::isfinite(c) || c <= 1.0 || c >= 2.0) {
            throw std::invalid_argument("Magic Formula: C debe estar estrictamente en (1, 2)");
        }
        if (!std::isfinite(e) || e >= 1.0) {
            throw std::invalid_argument("Magic Formula: E debe ser finito y menor que 1");
        }
        
    

        const double target = std::tan((0.5 * std::numbers::pi) / c);
        double hi = 1.0;
       for (int i = 0; i < 64 && shape_factor_arg(hi, e) < target; ++i) {
            hi *= 2.0;
        }
        if (shape_factor_arg(hi, e) < target) {
            throw std::runtime_error("Magic Formula: no se pudo acotar el deslizamiento pico");
        }

        double lo = 0.0;
        for (int iter = 0; iter < kPeakBisectionIterations; ++iter) {
            const double mid = 0.5 * (lo + hi);
            if (shape_factor_arg(mid, e) < target) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        return (0.5 * (lo + hi)) / b;
    }

    double magic_formula_unit(double slip, double b, double c, double e) {
        const double bx = b * slip;
        const double phi = shape_factor_arg(bx, e);
        return std::sin(c * std::atan(phi));

    }

    PacejkaAxleModel build_pacejka_axle_model(
        const PacejkaAxleConfig& params,
        double fallback_fz_ref_N
    ) {
        PacejkaAxleModel model{};
        model.params = params;
        if (model.params.reference_load_N <= 0.0) {
            model.params.reference_load_N = fallback_fz_ref_N;
        }
        validate_pacejka_axle_config(model.params, "PacejkaAxleConfig");
        if (!std::isfinite(model.params.reference_load_N) || model.params.reference_load_N <= 0.0) {
            throw std::runtime_error("PacejkaAxleConfig: reference_load_N resuelta debe ser mayor que 0");
        }
        model.alpha_peak_rad = magic_formula_peak_slip(
            model.params.B_lat,
            model.params.C_lat,
            model.params.E_lat
        );
        model.kappa_peak = magic_formula_peak_slip(
            model.params.B_long,
            model.params.C_long,
            model.params.E_long
        );
        return model;

    }

    TireForceResult evaluate_pacejka_combined(
        const PacejkaAxleModel& model,
        double fz_N,
        double alpha_rad,
        double kappa
    ) {
        TireForceResult out{};
        if (fz_N <= 0.0) {
             return out;
        }

        const PacejkaAxleConfig& p = model.params;
        const double mu_x_base = (kappa >= 0.0) ? p.mu_long_accel : p.mu_long_brake;
        out.mu_y_eff = effective_tire_mu(p.mu_lat, fz_N, p.reference_load_N, p.load_sensitivity);
        out.mu_x_eff = effective_tire_mu(mu_x_base, fz_N, p.reference_load_N, p.load_sensitivity);

        const double sx = kappa / model.kappa_peak;
        const double sy = alpha_rad / model.alpha_peak_rad;
        const double s = std::hypot(sx, sy);
        out.normalized_slip = s;
        out.saturated = (s >= 1.0 - 1e-6);

        if (s <= kSlipEps) {
            return out;
        }

        const double  dx = out.mu_x_eff * fz_N;
        const double dy = out.mu_y_eff * fz_N;
        const double fx_pure = dx * magic_formula_unit(s * model.kappa_peak, p.B_long, p.C_long, p.E_long);
        const double fy_pure = dy * magic_formula_unit(s * model.alpha_peak_rad, p.B_lat, p.C_lat, p.E_lat);

        out.fx_N = (sx / s) * fx_pure;
        out.fy_N = (sy / s) * fy_pure;
        return out;
    }

    double pacejka_axle_peak_fy_N(
        const PacejkaAxleModel& model,
        double fz_left_N,
        double fz_right_N
    ) {
        const PacejkaAxleConfig& p = model.params;
        return single_wheel_peak_force_N(p.mu_lat, fz_left_N, p.reference_load_N, p.load_sensitivity) 
        + single_wheel_peak_force_N(p.mu_lat, fz_right_N, p.reference_load_N, p.load_sensitivity);
    }

    double pacejka_axle_peak_fx_N(
        const PacejkaAxleModel& model,
        double fz_left_N,
        double fz_right_N,
        bool is_accel
    ) {
         const PacejkaAxleConfig& p = model.params;
        const double mu_x_base = is_accel ? p.mu_long_accel : p.mu_long_brake;
        return single_wheel_peak_force_N(mu_x_base, fz_left_N, p.reference_load_N, p.load_sensitivity)
        + single_wheel_peak_force_N(mu_x_base, fz_right_N, p.reference_load_N, p.load_sensitivity);
    }

    double pacejka_axle_long_cap_N(
        const PacejkaAxleModel& model,
        double fz_left_N,
        double fz_right_N,
        double fy_req_N,
        bool is_accel
    ) {
        const double fy_abs = std::abs(fy_req_N);
        const double fy_max = pacejka_axle_peak_fy_N(model, fz_left_N, fz_right_N);
        if (fy_abs > kForceEps) {
            if (fy_max <= kForceEps || fy_abs >= fy_max) {
                return 0.0;
            }
        }

        const double ry = (fy_abs <= kForceEps) ? 0.0 : (fy_abs / fy_max);
        const double ellipse = std::sqrt(std::max(0.0, 1.0 - ry * ry));
        return pacejka_axle_peak_fx_N(model, fz_left_N, fz_right_N, is_accel) * ellipse;
    }

    AxleSlipState invert_pacejka_axle_slip(
        const PacejkaAxleModel& model,
        double fz_left_N,
        double fz_right_N,
        double fx_req_N,
        double fy_req_N
    ) {
        AxleSlipState out{};
        const double fx_abs = std::abs(fx_req_N);
        const double fy_abs = std::abs(fy_req_N);
        if (fx_abs <= kForceEps && fy_abs <= kForceEps) {
            return out;
        }

        const bool is_accel = (fx_req_N >= 0.0);
        const double sign_x = is_accel ? 1.0 : -1.0;
        const double sign_y = (fy_req_N >= 0.0) ? 1.0 : -1.0;

        const double dx_max = pacejka_axle_peak_fx_N(model, fz_left_N, fz_right_N, is_accel);
        const double dy_max = pacejka_axle_peak_fy_N(model, fz_left_N, fz_right_N);

        const double rx = (fx_abs <= kForceEps)
            ? 0.0
            : ((dx_max <= kForceEps) ? std::numeric_limits<double>::infinity() : (fx_abs / dx_max));
        const double ry = (fy_abs <= kForceEps)
            ? 0.0
            : ((dy_max <= kForceEps) ? std::numeric_limits<double>::infinity() : (fy_abs / dy_max));

        const double util = std::hypot(rx, ry);
        if (!std::isfinite(util) || util >= 1.0 - 1e-12) {
            double ux = 0.0;
            double uy = 0.0;
            if (!std::isfinite(util)) {
                if (std::isinf(rx) && !std::isinf(ry)) {
                    ux = 1.0;
                } else if (!std::isinf(rx) && std::isinf(ry)) {
                    uy = 1.0;
                } else {
                    ux = std::sqrt(0.5);
                    uy = std::sqrt(0.5);
                }
            } else {
                ux = rx / util;
                uy = ry / util;
            }

            out.kappa = sign_x * ux * model.kappa_peak;
            out.alpha_rad = sign_y * uy * model.alpha_peak_rad;
            out.alpha_deg = out.alpha_rad * kRadToDeg;
            out.normalized_slip = 1.0;
            out.saturated = true;
            return out;
        }

        const PacejkaAxleConfig& p = model.params;
        double lo = 0.0;
        double hi = 1.0;
        for (int iter = 0; iter < kInvertBisectionIterations; ++iter) {
            const double mid = 0.5 * (lo + hi);
            if (mid <= 1e-15) {
                lo = mid;
                continue;
            }

            double g = 0.0;
            bool too_small = false;
            if (rx > 0.0) {
                const double fx_u = magic_formula_unit(mid * model.kappa_peak, p.B_long, p.C_long, p.E_long);
                if (fx_u <= 1e-15) {
                    too_small = true;
                } else {
                    const double term = rx / fx_u;
                    g += term * term;
                }
            }

            if (!too_small && ry > 0.0) {
                const double fy_u = magic_formula_unit(mid * model.alpha_peak_rad, p.B_lat, p.C_lat, p.E_lat);
                if (fy_u <= 1e-15) {
                    too_small = true;
                } else {
                    const double term = ry / fy_u;
                    g += term * term;
                }
            }

            if (too_small || g > 1.0) {
                lo = mid;
            } else {
                hi = mid;
            }
        }

        const double s = hi;

        const double fx_u = (rx > 0.0)
            ? magic_formula_unit(s * model.kappa_peak, p.B_long, p.C_long, p.E_long)
            : 1.0;
        const double fy_u = (ry > 0.0)
            ? magic_formula_unit(s * model.alpha_peak_rad, p.B_lat, p.C_lat, p.E_lat)
            : 1.0;

        const double sx_abs = (rx > 0.0 && fx_u > 1e-15) ? std::min(1.0, rx / fx_u) * s : 0.0;
        const double sy_abs = (ry > 0.0 && fy_u > 1e-15) ? std::min(1.0, ry / fy_u) * s : 0.0;

        out.kappa = sign_x * sx_abs * model.kappa_peak;
        out.alpha_rad = sign_y * sy_abs * model.alpha_peak_rad;
        out.alpha_deg = out.alpha_rad * kRadToDeg;
        out.normalized_slip = s;
        out.saturated = (s >= 0.995);
        return out;
        
    }

    void export_tire_curves_csv(
        const std::filesystem::path& path,
        const VehicleConfig& vehicle
    ) {
        if (vehicle.tire_model != TireModelType::PacejkaCombined) {
            throw std::runtime_error("--export-tire-curve requiere tires.model = 'pacejka_combined' en el JSON del vehiculo.");
        }

        ensure_parent_dir(path);
        std::ofstream out(path);
        if (!out.is_open()) {
            throw std::runtime_error("No se pudo crear el CSV de curvas de neumatico: " + path.string());
        }

        const double fz_ref_fallback = 0.25 * vehicle.mass_kg * kGravityMps2;
        const PacejkaAxleModel front_model = build_pacejka_axle_model(vehicle.pacejka_front, fz_ref_fallback);
        const PacejkaAxleModel rear_model = build_pacejka_axle_model(vehicle.pacejka_rear, fz_ref_fallback);

        constexpr std::array<double, 5> kLoadRatios = {0.4, 0.8, 1.0, 1.5, 2.0};
        const std::array<std::pair<const char*, const PacejkaAxleModel*>, 2> axles = {{
            {"front", &front_model},
            {"rear", &rear_model}
        }};

        out << "axle,mode,fz_N,alpha_deg,kappa,fx_N,fy_N,mu_x_eff,mu_y_eff,normalized_slip,saturated\n";
        out << std::fixed << std::setprecision(6);

        for (const auto& [axle_name, model_ptr] : axles) {
            const PacejkaAxleModel& model = *model_ptr;
            for (double ratio : kLoadRatios) {
                const double fz_N = ratio * model.params.reference_load_N;

                for (int i = -40; i <= 40; ++i) {
                    const double alpha_deg = static_cast<double>(i) * 0.5;
                    const TireForceResult res = evaluate_pacejka_combined(
                        model,
                        fz_N,
                        alpha_deg * kDegToRad,
                        0.0
                    );
                    write_curve_row(out, axle_name, "pure_lat", fz_N, alpha_deg, 0.0, res);
                }

                for (int i = -35; i <= 35; ++i) {
                    const double kappa = static_cast<double>(i) * 0.01;
                    const TireForceResult res = evaluate_pacejka_combined(model, fz_N, 0.0, kappa);
                    write_curve_row(out, axle_name, "pure_long", fz_N, 0.0, kappa, res);
                }

                const double kappa_comb = -0.5 * model.kappa_peak;
                for (int i = -40; i <= 40; ++i) {
                    const double alpha_deg = static_cast<double>(i) * 0.5;
                    const TireForceResult res = evaluate_pacejka_combined(
                        model,
                        fz_N,
                        alpha_deg * kDegToRad,
                        kappa_comb
                    );
                    write_curve_row(out, axle_name, "combined_brake_50", fz_N, alpha_deg, kappa_comb, res);
                }
            }
        }

        out.flush();
        if (!out.good()) {
            throw std::runtime_error("Error al escribir el CSV de curvas de neumatico: " + path.string());
        }


    }

    double tire_thermal_grip_factor(
        const TireThermalConfig& cfg,
        double temp_C
    ) {
        if (!cfg.enabled) {
            return 1.0;
        }
        const double half_w = std::max(1e-6, cfg.temp_window_C);
        const double norm = (temp_C - cfg.optimal_temp_C) / half_w;
        const double drop = (1.0 - cfg.min_grip_factor) * norm * norm;
        return std::clamp(1.0 - drop, cfg.min_grip_factor, 1.0);
    }

    double step_axle_temp_C(
        const TireThermalConfig& cfg,
        double temp_C,
        double power_heat_W,
        double speed_mps,
        double dt_s
    ) {
        if (!cfg.enabled || dt_s <= 0.0 || cfg.thermal_capacity_J_per_C <= 0.0) {
            return temp_C;
        }
        const double q_W = std::max(0.0, power_heat_W);
        const double h = cfg.cooling_base_W_per_C + cfg.cooling_speed_W_per_C_mps * std::max(0.0, speed_mps);
        if (h <= 1e-12) {
            return temp_C + (q_W * dt_s) / cfg.thermal_capacity_J_per_C;
        }
        const double t_eq = cfg.ambient_temp_C + q_W / h;
        const double decay = std::exp(-(h * dt_s) / cfg.thermal_capacity_J_per_C);
        return t_eq + (temp_C - t_eq) * decay;
    }
    
}