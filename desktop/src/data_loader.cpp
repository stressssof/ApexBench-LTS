#include "data_loader.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <limits>
#include <map>
#include <unordered_map>

#include <nlohmann/json.hpp>

namespace fs = std::filesystem;

namespace apex {

    namespace {
        std::string strip_cr_and_bom(std::string line) {
            if (line.size() >= 3 &&
                static_cast<unsigned char>(line[0]) == 0xEF &&
                static_cast<unsigned char>(line[1]) == 0xBB &&
                static_cast<unsigned char>(line[2]) == 0xBF) {
                    line.erase(0, 3);
            }
            while (!line.empty() && (line.back() == '\r' || line.back() == '\n')) {
                line.pop_back();
            }
            return line;
        }

        std::string to_lower(std::string s) {
            std::transform(s.begin(), s.end(), s.begin(), [](unsigned char ch) {
                return static_cast<char>(std::tolower(ch));
            });
            return s;
        }

        std::string trim(const std::string& s) {
            std::size_t start = 0;
            while (start < s.size() && std::isspace(static_cast<unsigned char>(s[start]))) {
                ++start;
            }
            std::size_t end = s.size();
            while (end > start && std::isspace(static_cast<unsigned char>(s[end - 1]))) {
                --end;
            }
            return s.substr(start, end - start);
        }

        std::vector<std::string> split_csv_line(const std::string& line) {
            std::vector<std::string> out;
            std::string field;
            bool in_quotes = false;
            for (std::size_t i = 0; i < line.size(); ++i) {
                const char ch = line[i];
                if (ch == '"') {
                    if (in_quotes && i + 1 < line.size() && line[i + 1] == '"') {
                        field.push_back('"');
                        ++i;
                    }else {
                        in_quotes = !in_quotes;
                    }
                } else if (ch == ',' && !in_quotes) {
                    out.push_back(trim(field));
                    field.clear();
                } else {
                    field.push_back(ch);
                }
            }
            out.push_back(trim(field));
            return out;
        }

        double parse_double(const std::vector<std::string>& row, int idx, double fallback = 0.0) {
            if (idx < 0 || static_cast<std::size_t>(idx) >= row.size()) {
                return fallback;
            }
            const std::string& s = row[static_cast<std::size_t>(idx)];
            if (s.empty()) {
                return fallback;
            }
            char* end_ptr = nullptr;
            const double val = std::strtod(s.c_str(), &end_ptr);
            if (end_ptr == s.c_str() || !std::isfinite(val)) {
                return fallback;
            }
            return val;
        }

        std::string parse_string(const std::vector<std::string>& row, int idx, const std::string& fallback = "") {
            if (idx < 0 || static_cast<std::size_t>(idx) >= row.size()) {
                return fallback;
            }
            return row[static_cast<std::size_t>(idx)];
        }

        int find_col(
            const std::unordered_map<std::string, int>& cols,
            std::initializer_list<const char*> names
        ) {
            for (const char* name : names) {
                const auto it = cols.find(name);
                if (it != cols.end()) {
                    return it->second;
                }
            }
            return -1;
        }

        std::string pretty_run_label(const std::string& key) {
            if (key == "pm") return "Point Mass";
            if (key == "baseline") return "Load Transfer Base";
            if (key == "aero") return "Dynamic Aero";
            if (key == "pacejka") return "Pacejka Combined";
            return key;
        }

        std::string normalize_key(const std::string& stem_lower, const std::string& prefix) {
            if (stem_lower == prefix) {
                return "baseline";
            }
            const std::string full_prefix = prefix + "_";
            if (stem_lower.rfind(full_prefix, 0) == 0) {
                const std::string suffix = stem_lower.substr(full_prefix.size());
                return suffix.empty() ? "baseline" : suffix;
            }
            return stem_lower;
        }

        double json_num(const nlohmann::json& obj, const char* key, double fallback = 0.0) {
            if (!obj.is_object() || !obj.contains(key)) {
                return fallback;
            }
            const auto& v = obj[key];
            if (v.is_number()) {
                return v.get<double>();
            }
            return fallback;
        }

        int json_int(const nlohmann::json& obj, const char* key, int fallback = 0) {
            if (!obj.is_object() || !obj.contains(key)) {
                return fallback;
            }
            const auto& v = obj[key];
            if (v.is_number_integer()) {
                return v.get<int>();
            }
            if (v.is_number()) {
                return static_cast<int>(std::llround(v.get<double>()));
            }
            return fallback;
        }

        bool parse_telemetry_csv(const fs::path& path, TelemetryData& out, std::string& err) {
            std::ifstream file(path);
            if (!file.is_open()) {
                err = "Could not open " + path.filename().string();
                return false;
            }

            std::string header_line;
            if (!std::getline(file, header_line)) {
                err = "Empty file: " + path.filename().string();
                return false;
            }

            const auto headers = split_csv_line(strip_cr_and_bom(header_line));
            std::unordered_map<std::string, int> cols;
            for (std::size_t i = 0; i < headers.size(); ++i) {
                cols[headers[i]] = static_cast<int>(i);
            }

            const int c_s = find_col(cols, {"s_m"});
            const int c_t = find_col(cols, {"time_s", "t_s"});
            const int c_x = find_col(cols, {"x_m"});
            const int c_y = find_col(cols, {"y_m"});
            const int c_vmps = find_col(cols, {"v_mps"});
            const int c_vkph = find_col(cols, {"v_kph"});
            const int c_glat = find_col(cols, {"g_lat", "ay_g"});
            const int c_glong = find_col(cols, {"g_long", "ax_g"});
            const int c_gtot = find_col(cols, {"g_total"});
            const int c_fz_fl = find_col(cols, {"fz_fl_N"});
            const int c_fz_fr = find_col(cols, {"fz_fr_N"});
            const int c_fz_rl = find_col(cols, {"fz_rl_N"});
            const int c_fz_rr = find_col(cols, {"fz_rr_N"});
            const int c_df = find_col(cols, {"downforce_N", "aero_downforce_N"});
            const int c_drag = find_col(cols, {"drag_N", "aero_drag_N"});
            const int c_af = find_col(cols, {"alpha_front_deg"});
            const int c_ar = find_col(cols, {"alpha_rear_deg"});
            const int c_kr = find_col(cols, {"kappa_rear", "kappa"});
            const int c_phase = find_col(cols, {"phase"});
            const int c_rpm = find_col(cols, {"rpm"});
            const int c_gear = find_col(cols, {"gear"});
            const int c_power = find_col(cols, {"power_kW"});
            const int c_energy = find_col(cols, {"energy_kWh"});
            const int c_bank = find_col(cols, {"banking_deg"});
            const int c_grade = find_col(cols, {"grade_deg"});
            const int c_elev = find_col(cols, {"elevation_m"});
            const int c_tt_f = find_col(cols, {"tire_temp_front_C"});
            const int c_tt_r = find_col(cols, {"tire_temp_rear_C"});
            const int c_tg_f = find_col(cols, {"tire_grip_front_mult"});
            const int c_tg_r = find_col(cols, {"tire_grip_rear_mult"});

            if (c_s < 0 || (c_vmps < 0 && c_vkph < 0)) {
                err = "Missing required columns (s_m, v_mps/v_kph) in " + path.filename().string();
                return false;
            }

            TelemetryData data{};
            data.column_count = headers.size();
            data.has_wheel_loads = (c_fz_fl >= 0 && c_fz_fr >= 0 && c_fz_rl >= 0 && c_fz_rr >= 0);
            data.has_aero = (c_df >= 0 || c_drag >= 0);
            data.has_pacejka = (c_af >= 0 || c_ar >= 0 || c_kr >= 0);
            data.has_drivetrain = (c_rpm >= 0 || c_gear >= 0 || c_power >= 0 || c_energy >= 0);
            data.has_track_profile = (c_bank >= 0 || c_grade >= 0 || c_elev >= 0);
            data.has_tire_thermal = (c_tt_f >= 0 || c_tt_r >= 0 || c_tg_f >= 0 || c_tg_r >= 0);

            std::string line;
            while (std::getline(file, line)) {
                line = strip_cr_and_bom(line);
                if (line.empty()) {
                    continue;
                }
                const auto row = split_csv_line(line);
                if (row.size() < 2) {
                    continue;
                }

                const double s = parse_double(row, c_s);
                const double v_mps = (c_vmps >= 0) ? parse_double(row, c_vmps) : (parse_double(row, c_vkph) / 3.6);
                const double v_kph = (c_vkph >= 0) ? parse_double(row, c_vkph) : (v_mps * 3.6);
                const double glat = parse_double(row, c_glat);
                const double glong = parse_double(row, c_glong);
                const double gtot = (c_gtot >= 0) ? parse_double(row, c_gtot) : std::hypot(glat, glong);
                const double bank = parse_double(row, c_bank);
                const double grade = parse_double(row, c_grade);
                const double elev = parse_double(row, c_elev);
                const double tt_f = parse_double(row, c_tt_f);
                const double tt_r = parse_double(row, c_tt_r);
                const double tg_f = (c_tg_f >= 0) ? parse_double(row, c_tg_f) : 1.0;
                const double tg_r = (c_tg_r >= 0) ? parse_double(row, c_tg_r) : 1.0;

                if (std::abs(grade) > 1e-6 || std::abs(elev) > 1e-6) {
                    data.has_elevation = true;
                }
                if (std::abs(tt_f) > 1e-6 || std::abs(tt_r) > 1e-6 || std::abs(tg_f - 1.0) > 1e-6 || std::abs(tg_r - 1.0) > 1e-6) {
                    data.tire_thermal_active = true;
                }

                data.s_m.push_back(s);
                data.x_m.push_back(parse_double(row, c_x));
                data.y_m.push_back(parse_double(row, c_y));
                data.v_mps.push_back(v_mps);
                data.v_kph.push_back(v_kph);
                data.g_lat.push_back(glat);
                data.g_long.push_back(glong);
                data.g_total.push_back(gtot);
                data.fz_fl_N.push_back(parse_double(row, c_fz_fl));
                data.fz_fr_N.push_back(parse_double(row, c_fz_fr));
                data.fz_rl_N.push_back(parse_double(row, c_fz_rl));
                data.fz_rr_N.push_back(parse_double(row, c_fz_rr));
                data.downforce_N.push_back(parse_double(row, c_df));
                data.drag_N.push_back(parse_double(row, c_drag));
                data.alpha_front_deg.push_back(parse_double(row, c_af));
                data.alpha_rear_deg.push_back(parse_double(row, c_ar));
                data.kappa_rear.push_back(parse_double(row, c_kr));
                data.phase.push_back(parse_string(row, c_phase, "corner_limit"));
                data.rpm.push_back(parse_double(row, c_rpm));
                data.gear.push_back(parse_double(row, c_gear));
                data.power_kW.push_back(parse_double(row, c_power));
                data.energy_kWh.push_back(parse_double(row, c_energy));
                data.banking_deg.push_back(bank);
                data.grade_deg.push_back(grade);
                data.elevation_m.push_back(elev);
                data.tire_temp_front_C.push_back(tt_f);
                data.tire_temp_rear_C.push_back(tt_r);
                data.tire_grip_front_mult.push_back(tg_f);
                data.tire_grip_rear_mult.push_back(tg_r);

                if (c_t >= 0) {
                    data.time_s.push_back(parse_double(row, c_t));
                } else if (data.time_s.empty()) {
                    data.time_s.push_back(0.0);
                } else {
                    const std::size_t idx = data.s_m.size() - 1;
                    const double ds = data.s_m[idx] - data.s_m[idx - 1];
                    const double v_avg = std::max(0.1, 0.5 * (data.v_mps[idx] + data.v_mps[idx - 1]));
                    data.time_s.push_back(data.time_s.back() + std::max(0.0, ds) / v_avg);
                }
            }

            if (data.empty()) {
                err = "No data rows found in " + path.filename().string();
                return false;
            }

            data.total_length_m = data.s_m.back();
            data.lap_time_s = data.time_s.back();
            out = std::move(data);
            return true;
        }

        bool parse_summary_json(const fs::path& path, RunSummary& out, std::string& err) {
            std::ifstream file(path);
            if (!file.is_open()) {
                err = "Could not open " + path.filename().string();
                return false;
            }

            const nlohmann::json root = nlohmann::json::parse(file, nullptr, false);
            if (root.is_discarded() || !root.is_object()) {
                err = "Invalid JSON in " + path.filename().string();
                return false;
            }

            const nlohmann::json& sim = (root.contains("simulation") && root["simulation"].is_object()) ? root["simulation"] : root;

            RunSummary s{};
            s.loaded = true;
            if (root.contains("vehicle") && root["vehicle"].is_object() && root["vehicle"].contains("name")) {
                s.vehicle_name = root["vehicle"]["name"].get<std::string>();
            }
            if (root.contains("track") && root["track"].is_object() && root["track"].contains("name")) {
                s.track_name = root["track"]["name"].get<std::string>();
            }
            s.lap_time_s = json_num(sim, "lap_time_s", json_num(root, "lap_time_s"));
            s.min_speed_kph = json_num(sim, "min_speed_kph", json_num(sim, "min_speed_mps") * 3.6);
            s.avg_speed_kph = json_num(sim, "avg_speed_kph", json_num(sim, "avg_speed_mps") * 3.6);
            s.max_speed_kph = json_num(sim, "max_speed_kph", json_num(sim, "max_speed_mps") * 3.6);
            s.peak_lat_g = json_num(sim, "peak_lat_g");
            s.peak_accel_g = json_num(sim, "peak_accel_g");
            s.peak_brake_g = json_num(sim, "peak_brake_g");
            s.wheel_lift_events = json_int(sim, "wheel_lift_events");
            s.understeer_limit_fraction = json_num(sim, "understeer_limit_fraction");
            s.oversteer_limit_fraction = json_num(sim, "oversteer_limit_fraction");
            s.max_aero_iterations = json_int(sim, "max_aero_iterations");
            s.aero_non_converged_events = json_int(sim, "aero_non_converged_events");
            s.max_abs_alpha_front_deg = json_num(sim, "max_abs_alpha_front_deg");
            s.max_abs_alpha_rear_deg = json_num(sim, "max_abs_alpha_rear_deg");
            s.max_abs_kappa = json_num(sim, "max_abs_kappa");
            s.tire_saturated_events = json_int(sim, "tire_saturated_events");
            s.total_energy_kWh = json_num(sim, "total_energy_kWh");
            s.fuel_used_L = json_num(sim, "fuel_used_L");
            s.peak_rpm = json_num(sim, "peak_rpm");
            s.max_gear_used = json_int(sim, "max_gear_used");
            s.final_tire_temp_front_C = json_num(sim, "final_tire_temp_front_C");
            s.final_tire_temp_rear_C = json_num(sim, "final_tire_temp_rear_C");
            s.peak_tire_temp_front_C = json_num(sim, "peak_tire_temp_front_C");
            s.peak_tire_temp_rear_C = json_num(sim, "peak_tire_temp_rear_C");
            s.avg_tire_temp_front_C = json_num(sim, "avg_tire_temp_front_C");
            s.avg_tire_temp_rear_C = json_num(sim, "avg_tire_temp_rear_C");
            s.has_tire_thermal = (std::abs(s.final_tire_temp_front_C) > 1e-6 || std::abs(s.final_tire_temp_rear_C) > 1e-6 || std::abs(s.peak_tire_temp_front_C) > 1e-6 || std::abs(s.peak_tire_temp_rear_C) > 1e-6);


            out = std::move(s);
            return true;
        }

        bool parse_tire_curves_csv(const fs::path& path, std::vector<TireCurvePoint>& out, std::string& err) {
            std::ifstream file(path);
            if (!file.is_open()) {
                err = "Could not open " + path.filename().string();
                return false;
            }

            std::string header_line;
            if (!std::getline(file, header_line)) {
                err = "Empty file: " + path.filename().string();
                return false;
            }

            const auto headers = split_csv_line(strip_cr_and_bom(header_line));
            std::unordered_map<std::string, int> cols;
            for (std::size_t i = 0; i < headers.size(); ++i) {
                cols[headers[i]] = static_cast<int>(i);
            }

            const int c_axle = find_col(cols, {"axle"});
            const int c_mode = find_col(cols, {"mode"});
            const int c_fz = find_col(cols, {"fz_N"});
            const int c_alpha = find_col(cols, {"alpha_deg"});
            const int c_kappa = find_col(cols, {"kappa"});
            const int c_fx = find_col(cols, {"fx_N"});
            const int c_fy = find_col(cols, {"fy_N"});

            if (c_fz < 0 || (c_fx < 0 && c_fy < 0)) {
                err = "Unrecognized tire curve header in " + path.filename().string();
                return false;
            }

            std::vector<TireCurvePoint> pts;
            std::string line;
            while (std::getline(file, line)) {
                line = strip_cr_and_bom(line);
                if (line.empty()) {
                    continue;
                }
                const auto row = split_csv_line(line);
                TireCurvePoint pt{};
                pt.axle = parse_string(row, c_axle, "front");
                pt.mode = parse_string(row, c_mode, "pure");
                pt.fz_N = parse_double(row, c_fz);
                pt.alpha_deg = parse_double(row, c_alpha);
                pt.kappa = parse_double(row, c_kappa);
                pt.fx_N = parse_double(row, c_fx);
                pt.fy_N = parse_double(row, c_fy);
                pts.push_back(std::move(pt));
            }

            out = std::move(pts);
            return true;
        }
    }

    SessionData load_session_from_dir(const std::string& dir_path) {
        SessionData session{};
        session.output_dir = dir_path;

        std::error_code ec;
        if (!fs::exists(dir_path, ec) || !fs::is_directory(dir_path, ec)) {
            session.errors.push_back("Output directory not found: " + dir_path);
            return session;
        }

        std::map<std::string, RunEntry> run_map;

        std::vector<fs::path> entries;
        for (const auto& entry : fs::directory_iterator(dir_path, ec)) {
            if (entry.is_regular_file()) {
                entries.push_back(entry.path());
            }
        }
        std::sort(entries.begin(), entries.end());

        for (const auto& path : entries) {
            const std::string stem = to_lower(path.stem().string());
            const std::string ext = to_lower(path.extension().string());

            if (ext == ".csv" && (stem == "telemetry" || stem.rfind("telemetry_", 0) == 0)) {
                const std::string key = normalize_key(stem, "telemetry");
                RunEntry& run = run_map[key];
                run.key = key;
                run.label = pretty_run_label(key);
                std::string err;
                if (parse_telemetry_csv(path, run.telemetry, err)) {
                    run.telemetry_file = path.filename().string();
                } else {
                    session.errors.push_back(err);
                }
            } else if (ext == ".json" && (stem == "summary" || stem.rfind("summary_", 0) == 0)) {
                const std::string key = normalize_key(stem, "summary");
                RunEntry& run = run_map[key];
                run.key = key;
                run.label = pretty_run_label(key);
                std::string err;
                if (parse_summary_json(path, run.summary, err)) {
                    run.summary_file = path.filename().string();
                } else {
                    session.errors.push_back(err);
                }
            } else if (ext == ".csv" && stem.rfind("tire_curves", 0) == 0) {
                std::string err;
                std::vector<TireCurvePoint> pts;
                if (parse_tire_curves_csv(path, pts, err)) {
                    session.tire_curves = std::move(pts);
                    session.tire_curves_file = path.filename().string();
                } else {
                    session.errors.push_back(err);
                }
            }
        }

        for (auto& [key, run] : run_map) {
            if (!run.telemetry.empty()) {
                session.runs.push_back(std::move(run));
            }
        }

        const auto rank = [](const std::string& k) {
            if (k == "pm") return 0;
            if (k == "baseline") return 1;
            if (k == "aero") return 2;
            if (k == "pacejka") return 3;
            return 4;
        };

        std::sort(session.runs.begin(), session.runs.end(), [&](const RunEntry& a, const RunEntry& b) {
            const int ra = rank(a.key);
            const int rb = rank(b.key);
            return (ra != rb) ? (ra < rb) : (a.label < b.label);
        });

        return session;
    }

    std::size_t find_nearest_index(const std::vector<double>& s_m, double target_s) {
        if (s_m.empty()) {
            return 0;
        }
        const auto it = std::lower_bound(s_m.begin(), s_m.end(), target_s);
        if (it == s_m.begin()) {
            return 0;
        }
        if (it == s_m.end()) {
            return s_m.size() - 1;
        }
        const std::size_t hi = static_cast<std::size_t>(it - s_m.begin());
        const std::size_t lo = hi - 1;
        return (std::abs(s_m[lo] - target_s) <= std::abs(s_m[hi] - target_s)) ? lo : hi;
    }

    double interpolate_at_distance(
        const std::vector<double>& s_m,
        const std::vector<double>& values,
        double target_s
    ) {
        if (s_m.empty() || values.empty()) {
            return 0.0;
        }
        const std::size_t n = std::min(s_m.size(), values.size());
        if (target_s <= s_m.front()) {
            return values.front();
        }
        if (target_s >= s_m[n - 1]) {
            return values[n - 1];
        }
        const auto it = std::lower_bound(s_m.begin(), s_m.begin() + static_cast<std::ptrdiff_t>(n), target_s);
        const std::size_t hi = static_cast<std::size_t>(it - s_m.begin());
        const std::size_t lo = hi - 1;
        const double ds = s_m[hi] - s_m[lo];
        if (ds <= 1e-12) {
            return values[hi];
        }
        const double t = (target_s - s_m[lo]) / ds;
        return values[lo] + (values[hi] - values[lo]) * t;
    }

    std::size_t find_nearest_2d(
        const std::vector<double>& xs,
        const std::vector<double>& ys,
        double tx,
        double ty
    ) {
        const std::size_t n = std::min(xs.size(), ys.size());
        if (n == 0) {
            return 0;
        }
        std::size_t best_idx = 0;
        double best_d2 = std::numeric_limits<double>::max();
        for (std::size_t i = 0; i < n; ++i) {
            const double dx = xs[i] - tx;
            const double dy = ys[i] - ty;
            const double d2 = dx * dx + dy * dy;
            if (d2 < best_d2) {
                best_d2 = d2;
                best_idx = i;
            }
        }
        return best_idx;
    }

    LapComparison compare_laps(const TelemetryData& ref, const TelemetryData& cand) {
        LapComparison cmp{};
        if (ref.size() < 2 || cand.size() < 2) {
            return cmp;
        }
        cmp.s_m = cand.s_m;
        cmp.delta_t_s.reserve(cand.size());
        cmp.ref_v_kph.reserve(cand.size());
        double max_abs = 0.0;
        for (std::size_t i = 0; i < cand.size(); ++i) {
            const double s = cand.s_m[i];
            const double ref_t = interpolate_at_distance(ref.s_m, ref.time_s, s);
            const double ref_v = interpolate_at_distance(ref.s_m, ref.v_kph, s);
            const double dt = cand.time_s[i] - ref_t;
            cmp.delta_t_s.push_back(dt);
            cmp.ref_v_kph.push_back(ref_v);
            max_abs = std::max(max_abs, std::abs(dt));
        }
        cmp.max_abs_delta_s = max_abs;
        cmp.total_delta_s = cmp.delta_t_s.back();
        return cmp;
    }
}