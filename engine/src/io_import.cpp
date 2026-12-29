#include "apexbench/track_import.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <limits>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "apexbench/track_io.hpp"

namespace apexbench {

    namespace {

        constexpr double kDegToRad = std::numbers::pi / 180.0;
        constexpr double kRadToDeg = 180.0 / std::numbers::pi;
        constexpr double kWgs84A = 6378137.0;
        constexpr double kWgs84F = 1.0 / 298.257223563;
        constexpr double kWgs84E2 = kWgs84F * (2.0 - kWgs84F);
        constexpr double kDupPointEpsM = 1e-4;
        constexpr double kClosedDupEndM = 1e-2;

        struct RawCsvParsed {
            std::vector<ImportPointXY> points;
            ImportFormat format = ImportFormat::XyCsv;
            bool has_grip = false;
        };

        struct RawGpxParsed {
            std::vector<ImportPointXY> points;
            std::string name;
        };

        struct SegmentRun {
            SegmentType type = SegmentType::Straight;
            double length_m = 0.0;
            double signed_angle_rad = 0.0;
            double grip_weighted_sum = 0.0;
        };

        std::string strip_bom_and_cr(std::string s) {
            if (s.size() >= 3 && static_cast<unsigned char>(s[0]) == 0xEF && static_cast<unsigned char>(s[1]) == 0xBB && static_cast<unsigned char>(s[2]) == 0xBF) {
                s.erase(0, 3);
            }
            while (!s.empty() && (s.back() == '\r' || s.back() == '\n')) {
                s.pop_back();
            }
            return s;
        }

        std::string trim(std::string_view sv) {
            std::size_t start = 0;
            while (start < sv.size() && std::isspace(static_cast<unsigned char>(sv[start]))) {
                ++start;
            }
            std::size_t end = sv.size();
            while (end > start && std::isspace(static_cast<unsigned char>(sv[end - 1]))) {
                --end;
            }
            return std::string(sv.substr(start, end - start));
        }

        std::string to_lower(std::string s) {
            std::transform(s.begin(), s.end(), s.begin(), [](unsigned char ch) {
                return static_cast<char>(std::tolower(ch));
            });
            return s;
        }

        bool parse_strict_double(std::string_view sv, double& out) {
            const std::string t = trim(sv);
            if (t.empty()) {
                return false;
            }
            char* end_ptr = nullptr;
            const double val = std::strtod(t.c_str(), &end_ptr);
            if (end_ptr == t.c_str() || *end_ptr != '\0' || !std::isfinite(val)) {
                return false;
            }
            out = val;
            return true;
        }

        char detect_delimiter(const std::string& line) {
            std::size_t commas = 0;
            std::size_t semis = 0;
            std::size_t tabs = 0;
            bool in_quotes = false;
            for (const char ch : line) {
                if (ch == '"') {
                    in_quotes = !in_quotes;
                } else if (!in_quotes) {
                    if (ch == ',') ++commas;
                    else if (ch == ';') ++semis;
                    else if (ch == '\t') ++tabs;
                }
            }
            if (semis > commas && semis >= tabs) return ';';
            if (tabs > commas && tabs > semis) return '\t';
            return ',';
        }

        std::vector<std::string> split_delimited_line(const std::string& line, char delim) {
            std::vector<std::string> out;
            std::string field;
            bool in_quotes = false;
            for (std::size_t i = 0; i < line.size(); ++i) {
                const char ch = line[i];
                if (ch == '"') {
                    if (in_quotes && i + 1 < line.size() && line[i + 1] == '"') {
                        field.push_back('"');
                        ++i;
                    } else {
                        in_quotes = !in_quotes;
                    }
                } else if (ch == delim && !in_quotes) {
                    out.push_back(trim(field));
                    field.clear();
                } else {
                    field.push_back(ch);
                }
            }
            out.push_back(trim(field));
            return out;
        }

        int find_header_col(
            const std::vector<std::string>& lower_headers,
            std::initializer_list<std::string_view> candidates
        ) {
            for (std::size_t i = 0; i < lower_headers.size(); ++i) {
                for (const std::string_view cand : candidates) {
                    if (lower_headers[i] == cand) {
                        return static_cast<int>(i);
                    }
                }
            }
            return -1;
        }

        std::string decode_xml_entities(std::string_view sv) {
            std::string out;
            out.reserve(sv.size());
            std::size_t i = 0;
            while (i < sv.size()) {
                if (sv[i] == '&') {
                    const std::size_t semi = sv.find(';', i + 1);
                    if (semi != std::string_view::npos) {
                        const std::string_view ent = sv.substr(i + 1, semi - i - 1);
                        if (ent == "amp") { out.push_back('&'); i = semi + 1; continue; }
                        if (ent == "lt") { out.push_back('<'); i = semi + 1; continue; }
                        if (ent == "gt") { out.push_back('>'); i = semi + 1; continue; }
                        if (ent == "quot") { out.push_back('"'); i = semi + 1; continue; }
                        if (ent == "apos") { out.push_back('\''); i = semi + 1; continue; }
                    }
                }
                out.push_back(sv[i]);
                ++i;
            }
            return out;
        }

        std::string strip_xml_comments(const std::string& xml) {
            std::string out;
            out.reserve(xml.size());
            std::size_t pos = 0;
            while (pos < xml.size()) {
                const std::size_t open = xml.find("<!--", pos);
                if (open == std::string::npos) {
                    out.append(xml, pos, xml.size() - pos);
                    break;
                }
                out.append(xml, pos, open - pos);
                const std::size_t close = xml.find("-->", open + 4);
                if (close == std::string::npos) {
                    throw std::runtime_error("GPX: comentario XML sin cerrar");
                }
                pos = close + 3;
            }
            return out;
        }

        std::string extract_xml_tag_text(const std::string& xml, std::string_view tag_name) {
            const std::string open_tok = "<" + std::string(tag_name) + ">";
            const std::string close_tok = "</" + std::string(tag_name) + ">";
            const std::size_t start = xml.find(open_tok);
            if (start == std::string::npos) {
                return {};
            }
            const std::size_t content_start = start + open_tok.size();
            const std::size_t end = xml.find(close_tok, content_start);
            if (end == std::string::npos) {
                return {};
            }
            return trim(decode_xml_entities(std::string_view(xml).substr(content_start, end - content_start)));
        }

        bool extract_xml_attr(std::string_view tag_body, std::string_view attr_name, std::string& out) {
            std::size_t pos = 0;
            while (pos < tag_body.size()) {
                const std::size_t found = tag_body.find(attr_name, pos);
                if (found == std::string_view::npos) {
                    return false;
                }
                const bool prev_ok = (found == 0) || std::isspace(static_cast<unsigned char>(tag_body[found - 1]));
                std::size_t cur = found + attr_name.size();
                if (!prev_ok) {
                    pos = found + 1;
                    continue;
                }
                while (cur < tag_body.size() && std::isspace(static_cast<unsigned char>(tag_body[cur]))) {
                    ++cur;
                }
                if (cur >= tag_body.size() || tag_body[cur] != '=') {
                    pos = found + 1;
                    continue;
                }
                ++cur;
                while (cur < tag_body.size() && std::isspace(static_cast<unsigned char>(tag_body[cur]))) {
                    ++cur;
                }
                if (cur >= tag_body.size() || (tag_body[cur] != '"' && tag_body[cur] != '\'')) {
                    return false;
                }
                const char quote = tag_body[cur++];
                const std::size_t val_end = tag_body.find(quote, cur);
                if (val_end == std::string_view::npos) {
                    return false;
                }
                out = std::string(tag_body.substr(cur, val_end - cur));
                return true;
            }
            return false;
        }

        std::vector<ImportPointXY> extract_gpx_points_by_tag(
            const std::string& xml,
            std::string_view tag_name,
            double default_grip
        ) {
            struct LatLon {
                double lat = 0.0;
                double lon = 0.0;
            };
            std::vector<LatLon> raw;
            const std::string needle = "<" + std::string(tag_name);
            std::size_t pos = 0;

            while (pos < xml.size()) {
                const std::size_t start = xml.find(needle, pos);
                if (start == std::string::npos) {
                    break;
                }
                const std::size_t after_name = start + needle.size();
                if (after_name >= xml.size() || !std::isspace(static_cast<unsigned char>(xml[after_name]))) {
                    pos = after_name;
                    continue;
                }
                const std::size_t end = xml.find('>', after_name);
                if (end == std::string::npos) {
                    throw std::runtime_error("GPX: etiqueta <" + std::string(tag_name) + "> sin cerrar");
                }
                const std::string_view attrs(xml.data() + after_name, end - after_name);
                std::string lat_s;
                std::string lon_s;
                if (!extract_xml_attr(attrs, "lat", lat_s) || !extract_xml_attr(attrs, "lon", lon_s)) {
                    throw std::runtime_error("GPX: <" + std::string(tag_name) + "> sin atributos lat/lon validos");
                }
                double lat = 0.0;
                double lon = 0.0;
                if (!parse_strict_double(lat_s, lat) || !parse_strict_double(lon_s, lon)) {
                    throw std::runtime_error("GPX: lat/lon no numerico en <" + std::string(tag_name) + ">");
                }
                if (lat < -90.0 || lat > 90.0 || lon < -180.0 || lon > 180.0) {
                    throw std::runtime_error("GPX: coordenada lat/lon fuera de rango valido");
                }
                raw.push_back({lat, lon});
                pos = end + 1;
            }

            std::vector<ImportPointXY> out;
            out.reserve(raw.size());
            if (!raw.empty()) {
                const double lat0 = raw.front().lat;
                const double lon0 = raw.front().lon;
                for (const LatLon& p : raw) {
                    double x = 0.0;
                    double y = 0.0;
                    latlon_to_local_xy_wgs84(p.lat, p.lon, lat0, lon0, x, y);
                    out.push_back({x, y, default_grip});
                }
            }
            return out;
        }

        RawGpxParsed load_raw_gpx(const std::filesystem::path& path, double default_grip) {
            std::ifstream file(path);
            if (!file.is_open()) {
                throw std::runtime_error("No se pudo abrir GPX: " + path.string());
            }
            std::ostringstream oss;
            oss << file.rdbuf();
            const std::string clean_xml = strip_xml_comments(strip_bom_and_cr(oss.str()));

            RawGpxParsed parsed{};
            const std::size_t trk_pos = clean_xml.find("<trk>");
            if (trk_pos != std::string::npos) {
                parsed.name = extract_xml_tag_text(clean_xml.substr(trk_pos), "name");
            }
            if (parsed.name.empty()) {
                parsed.name = extract_xml_tag_text(clean_xml, "name");
            }

            parsed.points = extract_gpx_points_by_tag(clean_xml, "trkpt", default_grip);
            if (parsed.points.empty()) {
                parsed.points = extract_gpx_points_by_tag(clean_xml, "rtept", default_grip);
            }
            if (parsed.points.empty()) {
                throw std::runtime_error(path.string() + ": GPX sin puntos <trkpt> ni <rtept>");
            }
            return parsed;
        }

        RawCsvParsed load_raw_csv(
            const std::filesystem::path& path,
            ImportFormat requested_format,
            double default_grip
        ) {
            std::ifstream file(path);
            if (!file.is_open()) {
                throw std::runtime_error("No se pudo abrir CSV: " + path.string());
            }
            
            std::string first_line;
            bool found_first = false;
            std::size_t line_no = 0;
            while (std::getline(file, first_line)) {
                ++line_no;
                first_line = strip_bom_and_cr(first_line);
                const std::string t = trim(first_line);
                if (t.empty() || t.front() == '#') {
                    continue;
                }
                first_line = t;
                found_first = true;
                break;
            }
            if (!found_first) {
                throw std::runtime_error(path.string() + ": CSV vacio");
            }

            const char delim = detect_delimiter(first_line);
            const std::vector<std::string> first_fields = split_delimited_line(first_line, delim);
            if (first_fields.size() < 2) {
                throw std::runtime_error(path.string() + ": se requieren al menos 2 columnas");
            }

            double probe0 = 0.0;
            double probe1 = 0.0;
            const bool has_header = !(parse_strict_double(first_fields[0], probe0) && parse_strict_double(first_fields[1], probe1));

            int col_a = 0;
            int col_b = 1;
            int col_grip = -1;
            ImportFormat fmt = (requested_format == ImportFormat::GpsCsv)
                ? ImportFormat::GpsCsv
                : ImportFormat::XyCsv;

            if (has_header) {
                std::vector<std::string> lower_headers;
                lower_headers.reserve(first_fields.size());
                for (const std::string& h : first_fields) {
                    lower_headers.push_back(to_lower(h));
                }

                const int c_lat = find_header_col(lower_headers, {"lat", "lat_deg", "latitude", "gps_lat"});
                const int c_lon = find_header_col(lower_headers, {"lon", "lng", "long", "lon_deg", "longitude", "gps_lon"});
                const int c_x = find_header_col(lower_headers, {"x", "x_m", "east", "east_m", "easting"});
                const int c_y = find_header_col(lower_headers, {"y", "y_m", "north", "north_m", "northing"});
                col_grip = find_header_col(lower_headers, {"grip_scale", "grip"});
                
                if (requested_format == ImportFormat::GpsCsv) {
                    if (c_lat < 0 || c_lon < 0) {
                        throw std::runtime_error(path.string() + ": cabecera CSV sin columnas lat/lon reconocidas");
                    }
                    fmt = ImportFormat::GpsCsv;
                    col_a = c_lat;
                    col_b = c_lon;
                }  else if (requested_format == ImportFormat::XyCsv) {
                    if (c_x < 0 || c_y < 0) {
                        throw std::runtime_error(path.string() + ": cabecera CSV sin columnas x/y reconocidas");
                    } 
                    fmt = ImportFormat::XyCsv;
                    col_a = c_x;
                    col_b = c_y;
                } else {
                    if (c_lat >= 0 && c_lon >= 0) {
                        fmt = ImportFormat::GpsCsv;
                        col_a = c_lat;
                        col_b = c_lon;
                    } else if (c_x >= 0 && c_y >= 0) {
                        fmt = ImportFormat::XyCsv;
                        col_a = c_x;
                        col_b = c_y;
                    } else {
                        throw std::runtime_error(
                            path.string() + ": cabecera CSV no reconocida (use x_m,y_m o lat_deg,lon_deg)"
                        );
                    }
                }
            }

            std::vector<std::pair<double, double>> raw_pairs;
            std::vector<double> raw_grips;

            auto ingest_row = [&](const std::vector<std::string>& row, std::size_t row_line) {
                const int max_req = std::max(col_a, col_b);
                if (static_cast<int>(row.size()) <= max_req) {
                    throw std::runtime_error(
                        path.string() + " linea " + std::to_string(row_line) + ": columnas insuficientes"
                    );
                }
                double a = 0.0;
                double b = 0.0;
                if (!parse_strict_double(row[static_cast<std::size_t>(col_a)], a) || !parse_strict_double(row[static_cast<std::size_t>(col_b)], b)) {
                    throw std::runtime_error(
                        path.string() + " linea " + std::to_string(row_line) + ": coordenada numerica invalida"
                    );
                }
                if (fmt == ImportFormat::GpsCsv && (a < -90.0 || a > 90.0 || b < -180.0 || b > 180.0)) {
                    throw std::runtime_error(
                        path.string() + " linea " + std::to_string(row_line) + ": lat/lon fuera de rango"
                    );
                }
                double g = default_grip;
                if (col_grip >= 0 && static_cast<int>(row.size()) > col_grip && !row[static_cast<std::size_t>(col_grip)].empty()) {
                    if (!parse_strict_double(row[static_cast<std::size_t>(col_grip)], g) || g <= 0.0) {
                        throw std::runtime_error(
                            path.string() + " linea " + std::to_string(row_line) + ": grip_scale invalido"
                        );
                    }
                }
                raw_pairs.emplace_back(a, b);
                raw_grips.push_back(g);
            };

            if (!has_header) {
                ingest_row(first_fields, line_no);
            }

            std::string line;
            while (std::getline(file, line)) {
                ++line_no;
                line = trim(strip_bom_and_cr(line));
                if (line.empty() || line.front() == '#') {
                    continue;
                }
                ingest_row(split_delimited_line(line, delim), line_no);
            }

            if (raw_pairs.size() < 3) {
                throw std::runtime_error(path.string() + ": se requieren al menos 3 puntos validos");
            }

            RawCsvParsed out{};
            out.format = fmt;
            out.has_grip = (col_grip >= 0);
            out.points.reserve(raw_pairs.size());

            if (fmt == ImportFormat::GpsCsv) {
                const double lat0 = raw_pairs.front().first;
                const double lon0 = raw_pairs.front().second;
                for (std::size_t i = 0; i < raw_pairs.size(); ++i) {
                    double x = 0.0;
                    double y = 0.0;
                    latlon_to_local_xy_wgs84(raw_pairs[i].first, raw_pairs[i].second, lat0, lon0, x, y);
                    out.points.push_back({x, y, raw_grips[i]});
                }
            } else {
                for (std::size_t i = 0; i < raw_pairs.size(); ++i) {
                    out.points.push_back({raw_pairs[i].first, raw_pairs[i].second, raw_grips[i]});
                }
            }
            return out;
        }

        std::vector<ImportPointXY> resample_polyline(
            const std::vector<ImportPointXY>& pts,
            bool closed_loop,
            double target_ds_m,
            double& out_total_len_m
        ) {
            const std::size_t edge_count = closed_loop ? pts.size() : (pts.size() - 1);
            std::vector<double> cum_s;
            cum_s.reserve(edge_count + 1);
            cum_s.push_back(0.0);

            for (std::size_t i = 0; i < edge_count; ++i) {
                const ImportPointXY& a = pts[i];
                const ImportPointXY& b = pts[(i + 1) % pts.size()];
                cum_s.push_back(cum_s.back() + std::hypot(b.x_m - a.x_m, b.y_m - a.y_m));
            }
            out_total_len_m = cum_s.back();
            if (!std::isfinite(out_total_len_m) || out_total_len_m < 1.0) {
                throw std::runtime_error("Longitud total del trazado demasiado corta para importar (< 1 m)");
            }

            const std::size_t min_n = closed_loop ? 8 : 3;
            const std::size_t raw_n = static_cast<std::size_t>(std::llround(out_total_len_m / target_ds_m));
            const std::size_t n = std::max(min_n, raw_n);
            const double step_s = closed_loop
                ? (out_total_len_m / static_cast<double>(n))
                : (out_total_len_m / static_cast<double>(n - 1));

            std::vector<ImportPointXY> out;
            out.reserve(n);
            std::size_t seg = 0;
            for (std::size_t k = 0; k < n; ++k) {
                const double s = std::min(out_total_len_m, static_cast<double>(k) * step_s);
                while (seg + 1 < edge_count && cum_s[seg + 1] < s) {
                    ++seg;
                }
                const double ds = cum_s[seg + 1] - cum_s[seg];
                const double t = (ds > 1e-12) ? std::clamp((s - cum_s[seg]) / ds, 0.0, 1.0) : 0.0;
                const ImportPointXY& a = pts[seg];
                const ImportPointXY& b = pts[(seg + 1) % pts.size()];
                out.push_back({
                    a.x_m + (b.x_m - a.x_m) * t,
                    a.y_m + (b.y_m - a.y_m) * t,
                    a.grip_scale + (b.grip_scale - a.grip_scale) * t
                });
            }
            return out;
        }

        std::vector<ImportPointXY> smooth_polyline(
            const std::vector<ImportPointXY>& pts,
            bool closed_loop,
            int window
        ) {
            if (window < 3 || pts.size() < 3) {
                return pts;
            }
            if ((window % 2) == 0) {
                ++window;
            }
            const std::size_t hw = static_cast<std::size_t>(window / 2);
            const std::size_t n = pts.size();
            std::vector<ImportPointXY> out = pts;
            
            for (std::size_t i = 0; i < n; ++i) {
                double sx = 0.0;
                double sy = 0.0;
                std::size_t count = 0;
                if (closed_loop) {
                    for (int off = -static_cast<int>(hw); off <= static_cast<int>(hw); ++off) {
                        const std::size_t idx = static_cast<std::size_t>( (static_cast<std::ptrdiff_t>(i) + off + static_cast<std::ptrdiff_t>(n)) % static_cast<std::ptrdiff_t>(n));
                        sx += pts[idx].x_m;
                        sy += pts[idx].y_m;
                        ++count;
                    }
                } else {
                    if (i == 0 || i + 1 == n) {
                        continue;
                    }
                    const std::size_t w = std::min({hw, i, n - 1 - i});
                    for (std::size_t j = i - w; j <= i + w; ++j) {
                        sx += pts[j].x_m;
                        sy += pts[j].y_m;
                        ++count;
                    }
                }
                if (count > 0) {
                    out[i].x_m = sx / static_cast<double>(count);
                    out[i].y_m = sy / static_cast<double>(count);
                }
            }
            return out;
        }

        void coalesce_runs(std::vector<SegmentRun>& runs) {
            if (runs.size() < 2) {
                return;
            }
            std::vector<SegmentRun> merged;
            merged.reserve(runs.size());
            for (const SegmentRun& r : runs) {
                if (!merged.empty() && merged.back().type == r.type) {
                    merged.back().length_m += r.length_m;
                    merged.back().signed_angle_rad += r.signed_angle_rad;
                    merged.back().grip_weighted_sum += r.grip_weighted_sum;
                } else {
                    merged.push_back(r);
                }  
            }
            runs = std::move(merged);
        }

        void merge_short_runs(std::vector<SegmentRun>& runs, double min_length_m) {
            if (min_length_m <= 0.0) {
                return;
            }
            while (runs.size() > 1) {
                std::size_t best_idx = runs.size();
                double best_len = min_length_m;
                for (std::size_t i = 0; i < runs.size(); ++i) {
                    if (runs[i].length_m < best_len) {
                        best_len = runs[i].length_m;
                        best_idx = i;
                    }
                }
                if (best_idx == runs.size()) {
                    break;
                }

                std::size_t target_idx = 0;
                if (best_idx == 0) {
                    target_idx = 1;
                } else if (best_idx + 1 == runs.size()) {
                    target_idx = best_idx - 1;
                } else {
                    target_idx = (runs[best_idx - 1].length_m >= runs[best_idx + 1].length_m)
                        ? (best_idx - 1)
                        : (best_idx + 1);
                }

                SegmentRun& dst = runs[target_idx];
                const SegmentRun& src = runs[best_idx];
                dst.length_m += src.length_m;
                dst.grip_weighted_sum += src.grip_weighted_sum;
                if (dst.type != SegmentType::Straight && (src.type == SegmentType::Straight || src.type == dst.type)) {
                    dst.signed_angle_rad += src.signed_angle_rad;
                }
                runs.erase(runs.begin() + static_cast<std::ptrdiff_t>(best_idx));
                coalesce_runs(runs);
            }
        }

        std::vector<TrackSegment> build_segments_from_polyline(
            const std::vector<ImportPointXY>& pts,
            const TrackImportOptions& options
        ) {
            const std::size_t n = pts.size();
            const bool closed = options.closed_loop;
            const std::size_t m = closed ? n : (n - 1);

            std::vector<double> edge_len(m, 0.0);
            std::vector<double> edge_h(m, 0.0);
            std::vector<double> edge_grip(m, options.default_grip_scale);
            for (std::size_t i = 0; i < m; ++i) {
                const ImportPointXY& a = pts[i];
                const ImportPointXY& b = pts[(i + 1) % n];
                const double dx = b.x_m - a.x_m;
                const double dy = b.y_m - a.y_m;
                edge_len[i] = std::hypot(dx, dy);
                edge_h[i] = std::atan2(dy, dx);
                edge_grip[i] = std::max(1e-4, 0.5 * (a.grip_scale + b.grip_scale));
            }

            std::vector<double> dtheta(n, 0.0);
            std::vector<double> kappa(n, 0.0);
            for (std::size_t i = 0; i < n; ++i) {
                if (!closed && (i == 0 || i + 1 == n)) {
                    continue;
                }
                const std::size_t prev_e = closed ? ((i + m - 1) % m) : (i - 1);
                const std::size_t curr_e = i % m;
                dtheta[i] = std::remainder(edge_h[curr_e] - edge_h[prev_e], 2.0 * std::numbers::pi);
                const double ds_avg = 0.5 * (edge_len[prev_e] + edge_len[curr_e]);
                if (ds_avg > 1e-12) {
                    kappa[i] = dtheta[i] / ds_avg;
                }
            }

            const double thr = options.curvature_threshold_1pm;
            std::vector<SegmentType> edge_type(m, SegmentType::Straight);
            for (std::size_t e = 0; e < m; ++e) {
                if (!closed && e == 0) {
                    if (kappa[1] > thr) edge_type[e] = SegmentType::LeftCorner;
                    else if (kappa[1] < -thr) edge_type[e] = SegmentType::RightCorner;
                } else if (!closed && e + 1 == m) {
                    if (kappa[m - 1] > thr) edge_type[e] = SegmentType::LeftCorner;
                    else if (kappa[m - 1] < -thr) edge_type[e] = SegmentType::RightCorner;
                } else {
                    const std::size_t v0 = e;
                    const std::size_t v1 = (e + 1) % n;
                    if (kappa[v0] > thr && kappa[v1] > thr) edge_type[e] = SegmentType::LeftCorner;
                    else if (kappa[v0] < -thr && kappa[v1] < -thr) edge_type[e] = SegmentType::RightCorner;
                }
            }

            struct Span {
                std::size_t start = 0;
                std::size_t end = 0;
                SegmentType type = SegmentType::Straight;
            };
            std::vector<Span> spans;
            std::size_t cur = 0;
            while (cur < m) {
                std::size_t end = cur + 1;
                while (end < m && edge_type[end] == edge_type[cur]) {
                    ++end;
                }
                spans.push_back({cur, end, edge_type[cur]});
                cur = end;
            }

            std::vector<SegmentRun> runs;
            runs.reserve(spans.size());
            for (std::size_t si = 0; si < spans.size(); ++si) {
                const Span& sp = spans[si];
                SegmentRun r{};
                r.type = sp.type;
                for (std::size_t e = sp.start; e < sp.end; ++e) {
                    r.length_m += edge_len[e];
                    r.grip_weighted_sum += edge_len[e] * edge_grip[e];
                }

                if (r.type != SegmentType::Straight) {
                    if (spans.size() == 1 && closed) {
                        for (std::size_t v = 0; v < n; ++v) {
                            r.signed_angle_rad += dtheta[v];
                        }
                    } else {
                        for (std::size_t v = sp.start + 1; v < sp.end; ++v) {
                            r.signed_angle_rad += dtheta[v];
                        }
                        if (closed || sp.start > 0) {
                            const SegmentType prev_t = (si > 0) ? spans[si - 1].type : spans.back().type;
                            r.signed_angle_rad += (prev_t == SegmentType::Straight ? 1.0 : 0.5) * dtheta[sp.start];
                        }
                        if (closed || sp.end < m) {
                            const SegmentType next_t = (si + 1 < spans.size()) ? spans[si + 1].type : spans.front().type;
                            r.signed_angle_rad += (next_t == SegmentType::Straight ? 1.0 : 0.5) * dtheta[sp.end % n];
                        }
                    }
                }
                runs.push_back(r);
            }

            merge_short_runs(runs, options.min_segment_length_m);

            const double min_angle_rad = std::max(0.0, options.min_corner_angle_deg) * kDegToRad;
            for (SegmentRun& r : runs) {
                if (r.type != SegmentType::Straight) {
                    if (std::abs(r.signed_angle_rad) < min_angle_rad || (r.type == SegmentType::LeftCorner && r.signed_angle_rad <= 0.0) || (r.type == SegmentType::RightCorner && r.signed_angle_rad >= 0.0)) {
                        r.type = SegmentType::Straight;
                        r.signed_angle_rad = 0.0;
                    }
                }
            }
            coalesce_runs(runs);

            std::vector<TrackSegment> segments;
            segments.reserve(runs.size());
            std::size_t straight_num = 1;
            std::size_t corner_num = 1;
            for (const SegmentRun& r : runs) {
                TrackSegment seg{};
                seg.type = r.type;
                seg.length_m = std::max(1e-3, r.length_m);
                seg.grip_scale = std::max(1e-3, r.grip_weighted_sum / seg.length_m);
                if (seg.type == SegmentType::Straight) {
                    seg.radius_m = 0.0;
                    seg.name = "Straight " + std::to_string(straight_num++);
                } else {
                    seg.radius_m = seg.length_m / std::abs(r.signed_angle_rad);
                    seg.name = "Turn " + std::to_string(corner_num++) + (seg.type == SegmentType::LeftCorner ? " (L)" : " (R)");
                }
                segments.push_back(std::move(seg));
            }
            return segments;
        }

        void validate_import_options(const TrackImportOptions& options) {
            if (!std::isfinite(options.air_density_kgpm3) || options.air_density_kgpm3 <= 0.0) {
                throw std::runtime_error("air_density_kgpm3 debe ser > 0");
            }
            if (!std::isfinite(options.default_grip_scale) || options.default_grip_scale <= 0.0) {
                throw std::runtime_error("default_grip_scale debe ser > 0");
            }
            if (!std::isfinite(options.resample_ds_m) || options.resample_ds_m < 0.1) {
                throw std::runtime_error("resample_ds_m debe ser >= 0.1 m");
            }
            if (options.smoothing_window < 0) {
                throw std::runtime_error("smoothing_window no puede ser negativo");
            }
            if (!std::isfinite(options.curvature_threshold_1pm) || options.curvature_threshold_1pm <= 0.0) {
                throw std::runtime_error("curvature_threshold_1pm debe ser > 0");
            }
            if (!std::isfinite(options.min_segment_length_m) || options.min_segment_length_m < 0.0) {
                throw std::runtime_error("min_segment_length_m debe ser >= 0");
            }
            if (!std::isfinite(options.min_corner_angle_deg) || options.min_corner_angle_deg < 0.0) {
                throw std::runtime_error("min_corner_angle_deg debe ser >= 0");
            }
        }
    }

    std::string import_format_to_string(ImportFormat format) {
        if (format == ImportFormat::XyCsv) return "xy_csv";
        if (format == ImportFormat::GpsCsv) return "gps_csv";
        if (format == ImportFormat::Gpx) return "gpx";
        return "auto";
    }

    void latlon_to_local_xy_wgs84(
        double lat_deg,
        double lon_deg,
        double lat0_deg,
        double lon0_deg,
        double& out_x_m,
        double& out_y_m
    ) {
        const double lat_rad = lat_deg * kDegToRad;
        const double lat0_rad = lat0_deg * kDegToRad;
        const double dlon_rad = std::remainder((lon_deg - lon0_deg) * kDegToRad, 2.0 * std::numbers::pi);
        const double sin_lat0 = std::sin(lat0_rad);
        const double cos_lat0 = std::cos(lat0_rad);
        const double denom = std::sqrt(1.0 - kWgs84E2 * sin_lat0 * sin_lat0);
        const double n_rad = kWgs84A / denom;
        const double m_rad = kWgs84A * (1.0 - kWgs84E2) / (denom * denom * denom);
        out_x_m = dlon_rad * n_rad * cos_lat0;
        out_y_m = (lat_rad - lat0_rad) * m_rad;
    }

    TrackImportResult import_track_from_xy(
        const std::vector<ImportPointXY>& raw_points,
        const TrackImportOptions& options,
        const std::string& default_name,
        ImportFormat detected_format,
        bool has_grip_column
    ) {
        validate_import_options(options);
        if (raw_points.size() < 3) {
            throw std::runtime_error("Se requieren al menos 3 puntos para reconstruir una pista");
        }

        TrackImportResult result{};
        result.stats.detected_format = detected_format;
        result.stats.raw_point_count = raw_points.size();
        result.stats.has_grip_column = has_grip_column;

        std::vector<ImportPointXY> filtered;
        filtered.reserve(raw_points.size());
        for (const ImportPointXY& p : raw_points) {
            if (!std::isfinite(p.x_m) || !std::isfinite(p.y_m) || !std::isfinite(p.grip_scale) || p.grip_scale <= 0.0) {
                throw std::runtime_error("Punto XY o grip_scale invalido durante importacion");
            }
            if (filtered.empty() || std::hypot(p.x_m - filtered.back().x_m, p.y_m - filtered.back().y_m) >= kDupPointEpsM) {
                filtered.push_back(p);
            }
        }
        if (filtered.size() < 3) {
            throw std::runtime_error("Puntos insuficientes tras eliminar duplicados consecutivos");
        }

        result.stats.raw_closure_error_m = std::hypot(
            filtered.back().x_m - filtered.front().x_m,
            filtered.back().y_m - filtered.front().y_m
        );
        result.raw_points_xy = filtered;

        if (options.closed_loop && result.stats.raw_closure_error_m < kClosedDupEndM && filtered.size() > 3) {
            filtered.pop_back();
        }

        double raw_len = 0.0;
        std::vector<ImportPointXY> uniform = resample_polyline(filtered, options.closed_loop, options.resample_ds_m, raw_len);
        result.stats.raw_length_m = raw_len;
        result.stats.resampled_point_count = uniform.size();

        if (options.smoothing_window >= 3) {
            uniform = smooth_polyline(uniform, options.closed_loop, options.smoothing_window);
        }

        TrackConfig track{};
        track.schema_version = "1.0";
        track.name = options.track_name.empty()
            ? (default_name.empty() ? "Imported Track" : default_name)
            : options.track_name;
        track.closed_loop = options.closed_loop;
        track.air_density_kgpm3 = options.air_density_kgpm3;
        track.segments = build_segments_from_polyline(uniform, options);

        validate_track_config(track, track.name);
        const TrackStats fitted_stats = compute_track_stats(track, 1.0);
        result.stats.segment_count = track.segments.size();
        result.stats.fitted_length_m = fitted_stats.total_length_m;
        result.stats.fitted_closure_error_m = fitted_stats.closure_error_m;
        result.stats.net_heading_deg = fitted_stats.net_heading_deg;

        if (options.closed_loop && fitted_stats.closure_error_m > 2.0) {
            std::ostringstream oss;
            oss.setf(std::ios::fixed);
            oss.precision(2);
            oss << "Fitted closure error is " << fitted_stats.closure_error_m
                << " m; consider adjusting smoothing or curvature threshold.";
            result.stats.warnings.push_back(oss.str());
        }
        if (options.closed_loop && std::abs(std::abs(fitted_stats.net_heading_deg) - 360.0) > 10.0) {
            result.stats.warnings.push_back("Closed loop net heading deviates from +/-360 deg.");
        }

        result.track = std::move(track);
        return result;
    }

    TrackImportResult import_track_file(
        const std::filesystem::path& path,
        const TrackImportOptions& options
    ) {
        validate_import_options(options);
        const std::string ext = to_lower(path.extension().string());
        const bool want_gpx = (options.format == ImportFormat::Gpx) || (options.format == ImportFormat::Auto && ext == ".gpx");

        const std::string stem_name = path.stem().string();
        if (want_gpx) {
            const RawGpxParsed gpx = load_raw_gpx(path, options.default_grip_scale);
            const std::string def_name = gpx.name.empty() ? stem_name : gpx.name;
            return import_track_from_xy(gpx.points, options, def_name, ImportFormat::Gpx, false);
        }

        const RawCsvParsed csv = load_raw_csv(path, options.format, options.default_grip_scale);
        return import_track_from_xy(csv.points, options, stem_name, csv.format, csv.has_grip);
    }
}

