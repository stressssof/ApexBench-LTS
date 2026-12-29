#pragma once

#include <cstddef>
#include <filesystem>
#include <string>
#include <vector>

#include "apexbench/types.hpp"

namespace apexbench {

    enum class ImportFormat {
        Auto,
        XyCsv,
        GpsCsv,
        Gpx
    };

    struct ImportPointXY {
        double x_m = 0.0;
        double y_m = 0.0;
        double grip_scale = 1.0;
    };

    struct TrackImportOptions {
        ImportFormat format = ImportFormat::Auto;
        std::string track_name;             // Vacio: usa <name> GPX o nombre de archivo
        bool closed_loop = true;
        double air_density_kgpm3 = 1.225;
        double default_grip_scale = 1.0;
        double resample_ds_m = 1.0;         // Remuestreo uniforme antes de estimar curvatura
        int smoothing_window = 0;           // 0 = sin suavizado; >=3 (impar) para trazados GPS ruidosos
        double curvature_threshold_1pm = 0.004; // |k| > 0.004 => R < 250 m (curva)
        double min_segment_length_m = 4.0;  // Fusiona micro-segmentos ruidosos mas cortos que este umbral
        double min_corner_angle_deg = 2.0;  // Curvas con barrido menor se degradan a recta
    };

    struct TrackImportStats {
        ImportFormat detected_format = ImportFormat::XyCsv;
        std::size_t raw_point_count = 0;
        std::size_t resampled_point_count = 0;
        std::size_t segment_count = 0;
        double raw_length_m = 0.0;
        double raw_closure_error_m = 0.0;
        double fitted_length_m = 0.0;
        double fitted_closure_error_m = 0.0;
        double net_heading_deg = 0.0;
        bool has_grip_column = false;
        std::vector<std::string> warnings;
    };

    struct TrackImportResult {
        TrackConfig track{};
        TrackImportStats stats{};
        std::vector<ImportPointXY> raw_points_xy;
    };

    std::string import_format_to_string(ImportFormat format);

    void latlon_to_local_xy_wgs84(
        double lat_deg,
        double lon_deg,
        double lat0_deg,
        double lon0_deg,
        double& out_x_m,
        double& out_y_m
    );

    TrackImportResult import_track_from_xy(
        const std::vector<ImportPointXY>& raw_points,
        const TrackImportOptions& options,
        const std::string& default_name = "Imported Track",
        ImportFormat detected_format = ImportFormat::XyCsv,
        bool has_grip_column = false
    );

    TrackImportResult import_track_file(
        const std::filesystem::path& path,
        const TrackImportOptions& options = {}
    );
}