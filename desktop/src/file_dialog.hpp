#pragma once

#include <filesystem>
#include <optional>
#include <string>

namespace apex {
    std::string path_to_utf8(const std::filesystem::path& path);

    std::optional<std::filesystem::path> open_json_dialog(
        const std::string& title,
        const std::filesystem::path& initial_dir
    );

    std::optional<std::filesystem::path> open_track_import_dialog(
        const std::string& title,
        const std::filesystem::path& initial_dir
    );

    std::optional<std::filesystem::path> save_csv_dialog(
        const std::string& title,
        const std::filesystem::path& initial_dir,
        const std::string& default_filename
    );

    std::optional<std::filesystem::path> save_json_dialog(
        const std::string& title,
        const std::filesystem::path& initial_dir,
        const std::string& default_filename
    );
}