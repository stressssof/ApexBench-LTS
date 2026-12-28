#pragma once

#include <algorithm>
#include <array>
#include <cctype>
#include <cstddef>
#include <filesystem>
#include <string>
#include <string_view>
#include <system_error>

#include "file_dialog.hpp"

namespace apex {

    inline std::string normalize_fixture_path(const std::filesystem::path& path) {
        if (path.empty()) {
            return {};
        }
        std::error_code ec;
        std::filesystem::path norm = std::filesystem::weakly_canonical(path, ec);
        if (ec) {
            norm = path.lexically_normal();
        }
        std::string s = path_to_utf8(norm);
        std::replace(s.begin(), s.end(), '\\', '/');
        std::transform(s.begin(), s.end(), s.begin(), [](unsigned char ch) {
            return static_cast<char>(std::tolower(ch));
        });
        return s;
    }

    template <std::size_t N>
    inline bool is_protected_fixture_in_dir(
        const std::filesystem::path& path,
        const char* rel_dir,
        const std::array<std::string_view, N>& filenames
    ) {
        if (path.empty()) {
            return false;
        }
        const std::string target = normalize_fixture_path(path);
        const std::filesystem::path base = std::filesystem::path(APEXBENCH_REPO_DIR) / rel_dir;
        for (const std::string_view name : filenames) {
            const std::string expected = normalize_fixture_path(base / name);
            if (!expected.empty() && target == expected) {
                return true;
            }
        }
        return false;
    }

    inline bool is_protected_vehicle_fixture(const std::filesystem::path& path) {
        static constexpr std::array<std::string_view, 4> kVehicleFixtures = {
            "fsae_baseline.json",
            "fsae_aero_dynamic.json",
            "fsae_pacejka.json",
            "fsae_drivetrain.json"
        };
        return is_protected_fixture_in_dir(path, "engine/data/vehicles", kVehicleFixtures);
    }

    inline bool is_protected_track_fixture(const std::filesystem::path& path) {
        static constexpr std::array<std::string_view, 2> kTrackFixtures = {
            "oval_test.json",
            "fsae_autox_demo.json"
        };
        return is_protected_fixture_in_dir(path, "engine/data/tracks", kTrackFixtures);
    }

    inline std::string make_copy_filename(
        const std::filesystem::path& path,
        const char* fallback_name
    ) {
        if (path.empty()) {
            return fallback_name;
        }
        const std::string stem = path_to_utf8(path.stem());
        if (stem.empty()) {
            return fallback_name;
        }
        return stem + "_custom.json";
    }
}