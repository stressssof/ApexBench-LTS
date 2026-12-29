#include "file_dialog.hpp"

#include <algorithm>
#include <array>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <commdlg.h>
#endif

namespace apex {
    
    #ifdef _WIN32

        namespace {

            std::wstring utf8_to_wide(const std::string& text) {
                if (text.empty()) {
                    return {};
                }
                const int needed = MultiByteToWideChar(
                    CP_UTF8,
                    0,
                    text.data(),
                    static_cast<int>(text.size()),
                    nullptr,
                    0
                );
                if (needed <= 0) {
                    return {};
                }
                std::wstring out(static_cast<std::size_t>(needed), L'\0');
                MultiByteToWideChar(
                    CP_UTF8,
                    0,
                    text.data(),
                    static_cast<int>(text.size()),
                    out.data(),
                    needed
                );
                return out;
            }

            std::string wide_to_utf8(const std::wstring& text) {
                if (text.empty()) {
                    return {};
                }
                const int needed = WideCharToMultiByte(
                    CP_UTF8,
                    0,
                    text.data(),
                    static_cast<int>(text.size()),
                    nullptr,
                    0,
                    nullptr,
                    nullptr
                );
                if (needed <= 0) {
                    return {};
                }
                std::string out(static_cast<std::size_t>(needed), '\0');
                WideCharToMultiByte(
                    CP_UTF8,
                    0,
                    text.data(),
                    static_cast<int>(text.size()),
                    out.data(),
                    needed,
                    nullptr,
                    nullptr
                );
                return out;
            }

            std::optional<std::filesystem::path> run_file_dialog(
                bool is_save,
                const std::string& title,
                const wchar_t* filter,
                const wchar_t* default_ext,
                const std::filesystem::path& initial_dir,
                const std::string& default_filename
            ) {
                std::array<wchar_t, 4096> file_buf{};
                if (!default_filename.empty()) {
                    const std::wstring def_w = utf8_to_wide(default_filename);
                    const std::size_t copy_len = std::min(def_w.size(), file_buf.size() - 1);
                    std::copy_n(def_w.data(), copy_len, file_buf.data());
                }

                const std::wstring title_w = utf8_to_wide(title);
                std::wstring dir_w;
                std::error_code ec;
                if (!initial_dir.empty() && std::filesystem::is_directory(initial_dir, ec)) {
                    dir_w = initial_dir.wstring();
                }

                OPENFILENAMEW ofn{};
                ofn.lStructSize = sizeof(ofn);
                ofn.lpstrFilter = filter;
                ofn.lpstrFile = file_buf.data();
                ofn.nMaxFile = static_cast<DWORD>(file_buf.size());
                ofn.lpstrTitle = title_w.empty() ? nullptr : title_w.c_str();
                ofn.lpstrInitialDir = dir_w.empty() ? nullptr : dir_w.c_str();
                ofn.lpstrDefExt = default_ext;
                ofn.Flags = is_save
                    ? (OFN_OVERWRITEPROMPT | OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR)
                    : (OFN_PATHMUSTEXIST | OFN_FILEMUSTEXIST | OFN_NOCHANGEDIR);
                
                const BOOL ok = is_save ? GetSaveFileNameW(&ofn) : GetOpenFileNameW(&ofn);
                if (!ok) {
                    return std::nullopt;
                }
                return std::filesystem::path(file_buf.data());
            }

        }

        std::string path_to_utf8(const std::filesystem::path& path) {
            return wide_to_utf8(path.wstring());
        }

        std::optional<std::filesystem::path> open_json_dialog(
            const std::string& title,
            const std::filesystem::path& initial_dir
        ) {
            static constexpr wchar_t kJsonFilter[] = L"JSON files (*.json)\0*.json\0All files (*.*)\0*.*\0";
            return run_file_dialog(false, title, kJsonFilter, L"json", initial_dir, "");
        }

        std::optional<std::filesystem::path> open_track_import_dialog(
            const std::string& title,
            const std::filesystem::path& initial_dir
        ) {
            static constexpr wchar_t kTrackImportFilter[] =
                L"Track files (*.csv;*.gpx)\0*.csv;*.gpx\0"
                L"CSV files (*.csv)\0*.csv\0"
                L"GPX files (*.gpx)\0*.gpx\0"
                L"All files (*.*)\0*.*\0";
            return run_file_dialog(false, title, kTrackImportFilter, nullptr, initial_dir, "");
        }

        std::optional<std::filesystem::path> save_csv_dialog(
            const std::string& title,
            const std::filesystem::path& initial_dir,
            const std::string& default_filename
        ) {
            static constexpr wchar_t kCsvFilter[] = L"CSV files (*.csv)\0*.csv\0All files (*.*)\0*.*\0";
            return run_file_dialog(true, title, kCsvFilter, L"csv", initial_dir, default_filename);
        }

        std::optional<std::filesystem::path> save_json_dialog(
            const std::string& title,
            const std::filesystem::path& initial_dir,
            const std::string& default_filename
        ) {
            static constexpr wchar_t kJsonFilter[] = L"JSON files (*.json)\0*.json\0All files (*.*)\0*.*\0";
            return run_file_dialog(true, title, kJsonFilter, L"json", initial_dir, default_filename);
        }

    #else
        
        std::string path_to_utf8(const std::filesystem::path& path) {
            return path.string();
        }

        std::optional<std::filesystem::path> open_json_dialog(
            const std::string&,
            const std::filesystem::path&
        ) {
            return std::nullopt;
        }

        std::optional<std::filesystem::path> open_track_import_dialog(
            const std::string&,
            const std::filesystem::path&
        ) {
            return std::nullopt;
        }

        std::optional<std::filesystem::path> save_csv_dialog(
            const std::string&,
            const std::filesystem::path&,
            const std::string&
        ) {
            return std::nullopt;
        }

        std::optional<std::filesystem::path> save_json_dialog(
            const std::string&,
            const std::filesystem::path&,
            const std::string&
        ) {
            return std::nullopt;
        }
        
    #endif

}