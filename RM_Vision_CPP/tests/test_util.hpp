#pragma once

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>

namespace rmvtest {

inline std::filesystem::path sourceDir() {
    const char* env = std::getenv("RMV_SOURCE_DIR");
    return env != nullptr ? std::filesystem::path(env) : std::filesystem::path("..");
}

inline std::filesystem::path freshDir(const std::string& name) {
    const std::filesystem::path path =
        std::filesystem::current_path() / "test_tmp" / name;
    std::error_code error;
    std::filesystem::remove_all(path, error);
    std::filesystem::create_directories(path);
    return path;
}

inline std::filesystem::path writeText(const std::filesystem::path& path,
                                       const std::string& text) {
    std::ofstream output(path, std::ios::binary);
    output << text;
    return path;
}

}  // namespace rmvtest
