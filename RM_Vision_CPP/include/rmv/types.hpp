#pragma once

#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>

#include <opencv2/core.hpp>

namespace rmv {

enum class Color : std::uint8_t { Red = 1, Blue = 2 };
enum class TrackingState : std::uint8_t { Searching = 0, Tracking = 1, Lost = 2 };

inline std::uint8_t toInt(Color color) { return static_cast<std::uint8_t>(color); }
inline std::uint8_t toInt(TrackingState state) { return static_cast<std::uint8_t>(state); }

inline const char* colorLabel(Color color) {
    return color == Color::Red ? "RED" : "BLUE";
}

inline const char* stateLabel(TrackingState state) {
    switch (state) {
        case TrackingState::Searching:
            return "SEARCHING";
        case TrackingState::Tracking:
            return "TRACKING";
        case TrackingState::Lost:
            return "LOST";
    }
    return "UNKNOWN";
}

inline Color parseColor(std::string value) {
    const auto first = value.find_first_not_of(" \t\r\n");
    const auto last = value.find_last_not_of(" \t\r\n");
    if (first == std::string::npos) {
        throw std::invalid_argument("颜色不能为空，只能是 red 或 blue");
    }
    value = value.substr(first, last - first + 1);
    for (char& ch : value) {
        if (ch >= 'A' && ch <= 'Z') {
            ch = static_cast<char>(ch - 'A' + 'a');
        }
    }
    if (value == "red" || value == "r") {
        return Color::Red;
    }
    if (value == "blue" || value == "b") {
        return Color::Blue;
    }
    throw std::invalid_argument("未知颜色 '" + value + "'，只能是 red 或 blue");
}

struct LightBar {
    double cx = 0.0;
    double cy = 0.0;
    double width = 0.0;
    double height = 0.0;
    double tiltDeg = 0.0;
    double area = 0.0;
    int barId = 0;
};

struct ArmorDetection {
    double cx = 0.0;
    double cy = 0.0;
    double width = 0.0;
    double height = 0.0;
    Color color = Color::Red;
    double confidence = 0.0;
    LightBar leftBar;
    LightBar rightBar;
};

struct DetectionResult {
    std::vector<ArmorDetection> armors;
    std::vector<LightBar> bars;
    double elapsedMs = 0.0;
    bool roiUsed = false;
};

struct TrackResult {
    bool valid = false;
    TrackingState state = TrackingState::Searching;
    std::uint16_t targetId = 0;
    double centerX = 0.0;
    double centerY = 0.0;
    double width = 0.0;
    double height = 0.0;
    double errorX = 0.0;
    double errorY = 0.0;
    double confidence = 0.0;
    std::optional<ArmorDetection> detection;
};

struct Frame {
    cv::Mat image;
    double timestampS = 0.0;
    std::uint64_t sequence = 0;
};

}  // namespace rmv
