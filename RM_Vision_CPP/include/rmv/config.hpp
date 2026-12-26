#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <vector>

#include "rmv/types.hpp"

namespace rmv {

class ConfigError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

struct HueRange {
    int low = 0;
    int high = 179;
};

struct CameraConfig {
    std::string source = "csi";
    int width = 640;
    int height = 480;
    int fps = 30;
    double exposureEv = 0.0;
    std::string fourcc = "MJPG";
    int bufferCount = 4;
};

struct DetectorConfig {
    std::vector<HueRange> redHueRanges{{0, 12}, {168, 179}};
    std::vector<HueRange> blueHueRanges{{95, 135}};
    int minSaturation = 100;
    int minValue = 110;
    // Minimum fraction of pixels inside a brightness candidate contour that must satisfy
    // the HSV colour range. Overexposed LED cores can lower the mean saturation, so a
    // per-pixel fraction is more robust than checking only the contour's average colour.
    double minColorFraction = 0.20;
    double minBarArea = 12.0;
    double minBarHeight = 12.0;
    double minBarAspect = 1.8;
    double maxBarAspect = 20.0;
    double maxBarTiltDeg = 35.0;
    double minBarFill = 0.35;
    int morphKernel = 3;
    double minHeightRatio = 0.60;
    double maxTiltDiffDeg = 20.0;
    double maxCenterYDiffRatio = 1.00;
    double minSpacingRatio = 0.75;
    double maxSpacingRatio = 3.80;
    double spacingRatioIdeal = 2.40;
    double minArmorAspect = 1.0;
    double maxArmorAspect = 4.5;
    double minConfidence = 0.35;
};

struct TrackerConfig {
    double alpha = 0.55;
    double beta = 0.12;
    double maxDtS = 0.12;
    double reacquireWindowS = 0.25;
    double assocGateRatio = 0.65;
    double assocGateMinPx = 24.0;
    double reacquireCenterWeight = 0.25;
};

struct SerialConfig {
    bool enabled = true;
    std::string port = "/dev/serial0";
    int baud = 115200;
    double writeTimeoutS = 0.05;
};

struct CalibrationConfig {
    bool enabled = true;
    std::string file = "camera.yml";
    // Existing paper board: 9x6 inner corners and a measured 19.7359 mm square.
    int boardCols = 9;
    int boardRows = 6;
    double squareMm = 19.7359;
    int minImages = 8;
};

struct AppConfig {
    Color targetColor = Color::Red;
    CameraConfig camera;
    DetectorConfig detector;
    TrackerConfig tracker;
    SerialConfig serial;
    CalibrationConfig calibration;
};

AppConfig defaultConfig();
AppConfig validateConfig(AppConfig config);
AppConfig loadConfig(const std::filesystem::path& path);
// path empty: use ./config.toml when it exists, otherwise defaults.
AppConfig loadConfigOrDefault(const std::filesystem::path& path = {});

}  // namespace rmv
