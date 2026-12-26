#pragma once

#include <filesystem>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace rmv {

class CalibrationError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

struct CalibrationBoard {
    int cols = 9;         // inner corners per row (not squares)
    int rows = 6;         // inner corners per column
    double squareMm = 19.7359;
    int minImages = 8;
};

struct CameraCalibration {
    int imageWidth = 0;
    int imageHeight = 0;
    cv::Mat cameraMatrix;  // CV_64F, 3x3
    cv::Mat distortion;    // CV_64F, 1xN, N >= 4
    double rms = 0.0;
};

struct CalibrationReport {
    CameraCalibration calibration;
    int totalImages = 0;
    int usedImages = 0;
    int skippedUnreadable = 0;
    int skippedNoBoard = 0;
    int skippedWrongSize = 0;
    std::vector<std::filesystem::path> usedPaths;
    std::vector<double> perViewRms;
    std::vector<std::string> messages;
};

void validateCalibrationBoard(const CalibrationBoard& board);
void validateCameraCalibration(const CameraCalibration& calibration);

std::vector<std::filesystem::path> collectCalibrationImages(
    const std::filesystem::path& directory);
CalibrationReport calibrateFromImages(const std::vector<std::filesystem::path>& images,
                                      const CalibrationBoard& board);

CameraCalibration loadCameraCalibration(const std::filesystem::path& path);
void saveCameraCalibration(const std::filesystem::path& path,
                           const CameraCalibration& calibration);

// Precomputes remap tables once and applies the same distortion correction to every frame.
// Geometry is intentionally kept in the original pixel coordinate system (same K for the
// output), so the existing normalised image-centre errors remain directly comparable.
class Undistorter {
public:
    explicit Undistorter(const CameraCalibration& calibration);

    cv::Mat apply(const cv::Mat& image) const;
    cv::Mat applyRoi(const cv::Mat& image, const cv::Rect& roi) const;
    const CameraCalibration& calibration() const { return calibration_; }
    int width() const { return calibration_.imageWidth; }
    int height() const { return calibration_.imageHeight; }

private:
    CameraCalibration calibration_;
    cv::Mat map1_;
    cv::Mat map2_;
};

}  // namespace rmv
