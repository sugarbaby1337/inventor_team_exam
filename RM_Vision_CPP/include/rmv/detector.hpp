#pragma once

#include <optional>
#include <vector>

#include <opencv2/core.hpp>

#include "rmv/config.hpp"
#include "rmv/types.hpp"

namespace rmv {

class ArmorDetector {
public:
    explicit ArmorDetector(DetectorConfig config = {}, Color color = Color::Red);

    Color color() const { return color_; }
    void setColor(Color color) { color_ = color; }
    DetectionResult detect(const cv::Mat& bgr);
    DetectionResult detectInRoi(const cv::Mat& bgr, const cv::Rect& roi);

private:
    cv::Mat brightnessMask(const cv::Mat& bgr) const;
    bool contourHasColor(const cv::Mat& bgr,
                         const std::vector<std::vector<cv::Point>>& contours,
                         std::size_t contourIndex, Color color, cv::Mat& localMask,
                         cv::Mat& hsvRoi, cv::Mat& matched, cv::Mat& part) const;
    std::vector<LightBar> findBars(const cv::Mat& bgr, const cv::Mat& mask, Color color) const;
    bool pairContainsThirdBar(const std::vector<LightBar>& bars, std::size_t first,
                              std::size_t second) const;
    std::optional<ArmorDetection> makeCandidate(const LightBar& first, const LightBar& second,
                                                Color color) const;
    std::vector<ArmorDetection> deduplicate(std::vector<ArmorDetection> candidates) const;

    DetectorConfig config_;
    Color color_;
    cv::Mat morphKernel_;
};

void offsetDetection(DetectionResult& result, int dx, int dy);

}  // namespace rmv
