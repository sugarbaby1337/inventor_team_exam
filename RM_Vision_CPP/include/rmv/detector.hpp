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

private:
    cv::Mat colorMask(const cv::Mat& hsv, Color color) const;
    std::vector<LightBar> findBars(const cv::Mat& mask) const;
    std::optional<ArmorDetection> makeCandidate(const LightBar& first, const LightBar& second,
                                                Color color) const;
    std::vector<ArmorDetection> deduplicate(std::vector<ArmorDetection> candidates) const;

    DetectorConfig config_;
    Color color_;
};

}  // namespace rmv
