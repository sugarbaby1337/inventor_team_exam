#pragma once

#include <optional>
#include <string>

#include <opencv2/core.hpp>

#include "rmv/types.hpp"

namespace rmv {

cv::Mat annotateFrame(const cv::Mat& image, const DetectionResult& detection,
                      const TrackResult& track, Color color,
                      std::optional<double> fps = std::nullopt,
                      std::optional<double> elapsedMs = std::nullopt,
                      const std::string& exposureText = {});

}  // namespace rmv
