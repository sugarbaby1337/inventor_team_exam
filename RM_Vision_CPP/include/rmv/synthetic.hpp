#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "rmv/types.hpp"

namespace rmv {

struct ArmorSpec {
    double cx = 0.0;
    double cy = 0.0;
    Color color = Color::Red;
    double barHeight = 46.0;
    double barWidth = 10.0;
    double spacingRatio = 1.65;
    double tiltDeg = 0.0;
};

void drawArmor(cv::Mat& image, const ArmorSpec& spec, const std::string& number = "1");
cv::Mat renderScene(int width, int height, const std::vector<ArmorSpec>& armors = {},
                    cv::Scalar background = cv::Scalar(30, 33, 38), double noiseStd = 0.0,
                    std::uint64_t seed = 0);

}  // namespace rmv
