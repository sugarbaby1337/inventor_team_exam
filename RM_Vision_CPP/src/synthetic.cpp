#include "rmv/synthetic.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include <opencv2/imgproc.hpp>

namespace rmv {
namespace {

std::pair<double, double> rotatePoint(double px, double py, double angleDeg, double cx, double cy) {
    const double rad = angleDeg * CV_PI / 180.0;
    const double c = std::cos(rad);
    const double s = std::sin(rad);
    return {cx + px * c - py * s, cy + px * s + py * c};
}

void filledRotatedRect(cv::Mat& image, double cx, double cy, double width, double height,
                       double angleDeg, const cv::Scalar& color) {
    const double xs[4] = {-width / 2.0, width / 2.0, width / 2.0, -width / 2.0};
    const double ys[4] = {-height / 2.0, -height / 2.0, height / 2.0, height / 2.0};
    std::vector<cv::Point> points;
    points.reserve(4);
    for (int i = 0; i < 4; ++i) {
        const auto [x, y] = rotatePoint(xs[i], ys[i], angleDeg, cx, cy);
        points.emplace_back(static_cast<int>(std::lround(x)), static_cast<int>(std::lround(y)));
    }
    cv::fillConvexPoly(image, points, color, cv::LINE_AA);
}

}  // namespace

void drawArmor(cv::Mat& image, const ArmorSpec& spec, const std::string& number) {
    const double spacing = spec.barHeight * spec.spacingRatio;
    const double bodyWidth = spacing + spec.barWidth + 8.0;
    const double bodyHeight = spec.barHeight + 8.0;
    filledRotatedRect(image, spec.cx, spec.cy, bodyWidth, bodyHeight, spec.tiltDeg,
                      cv::Scalar(13, 16, 20));
    const double panelWidth = std::max(spacing - spec.barWidth - 2.0, 4.0);
    const double panelHeight = spec.barHeight * 0.68;
    filledRotatedRect(image, spec.cx, spec.cy, panelWidth, panelHeight, spec.tiltDeg,
                      cv::Scalar(82, 84, 88));
    cv::putText(image, number,
                cv::Point(static_cast<int>(std::lround(spec.cx)) - 7,
                          static_cast<int>(std::lround(spec.cy)) + 10),
                cv::FONT_HERSHEY_SIMPLEX, 0.72, cv::Scalar(232, 232, 232), 2, cv::LINE_AA);

    cv::Scalar outer;
    cv::Scalar core;
    if (spec.color == Color::Red) {
        outer = cv::Scalar(0, 0, 255);
        core = cv::Scalar(0, 70, 255);
    } else {
        outer = cv::Scalar(255, 0, 0);
        core = cv::Scalar(255, 70, 0);
    }
    for (const double sign : {-1.0, 1.0}) {
        const auto [barCx, barCy] =
            rotatePoint(sign * spacing / 2.0, 0.0, spec.tiltDeg, spec.cx, spec.cy);
        filledRotatedRect(image, barCx, barCy, spec.barWidth, spec.barHeight, spec.tiltDeg, outer);
        filledRotatedRect(image, barCx, barCy, spec.barWidth * 0.48, spec.barHeight * 0.82,
                          spec.tiltDeg, core);
    }
}

cv::Mat renderScene(int width, int height, const std::vector<ArmorSpec>& armors,
                    cv::Scalar background, double noiseStd, std::uint64_t seed) {
    cv::Mat base(height, width, CV_8UC3, background);
    cv::Mat floating;
    base.convertTo(floating, CV_32FC3);
    for (int row = 0; row < height; ++row) {
        const float gradient = -5.0f + 10.0f * static_cast<float>(row) /
                                          static_cast<float>(std::max(1, height - 1));
        floating.row(row) += cv::Scalar(gradient, gradient, gradient);
    }
    if (noiseStd > 0.0) {
        cv::Mat noise(height, width, CV_32FC3);
        cv::RNG rng(seed);
        rng.fill(noise, cv::RNG::NORMAL, cv::Scalar::all(0.0), cv::Scalar::all(noiseStd));
        floating += noise;
    }
    floating.convertTo(base, CV_8UC3);
    for (std::size_t index = 0; index < armors.size(); ++index) {
        drawArmor(base, armors[index], std::to_string(1 + index % 7));
    }
    return base;
}

}  // namespace rmv
