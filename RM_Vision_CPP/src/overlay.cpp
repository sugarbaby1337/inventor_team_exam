#include "rmv/overlay.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

#include <opencv2/imgproc.hpp>

namespace rmv {
namespace {

cv::Scalar colourFor(Color color) {
    return color == Color::Red ? cv::Scalar(70, 90, 255) : cv::Scalar(255, 150, 60);
}

cv::Scalar dimmed(const cv::Scalar& color, double factor) {
    return cv::Scalar(color[0] * factor, color[1] * factor, color[2] * factor);
}

void drawBox(cv::Mat& image, double cx, double cy, double width, double height,
             const cv::Scalar& colour, int thickness = 2) {
    const cv::Point p1(static_cast<int>(std::lround(cx - width / 2.0)),
                       static_cast<int>(std::lround(cy - height / 2.0)));
    const cv::Point p2(static_cast<int>(std::lround(cx + width / 2.0)),
                       static_cast<int>(std::lround(cy + height / 2.0)));
    cv::rectangle(image, p1, p2, colour, thickness, cv::LINE_AA);
}

void drawLabel(cv::Mat& image, int x, int y, const std::string& text, const cv::Scalar& colour) {
    constexpr double scale = 0.48;
    int baseline = 0;
    const cv::Size textSize =
        cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, scale, 1, &baseline);
    x = std::max(2, std::min(x, image.cols - textSize.width - 8));
    y = std::max(textSize.height + 8, std::min(y, image.rows - baseline - 3));
    cv::rectangle(image, cv::Point(x - 4, y - textSize.height - 5),
                  cv::Point(x + textSize.width + 4, y + baseline + 2), cv::Scalar(15, 18, 22),
                  cv::FILLED);
    cv::putText(image, text, cv::Point(x, y), cv::FONT_HERSHEY_SIMPLEX, scale, colour, 1,
                cv::LINE_AA);
}

}  // namespace

cv::Mat annotateFrame(const cv::Mat& image, const DetectionResult& detection,
                      const TrackResult& track, Color color, std::optional<double> fps,
                      std::optional<double> elapsedMs, const std::string& exposureText) {
    cv::Mat canvas = image.clone();
    const int width = canvas.cols;
    const int height = canvas.rows;
    const cv::Scalar colorBgr = colourFor(color);
    const cv::Point frameCenter(width / 2, height / 2);
    cv::drawMarker(canvas, frameCenter, cv::Scalar(180, 200, 210), cv::MARKER_CROSS, 18, 1,
                   cv::LINE_AA);
    cv::rectangle(canvas, cv::Point(1, 1), cv::Point(width - 2, height - 2), colorBgr, 1);

    const ArmorDetection* selected = track.valid && track.detection.has_value()
                                         ? &track.detection.value()
                                         : nullptr;
    for (const auto& armor : detection.armors) {
        const bool isSelected = selected != nullptr &&
                                armor.leftBar.barId == selected->leftBar.barId &&
                                armor.rightBar.barId == selected->rightBar.barId;
        const int thickness = isSelected ? 3 : 1;
        const cv::Scalar drawColour = isSelected ? colorBgr : dimmed(colorBgr, 0.62);
        drawBox(canvas, armor.cx, armor.cy, armor.width, armor.height, drawColour, thickness);
        if (isSelected) {
            std::ostringstream label;
            label << "T" << track.targetId << " " << colorLabel(color) << " "
                  << static_cast<int>(armor.confidence * 100.0 + 0.5) << "%";
            drawLabel(canvas,
                      static_cast<int>(std::lround(armor.cx - armor.width / 2.0)),
                      static_cast<int>(std::lround(armor.cy - armor.height / 2.0)) - 5,
                      label.str(), drawColour);
        }
    }
    const cv::Scalar barColour = dimmed(colorBgr, 0.72);
    for (const auto& bar : detection.bars) {
        drawBox(canvas, bar.cx, bar.cy, bar.width, bar.height, barColour, 1);
    }

    if (track.valid) {
        const cv::Point targetPoint(static_cast<int>(std::lround(track.centerX)),
                                    static_cast<int>(std::lround(track.centerY)));
        cv::circle(canvas, targetPoint, 4, cv::Scalar(255, 255, 255), cv::FILLED, cv::LINE_AA);
        cv::arrowedLine(canvas, frameCenter, targetPoint, cv::Scalar(80, 235, 120), 2,
                        cv::LINE_AA, 0, 0.12);
        drawBox(canvas, track.centerX, track.centerY, track.width, track.height,
                cv::Scalar(80, 235, 120), 1);
        std::ostringstream status;
        status << "TRACK " << colorLabel(color) << " id=" << track.targetId << " ex="
               << std::showpos << std::fixed << std::setprecision(3) << track.errorX
               << " ey=" << track.errorY << std::noshowpos;
        drawLabel(canvas, 10, 25, status.str(), cv::Scalar(80, 235, 120));
    } else {
        drawLabel(canvas, 10, 25,
                  std::string(stateLabel(track.state)) + " " + colorLabel(color),
                  track.state == TrackingState::Lost ? cv::Scalar(80, 190, 255)
                                                     : cv::Scalar(220, 220, 220));
    }

    std::ostringstream runtime;
    bool first = true;
    if (fps.has_value()) {
        runtime << std::fixed << std::setprecision(1) << *fps << " FPS";
        first = false;
    }
    if (elapsedMs.has_value()) {
        if (!first) runtime << " | ";
        runtime << std::fixed << std::setprecision(1) << "detect " << *elapsedMs << " ms";
        first = false;
    }
    if (!exposureText.empty()) {
        if (!first) runtime << " | ";
        runtime << "EXP " << exposureText;
        first = false;
    }
    if (!first) {
        drawLabel(canvas, 10, height - 12, runtime.str(), cv::Scalar(220, 225, 230));
    }
    return canvas;
}

}  // namespace rmv
