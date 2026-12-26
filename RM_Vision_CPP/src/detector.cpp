#include "rmv/detector.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

#include <opencv2/imgproc.hpp>

namespace rmv {
namespace {

constexpr double kEps = 1e-9;

double clip01(double value) { return std::max(0.0, std::min(1.0, value)); }

double boxIou(const ArmorDetection& left, const ArmorDetection& right) {
    const double lx1 = left.cx - left.width / 2.0;
    const double ly1 = left.cy - left.height / 2.0;
    const double lx2 = left.cx + left.width / 2.0;
    const double ly2 = left.cy + left.height / 2.0;
    const double rx1 = right.cx - right.width / 2.0;
    const double ry1 = right.cy - right.height / 2.0;
    const double rx2 = right.cx + right.width / 2.0;
    const double ry2 = right.cy + right.height / 2.0;
    const double iw = std::max(0.0, std::min(lx2, rx2) - std::max(lx1, rx1));
    const double ih = std::max(0.0, std::min(ly2, ry2) - std::max(ly1, ry1));
    const double intersection = iw * ih;
    const double unionArea = left.width * left.height + right.width * right.height - intersection;
    return unionArea > kEps ? intersection / unionArea : 0.0;
}

bool meanColorMatchesHsv(const DetectorConfig& config, Color color, const cv::Scalar& mean) {
    const double b = mean[0], g = mean[1], r = mean[2];
    const double maxValue = std::max({b, g, r});
    const double minValue = std::min({b, g, r});
    if (maxValue <= 0.0 || maxValue < config.minValue) return false;
    const double delta = maxValue - minValue;
    const double saturation = 255.0 * delta / maxValue;
    if (saturation < config.minSaturation) return false;
    double hue = 0.0;
    if (delta > 0.0) {
        if (maxValue == r) {
            hue = 60.0 * std::fmod((g - b) / delta, 6.0);
        } else if (maxValue == g) {
            hue = 60.0 * ((b - r) / delta + 2.0);
        } else {
            hue = 60.0 * ((r - g) / delta + 4.0);
        }
        hue = std::fmod(hue + 360.0, 360.0) / 2.0;
    }
    const int hueOpenCv = static_cast<int>(std::lround(hue)) % 180;
    const auto& ranges = color == Color::Red ? config.redHueRanges : config.blueHueRanges;
    for (const HueRange& range : ranges) {
        if (hueOpenCv >= range.low && hueOpenCv <= range.high) return true;
    }
    return false;
}

}  // namespace

ArmorDetector::ArmorDetector(DetectorConfig config, Color color)
    : config_(std::move(config)), color_(color) {
    if (config_.morphKernel > 1) {
        morphKernel_ = cv::getStructuringElement(
            cv::MORPH_RECT, cv::Size(config_.morphKernel, config_.morphKernel));
    }
}

cv::Mat ArmorDetector::brightnessMask(const cv::Mat& bgr) const {
    // Brightness candidates come from max(B, G, R), which is the V channel of HSV. This lets
    // us drop the full-frame BGR->HSV conversion and the two full-frame HSV inRange passes.
    // The colour hue/saturation check is then done only on the few light-bar-shaped contours.
    // A direct 3-byte scan avoids split/max/compare temporaries and their allocations.
    cv::Mat mask(bgr.size(), CV_8UC1);
    const int threshold = static_cast<int>(cv::saturate_cast<uchar>(config_.minValue));
    for (int y = 0; y < bgr.rows; ++y) {
        const uchar* src = bgr.ptr<uchar>(y);
        uchar* dst = mask.ptr<uchar>(y);
        for (int x = 0; x < bgr.cols; ++x) {
            const uchar* pixel = src + x * 3;
            const int maxChannel = std::max({pixel[0], pixel[1], pixel[2]});
            dst[x] = maxChannel >= threshold ? 255 : 0;
        }
    }
    if (!morphKernel_.empty()) {
        cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, morphKernel_);
    }
    return mask;
}

bool ArmorDetector::contourHasColor(const cv::Mat& bgr,
                                    const std::vector<std::vector<cv::Point>>& contours,
                                    std::size_t contourIndex, Color color, cv::Mat& localMask,
                                    cv::Mat& hsvRoi, cv::Mat& matched, cv::Mat& part) const {
    const auto& contour = contours[contourIndex];
    const cv::Rect roi = cv::boundingRect(contour) & cv::Rect(0, 0, bgr.cols, bgr.rows);
    if (roi.empty()) return false;
    localMask.create(roi.size(), CV_8UC1);
    localMask.setTo(0);
    // Draw from the already-built contour array by index, avoiding a per-candidate copy.
    cv::drawContours(localMask, contours, static_cast<int>(contourIndex), cv::Scalar(255),
                     cv::FILLED, cv::LINE_8, cv::noArray(), 0, cv::Point(-roi.x, -roi.y));
    const cv::Scalar mean = cv::mean(bgr(roi), localMask);
    if (meanColorMatchesHsv(config_, color, mean)) return true;
    // Overexposed LED cores (e.g. pink/white center with red halo) can lower the mean
    // saturation slightly below min_saturation even though many contour pixels still match.
    // Only pay for the per-pixel HSV fallback when the mean is at least half-saturated;
    // plain white backgrounds/gray reflections are cheaply rejected by the mean gate.
    const double meanMax = std::max({mean[0], mean[1], mean[2]});
    const double meanMin = std::min({mean[0], mean[1], mean[2]});
    const double meanSat = meanMax > 0.0 ? 255.0 * (meanMax - meanMin) / meanMax : 0.0;
    if (meanMax < config_.minValue || meanSat < 0.5 * config_.minSaturation) return false;
    hsvRoi.create(roi.size(), CV_8UC3);
    cv::cvtColor(bgr(roi), hsvRoi, cv::COLOR_BGR2HSV);
    const auto& ranges = color == Color::Red ? config_.redHueRanges : config_.blueHueRanges;
    matched.create(roi.size(), CV_8UC1);
    matched.setTo(0);
    for (const HueRange& range : ranges) {
        part.create(roi.size(), CV_8UC1);
        cv::inRange(hsvRoi, cv::Scalar(range.low, config_.minSaturation, config_.minValue),
                    cv::Scalar(range.high, 255, 255), part);
        cv::bitwise_or(matched, part, matched);
    }
    cv::bitwise_and(matched, localMask, matched);
    const int matchedCount = cv::countNonZero(matched);
    const int totalCount = cv::countNonZero(localMask);
    return matchedCount > 0 && totalCount > 0 &&
           static_cast<double>(matchedCount) / static_cast<double>(totalCount) >=
               config_.minColorFraction;
}

std::vector<LightBar> ArmorDetector::findBars(const cv::Mat& bgr, const cv::Mat& mask,
                                              Color color) const {
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    std::vector<LightBar> bars;
    cv::Mat localMask, hsvRoi, matched, part;
    for (std::size_t contourIndex = 0; contourIndex < contours.size(); ++contourIndex) {
        const auto& contour = contours[contourIndex];
        const double area = cv::contourArea(contour);
        if (area < config_.minBarArea) {
            continue;
        }
        const cv::RotatedRect rect = cv::minAreaRect(contour);
        const double height = static_cast<double>(std::max(rect.size.width, rect.size.height));
        const double width = static_cast<double>(std::min(rect.size.width, rect.size.height));
        if (width <= kEps || height < config_.minBarHeight) {
            continue;
        }
        const double aspect = height / width;
        if (aspect < config_.minBarAspect || aspect > config_.maxBarAspect) {
            continue;
        }
        if (area / (width * height) < config_.minBarFill) {
            continue;
        }
        cv::Point2f corners[4];
        rect.points(corners);
        cv::Point2f edge;
        double longest = -1.0;
        for (int i = 0; i < 4; ++i) {
            const cv::Point2f current = corners[(i + 1) % 4] - corners[i];
            const double length = std::hypot(static_cast<double>(current.x), static_cast<double>(current.y));
            if (length > longest) {
                longest = length;
                edge = current;
            }
        }
        const double tilt = std::atan2(std::abs(static_cast<double>(edge.x)),
                                       std::abs(static_cast<double>(edge.y))) *
                            180.0 / CV_PI;
        if (tilt > config_.maxBarTiltDeg) {
            continue;
        }
        if (!contourHasColor(bgr, contours, contourIndex, color, localMask, hsvRoi, matched,
                             part)) {
            continue;
        }
        LightBar bar;
        bar.cx = rect.center.x;
        bar.cy = rect.center.y;
        bar.width = width;
        bar.height = height;
        bar.tiltDeg = tilt;
        bar.area = area;
        bar.barId = static_cast<int>(bars.size());
        bars.push_back(bar);
    }
    return bars;
}

bool ArmorDetector::pairContainsThirdBar(const std::vector<LightBar>& bars, std::size_t first,
                                         std::size_t second) const {
    const LightBar& a = bars[first];
    const LightBar& b = bars[second];
    const double minX = std::min(a.cx - a.width / 2.0, b.cx - b.width / 2.0);
    const double maxX = std::max(a.cx + a.width / 2.0, b.cx + b.width / 2.0);
    const double minY = std::min(a.cy - a.height / 2.0, b.cy - b.height / 2.0);
    const double maxY = std::max(a.cy + a.height / 2.0, b.cy + b.height / 2.0);
    for (std::size_t k = 0; k < bars.size(); ++k) {
        if (k == first || k == second) continue;
        const LightBar& other = bars[k];
        if (other.cx > minX && other.cx < maxX && other.cy > minY && other.cy < maxY) {
            return true;
        }
    }
    return false;
}

std::optional<ArmorDetection> ArmorDetector::makeCandidate(const LightBar& first,
                                                           const LightBar& second,
                                                           Color color) const {
    const LightBar& left = first.cx <= second.cx ? first : second;
    const LightBar& right = first.cx <= second.cx ? second : first;
    const double dx = right.cx - left.cx;
    if (dx <= 0.5 * (left.width + right.width)) {
        return std::nullopt;
    }
    const double avgHeight = 0.5 * (left.height + right.height);
    const double heightRatio = std::min(left.height, right.height) / std::max(left.height, right.height);
    if (heightRatio < config_.minHeightRatio) {
        return std::nullopt;
    }
    const double angleDiff = std::abs(left.tiltDeg - right.tiltDeg);
    if (angleDiff > config_.maxTiltDiffDeg) {
        return std::nullopt;
    }
    const double dy = std::abs(left.cy - right.cy);
    const double dyRatio = dy / avgHeight;
    if (dyRatio > config_.maxCenterYDiffRatio) {
        return std::nullopt;
    }
    const double spacingRatio = std::hypot(dx, right.cy - left.cy) / avgHeight;
    if (spacingRatio < config_.minSpacingRatio || spacingRatio > config_.maxSpacingRatio) {
        return std::nullopt;
    }
    const double leftTop = left.cy - left.height / 2.0;
    const double leftBottom = left.cy + left.height / 2.0;
    const double rightTop = right.cy - right.height / 2.0;
    const double rightBottom = right.cy + right.height / 2.0;
    const double overlap = std::max(0.0, std::min(leftBottom, rightBottom) - std::max(leftTop, rightTop));
    if (overlap <= 0.0) {
        return std::nullopt;
    }
    const double armorWidth = dx + 0.5 * (left.width + right.width);
    const double armorHeight = std::max(leftBottom, rightBottom) - std::min(leftTop, rightTop);
    const double armorAspect = armorWidth / armorHeight;
    if (armorAspect < config_.minArmorAspect || armorAspect > config_.maxArmorAspect) {
        return std::nullopt;
    }
    const double spacingFit =
        clip01(1.0 - std::abs(spacingRatio - config_.spacingRatioIdeal) / config_.spacingRatioIdeal);
    const double score =
        0.35 * heightRatio +
        0.25 * clip01(1.0 - dyRatio / config_.maxCenterYDiffRatio) +
        0.20 * clip01(1.0 - angleDiff / config_.maxTiltDiffDeg) +
        0.20 * spacingFit;
    const double confidence = clip01(score);
    if (confidence < config_.minConfidence) {
        return std::nullopt;
    }
    ArmorDetection armor;
    armor.cx = 0.5 * (left.cx + right.cx);
    armor.cy = 0.5 * (left.cy + right.cy);
    armor.width = armorWidth;
    armor.height = armorHeight;
    armor.color = color;
    armor.confidence = confidence;
    armor.leftBar = left;
    armor.rightBar = right;
    return armor;
}

std::vector<ArmorDetection> ArmorDetector::deduplicate(std::vector<ArmorDetection> candidates) const {
    std::stable_sort(candidates.begin(), candidates.end(),
                     [](const ArmorDetection& left, const ArmorDetection& right) {
                         return left.confidence > right.confidence;
                     });
    std::vector<ArmorDetection> selected;
    for (const auto& candidate : candidates) {
        bool conflict = false;
        for (const auto& kept : selected) {
            const bool sharesBar = candidate.leftBar.barId == kept.leftBar.barId ||
                                   candidate.leftBar.barId == kept.rightBar.barId ||
                                   candidate.rightBar.barId == kept.leftBar.barId ||
                                   candidate.rightBar.barId == kept.rightBar.barId;
            if (sharesBar || boxIou(candidate, kept) > 0.25) {
                conflict = true;
                break;
            }
        }
        if (!conflict) {
            selected.push_back(candidate);
        }
    }
    return selected;
}

DetectionResult ArmorDetector::detect(const cv::Mat& bgr) {
    if (bgr.empty() || bgr.type() != CV_8UC3) {
        throw std::invalid_argument("需要非空 8-bit 3 通道 BGR 图像");
    }
    const auto started = std::chrono::steady_clock::now();
    const Color color = color_;  // snapshot: one colour per frame
    const cv::Mat mask = brightnessMask(bgr);
    const std::vector<LightBar> bars = findBars(bgr, mask, color);
    std::vector<ArmorDetection> candidates;
    for (std::size_t i = 0; i < bars.size(); ++i) {
        for (std::size_t j = i + 1; j < bars.size(); ++j) {
            if (pairContainsThirdBar(bars, i, j)) continue;
            auto armor = makeCandidate(bars[i], bars[j], color);
            if (armor.has_value()) {
                candidates.push_back(std::move(*armor));
            }
        }
    }
    DetectionResult result;
    result.armors = deduplicate(std::move(candidates));
    result.bars = bars;
    result.elapsedMs =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
    return result;
}

DetectionResult ArmorDetector::detectInRoi(const cv::Mat& bgr, const cv::Rect& roi) {
    if (bgr.empty() || bgr.type() != CV_8UC3) {
        throw std::invalid_argument("需要非空 8-bit 3 通道 BGR 图像");
    }
    const cv::Rect clipped = roi & cv::Rect(0, 0, bgr.cols, bgr.rows);
    if (clipped.empty()) return DetectionResult{};
    DetectionResult result = detect(bgr(clipped));
    offsetDetection(result, clipped.x, clipped.y);
    result.roiUsed = true;
    return result;
}

void offsetDetection(DetectionResult& result, int dx, int dy) {
    for (LightBar& bar : result.bars) {
        bar.cx += static_cast<double>(dx);
        bar.cy += static_cast<double>(dy);
    }
    for (ArmorDetection& armor : result.armors) {
        armor.cx += static_cast<double>(dx);
        armor.cy += static_cast<double>(dy);
        armor.leftBar.cx += static_cast<double>(dx);
        armor.leftBar.cy += static_cast<double>(dy);
        armor.rightBar.cx += static_cast<double>(dx);
        armor.rightBar.cy += static_cast<double>(dy);
    }
}

}  // namespace rmv
