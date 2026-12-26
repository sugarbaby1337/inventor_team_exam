#include "rmv/pipeline.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace rmv {
namespace {

int clipInt(double value, int lower, int upper) {
    const long long rounded = std::llround(value);
    return static_cast<int>(std::max<long long>(lower, std::min<long long>(upper, rounded)));
}

}  // namespace

VisionPipeline::VisionPipeline(AppConfig config)
    : config_(validateConfig(std::move(config))),
      color_(config_.targetColor),
      detector_(config_.detector, color_),
      tracker_(config_.tracker),
      dispatcher_(color_, [this](Color color) { applyColor(color); }) {}

void VisionPipeline::applyColor(Color color) {
    color_ = color;
    detector_.setColor(color);
    tracker_.reset();
}

bool VisionPipeline::setColor(Color color) {
    const bool changed = color != color_;
    dispatcher_.syncColor(color);
    if (changed) {
        applyColor(color);
    }
    return changed;
}

std::optional<std::vector<std::uint8_t>> VisionPipeline::handleCommand(const ProtocolFrame& frame) {
    return dispatcher_.handle(frame);
}

ProcessResult VisionPipeline::process(const cv::Mat& image, double timestampS) {
    return processImpl(image, timestampS);
}

ProcessResult VisionPipeline::processImpl(const cv::Mat& image, double timestampS) {
    if (!startTimeS_.has_value()) {
        startTimeS_ = timestampS;
    }
    const std::uint32_t frameSeq = frameSeq_;
    frameSeq_ = static_cast<std::uint32_t>(frameSeq_ + 1u);

    DetectionResult detection;
    const std::optional<SearchRegion> roi =
        tracker_.searchRegion(timestampS, std::make_pair(image.cols, image.rows));
    if (roi.has_value()) {
        detection = detector_.detectInRoi(
            image, cv::Rect(roi->x, roi->y, roi->width, roi->height));
        if (detection.armors.empty()) {
            // Sudden jump, occlusion or reacquire: never lose the target because of the
            // speed optimization. An empty ROI immediately pays for one full-frame scan.
            detection = detector_.detect(image);
        }
    } else {
        detection = detector_.detect(image);
    }
    TrackResult track = tracker_.update(detection.armors, timestampS,
                                        std::make_pair(image.cols, image.rows));
    const double uptimeValue = (timestampS - *startTimeS_) * 1000.0;
    const std::uint32_t uptimeMs =
        uptimeValue <= 0.0
            ? 0u
            : (uptimeValue >= static_cast<double>(std::numeric_limits<std::uint32_t>::max())
                   ? std::numeric_limits<std::uint32_t>::max()
                   : static_cast<std::uint32_t>(std::llround(uptimeValue)));
    AimTelemetry telemetry;
    if (track.valid) {
        telemetry = AimTelemetry{
            uptimeMs,
            frameSeq,
            track.targetId,
            TrackingState::Tracking,
            color_,
            static_cast<std::uint8_t>(clipInt(track.confidence * 100.0, 0, 100)),
            true,
            static_cast<std::uint16_t>(clipInt(track.centerX, 0, 65535)),
            static_cast<std::uint16_t>(clipInt(track.centerY, 0, 65535)),
            static_cast<std::uint16_t>(clipInt(track.width, 0, 65535)),
            static_cast<std::uint16_t>(clipInt(track.height, 0, 65535)),
            static_cast<std::int16_t>(clipInt(track.errorX * 1000.0, -1000, 1000)),
            static_cast<std::int16_t>(clipInt(track.errorY * 1000.0, -1000, 1000)),
        };
    } else {
        telemetry = makeInvalidAim(uptimeMs, frameSeq, track.state, color_);
    }
    ProcessResult result;
    result.detection = std::move(detection);
    result.track = std::move(track);
    result.telemetry = telemetry;
    result.elapsedMs = result.detection.elapsedMs;
    return result;
}

}  // namespace rmv
