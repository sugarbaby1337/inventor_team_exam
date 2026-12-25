#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "rmv/config.hpp"
#include "rmv/detector.hpp"
#include "rmv/protocol.hpp"
#include "rmv/tracker.hpp"

namespace rmv {

struct ProcessResult {
    DetectionResult detection;
    TrackResult track;
    AimTelemetry telemetry;
    double elapsedMs = 0.0;
};

class VisionPipeline {
public:
    explicit VisionPipeline(AppConfig config = defaultConfig());

    Color color() const { return color_; }
    std::uint32_t frameSeq() const { return frameSeq_; }
    bool setColor(Color color);
    bool setColor(const std::string& color) { return setColor(parseColor(color)); }
    std::optional<std::vector<std::uint8_t>> handleCommand(const ProtocolFrame& frame);
    ProcessResult process(const cv::Mat& image, double timestampS);

private:
    void applyColor(Color color);
    ProcessResult processImpl(const cv::Mat& image, double timestampS);

    AppConfig config_;
    Color color_;
    ArmorDetector detector_;
    TargetTracker tracker_;
    CommandDispatcher dispatcher_;
    std::optional<double> startTimeS_;
    std::uint32_t frameSeq_ = 0;
};

}  // namespace rmv
