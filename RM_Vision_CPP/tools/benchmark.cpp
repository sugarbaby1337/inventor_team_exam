// Synthetic trajectory benchmark + annotated demo for the C++ implementation.
// Results are NOT real-camera, closed-loop gimbal, or Raspberry Pi 4 evidence.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/videoio.hpp>

#include "rmv/calibration.hpp"
#include "rmv/config.hpp"
#include "rmv/overlay.hpp"
#include "rmv/pipeline.hpp"
#include "rmv/synthetic.hpp"

namespace {

double triangleWave(double timestamp, double xMin, double xMax, double speed) {
    const double span = xMax - xMin;
    double phase = std::fmod(timestamp * speed, 2.0 * span);
    if (phase < 0.0) phase += 2.0 * span;
    return phase <= span ? xMin + phase : xMax - (phase - span);
}

double percentile(std::vector<double> values, double fraction) {
    if (values.empty()) return 0.0;
    std::sort(values.begin(), values.end());
    const std::size_t index = std::min<std::size_t>(
        values.size() - 1,
        static_cast<std::size_t>(std::max(0, static_cast<int>(std::ceil(fraction * values.size())) - 1)));
    return values[index];
}

double mean(const std::vector<double>& values) {
    if (values.empty()) return 0.0;
    double sum = 0.0;
    for (const double value : values) sum += value;
    return sum / static_cast<double>(values.size());
}

void writePng(const std::filesystem::path& path, const cv::Mat& image) {
    std::vector<std::uint8_t> encoded;
    if (!cv::imencode(".png", image, encoded)) {
        throw std::runtime_error("无法编码预览图: " + path.string());
    }
    std::ofstream output(path, std::ios::binary);
    output.write(reinterpret_cast<const char*>(encoded.data()),
                 static_cast<std::streamsize>(encoded.size()));
    if (!output) throw std::runtime_error("无法写入预览图: " + path.string());
}

void writeText(const std::filesystem::path& path, const std::string& text) {
    std::ofstream output(path, std::ios::binary);
    output << text;
    if (!output) throw std::runtime_error("无法写入: " + path.string());
}

}  // namespace

int main(int argc, char** argv) {
    std::filesystem::path outDir = "artifacts/cpp_benchmark";
    int frames = 240;
    int width = 640;
    int height = 480;
    double fps = 30.0;
    double speedPxS = 250.0;
    bool makeVideo = true;
    rmv::Color targetColor = rmv::Color::Red;
    std::optional<std::filesystem::path> calibrationPath;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto value = [&]() -> std::string {
            if (i + 1 >= argc) throw std::runtime_error("缺少参数: " + arg);
            return argv[++i];
        };
        try {
            if (arg == "--out") outDir = value();
            else if (arg == "--frames") frames = std::stoi(value());
            else if (arg == "--width") width = std::stoi(value());
            else if (arg == "--height") height = std::stoi(value());
            else if (arg == "--fps") fps = std::stod(value());
            else if (arg == "--speed-px-s") speedPxS = std::stod(value());
            else if (arg == "--color") targetColor = rmv::parseColor(value());
            else if (arg == "--calibration") calibrationPath = value();
            else if (arg == "--no-video") makeVideo = false;
            else if (arg == "--help") {
                std::cout << "用法: rmv_benchmark [--out DIR] [--frames N] [--width W] [--height H] "
                             "[--fps F] [--speed-px-s V] [--color red|blue] "
                             "[--calibration camera.yml] [--no-video]\n";
                return 0;
            } else {
                throw std::runtime_error("未知选项: " + arg);
            }
        } catch (const std::exception& error) {
            std::cerr << "参数错误: " << error.what() << '\n';
            return 2;
        }
    }
    if (frames <= 0 || width <= 0 || height <= 0 || fps <= 0.0 || speedPxS <= 0.0) {
        std::cerr << "frames/width/height/fps/speed-px-s 必须为正数\n";
        return 2;
    }
    try {
        std::filesystem::create_directories(outDir);
        rmv::AppConfig config;
        config.targetColor = targetColor;
        std::optional<rmv::Undistorter> undistorter;
        if (calibrationPath.has_value()) {
            undistorter.emplace(rmv::loadCameraCalibration(*calibrationPath));
        }
        rmv::VisionPipeline pipeline(config);
        const double xMin = 175.0;
        const double xMax = 465.0;
        const int occlusions[][2] = {{75, 85}, {165, 172}};
        std::set<int> occluded;
        for (const auto& range : occlusions) {
            for (int index = range[0]; index < range[1]; ++index) occluded.insert(index);
        }

        std::unique_ptr<cv::VideoWriter> writer;
        if (makeVideo) {
            writer = std::make_unique<cv::VideoWriter>(
                (outDir / "demo.avi").string(),
                cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), fps, cv::Size(width, height));
            if (!writer->isOpened()) {
                throw std::runtime_error("无法创建演示视频 demo.avi");
            }
        }

        int visibleTotal = 0, detectedVisible = 0, trackedVisible = 0;
        int invalidOnEmpty = 0, emptyFrames = 0, wrongColor = 0, invalidNonzero = 0;
        int roiFrames = 0;
        std::vector<double> errorsPx, errorsNorm, detectionMs;
        std::set<int> ids;
        cv::Mat previewTracking;
        cv::Mat previewLost;
        const auto totalStarted = std::chrono::steady_clock::now();

        for (int index = 0; index < frames; ++index) {
            const double timestamp = static_cast<double>(index) / fps;
            const bool visible = occluded.count(index) == 0;
            const double truthX = triangleWave(timestamp, xMin, xMax, speedPxS);
            const double truthY =
                height / 2.0 + 55.0 * std::sin(2.0 * CV_PI * 0.4 * timestamp);
            const double tilt = 10.0 * std::sin(2.0 * CV_PI * 0.25 * timestamp);
            std::vector<rmv::ArmorSpec> armors;
            if (visible) {
                rmv::ArmorSpec spec;
                spec.cx = truthX;
                spec.cy = truthY;
                spec.color = targetColor;
                spec.tiltDeg = tilt;
                armors.push_back(spec);
            }
            const cv::Mat image = rmv::renderScene(width, height, armors, cv::Scalar(30, 33, 38),
                                                   1.5, 1000u + static_cast<std::uint64_t>(index));
            const auto tick = std::chrono::steady_clock::now();
            const rmv::ProcessResult result = pipeline.process(
                image, timestamp, undistorter.has_value() ? &*undistorter : nullptr, false);
            if (result.detection.roiUsed) ++roiFrames;
            detectionMs.push_back(
                std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tick)
                    .count());
            if (result.telemetry.color != targetColor) ++wrongColor;
            if (!result.telemetry.valid &&
                (result.telemetry.targetId != 0 || result.telemetry.confidence != 0 ||
                 result.telemetry.centerX != 0 || result.telemetry.centerY != 0 ||
                 result.telemetry.width != 0 || result.telemetry.height != 0 ||
                 result.telemetry.errorX != 0 || result.telemetry.errorY != 0)) {
                ++invalidNonzero;
            }
            if (visible) {
                ++visibleTotal;
                if (!result.detection.armors.empty()) ++detectedVisible;
                if (result.telemetry.valid) {
                    ++trackedVisible;
                    ids.insert(result.telemetry.targetId);
                    const double error = std::hypot(result.track.centerX - truthX,
                                                    result.track.centerY - truthY);
                    errorsPx.push_back(error);
                    errorsNorm.push_back(error / width);
                }
            } else {
                ++emptyFrames;
                invalidOnEmpty += result.telemetry.valid ? 1 : 0;
            }
            if (writer || index == 45 || index == 168) {
                const cv::Mat canvas = rmv::annotateFrame(
                    image, result.detection, result.track, pipeline.color(), std::nullopt,
                    result.elapsedMs);
                if (writer) writer->write(canvas);
                if (index == 45) previewTracking = canvas.clone();
                if (index == 168) previewLost = canvas.clone();
            }
        }
        if (writer) writer->release();
        const double totalSeconds =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - totalStarted).count();
        if (!previewTracking.empty()) writePng(outDir / "preview_tracking.png", previewTracking);
        if (!previewLost.empty()) writePng(outDir / "preview_lost.png", previewLost);

        const double recall = static_cast<double>(detectedVisible) / std::max(visibleTotal, 1);
        const double validRate = static_cast<double>(trackedVisible) / std::max(visibleTotal, 1);
        const double meanMs = mean(detectionMs);
        const double p95Ms = percentile(detectionMs, 0.95);
        const double throughput = frames / std::max(totalSeconds, 1e-9);
        const double limitPx = width * 0.10;
        const bool checks[] = {
            recall >= 0.98,
            validRate >= 0.98,
            invalidOnEmpty == 0,
            invalidNonzero == 0,
            wrongColor == 0,
            !errorsPx.empty() && *std::max_element(errorsPx.begin(), errorsPx.end()) < limitPx,
        };
        bool allPassed = true;
        for (const bool check : checks) allPassed = allPassed && check;

        std::ostringstream summary;
        summary << "RM Vision C++ synthetic benchmark (NOT real-camera/Pi validation)\n"
                << "================================================================\n"
                << "frames: " << frames << ", visible: " << visibleTotal
                << ", occluded: " << emptyFrames << "\n"
                << "colour: " << rmv::colorLabel(targetColor)
                << " only, wrong-colour reports: " << wrongColor << "\n"
                << std::fixed << std::setprecision(2)
                << "detection recall (visible): " << recall * 100.0 << "%\n"
                << "tracking valid (visible): " << validRate * 100.0 << "%\n"
                << "false valid on occluded frames: " << invalidOnEmpty << "\n"
                << "nonzero fields on invalid frames: " << invalidNonzero << "\n"
                << "localisation error px: mean=" << mean(errorsPx)
                << " p95=" << percentile(errorsPx, 0.95)
                << " max=" << (errorsPx.empty() ? 0.0
                                               : *std::max_element(errorsPx.begin(), errorsPx.end()))
                << "\n10% frame width limit: " << limitPx << " px\n"
                << "host processing: mean=" << meanMs << " ms p95=" << p95Ms << " ms\n"
                << "ROI-used detections: " << roiFrames << "/" << frames << "\n"
                << "host throughput (incl. rendering): " << std::setprecision(1) << throughput
                << " fps\n"
                << "checks: " << (allPassed ? "ALL PASS" : "FAILED") << "\n";
        writeText(outDir / "summary.txt", summary.str());
        std::cout << summary.str();

        std::ostringstream json;
        json << std::fixed << std::setprecision(6)
             << "{\n"
             << "  \"note\": \"Synthetic RGB benchmark only; not real-camera accuracy, "
                "closed-loop gimbal error, or Raspberry Pi 4 FPS.\",\n"
             << "  \"frames\": " << frames << ",\n"
             << "  \"visible_frames\": " << visibleTotal << ",\n"
             << "  \"occluded_frames\": " << emptyFrames << ",\n"
             << "  \"color\": \"" << rmv::colorLabel(targetColor) << "\",\n"
             << "  \"synthetic_target_speed_px_s\": " << speedPxS << ",\n"
             << "  \"detection_recall_on_visible\": " << recall << ",\n"
             << "  \"tracking_valid_rate_on_visible\": " << validRate << ",\n"
             << "  \"false_valid_on_occluded_frames\": " << invalidOnEmpty << ",\n"
             << "  \"invalid_frame_nonzero_fields\": " << invalidNonzero << ",\n"
             << "  \"wrong_color_reports\": " << wrongColor << ",\n"
             << "  \"roi_used_frames\": " << roiFrames << ",\n"
             << "  \"localisation_error_px\": {\"mean\": " << mean(errorsPx)
             << ", \"p95\": " << percentile(errorsPx, 0.95) << ", \"max\": "
             << (errorsPx.empty() ? 0.0
                                  : *std::max_element(errorsPx.begin(), errorsPx.end()))
             << ", \"limit_10pct_frame_width_px\": " << limitPx << "},\n"
             << "  \"localisation_error_fraction_of_frame_width\": {\"mean\": "
             << mean(errorsNorm) << ", \"p95\": " << percentile(errorsNorm, 0.95) << ", \"max\": "
             << (errorsNorm.empty() ? 0.0
                                    : *std::max_element(errorsNorm.begin(), errorsNorm.end()))
             << "},\n"
             << "  \"processing_only\": {\"mean_ms\": " << meanMs << ", \"p95_ms\": " << p95Ms
             << ", \"throughput_fps_on_this_host\": " << throughput << "},\n"
             << "  \"checks\": {\"recall_at_least_98pct\": " << (checks[0] ? "true" : "false")
             << ", \"valid_on_visible_at_least_98pct\": " << (checks[1] ? "true" : "false")
             << ", \"zero_false_valid_on_occluded\": " << (checks[2] ? "true" : "false")
             << ", \"zero_invalid_nonzero_fields\": " << (checks[3] ? "true" : "false")
             << ", \"zero_wrong_color_reports\": " << (checks[4] ? "true" : "false")
             << ", \"localisation_max_below_10pct_width\": " << (checks[5] ? "true" : "false")
             << "}\n}\n";
        writeText(outDir / "metrics.json", json.str());
        return allPassed ? 0 : 1;
    } catch (const std::exception& error) {
        std::cerr << "benchmark 失败: " << error.what() << '\n';
        return 2;
    }
}
