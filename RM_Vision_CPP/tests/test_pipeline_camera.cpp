#include <cmath>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/videoio.hpp>

#include "rmv/camera.hpp"
#include "rmv/calibration.hpp"
#include "rmv/config.hpp"
#include "rmv/pipeline.hpp"
#include "rmv/protocol.hpp"
#include "rmv/synthetic.hpp"
#include "test_framework.hpp"
#include "test_util.hpp"

using namespace rmv;
using Bytes = std::vector<std::uint8_t>;

namespace {

constexpr int kWidth = 640;
constexpr int kHeight = 480;

cv::Mat scene(std::vector<ArmorSpec> armors) {
    return renderScene(kWidth, kHeight, armors, cv::Scalar(30, 33, 38));
}

std::vector<ArmorSpec> one(double cx, double cy, Color color = Color::Red) {
    ArmorSpec value;
    value.cx = cx;
    value.cy = cy;
    value.color = color;
    return {value};
}

ProtocolFrame asFrame(const Bytes& wire) {
    FrameParser parser;
    const auto frames = parser.feed(wire);
    if (frames.size() != 1) throw std::runtime_error("expected one frame");
    return frames.front();
}

Ack replyAck(const std::optional<Bytes>& reply) {
    if (!reply.has_value()) throw std::runtime_error("expected ACK reply");
    const ProtocolFrame frame = asFrame(*reply);
    if (frame.type != static_cast<std::uint8_t>(MessageType::Ack)) {
        throw std::runtime_error("reply is not ACK");
    }
    return unpackAckPayload(frame.payload);
}

}  // namespace

TEST_CASE(pipeline_red_target_telemetry_roundtrip) {
    VisionPipeline pipeline;
    const ProcessResult result = pipeline.process(scene(one(400, 300)), 10.0);
    CHECK(result.track.valid);
    CHECK(result.telemetry.valid);
    CHECK(result.telemetry.state == TrackingState::Tracking);
    CHECK(result.telemetry.color == Color::Red);
    CHECK_EQ(result.telemetry.frameSeq, std::uint32_t{0});
    CHECK_EQ(result.telemetry.uptimeMs, std::uint32_t{0});
    CHECK_EQ(result.telemetry.targetId, std::uint16_t{1});
    CHECK(result.telemetry.confidence > 90);
    CHECK_EQ(result.telemetry.errorX, std::int16_t{250});
    CHECK_EQ(result.telemetry.errorY, std::int16_t{250});
    CHECK_EQ(result.telemetry.centerX, std::uint16_t{400});
    CHECK_EQ(result.telemetry.centerY, std::uint16_t{300});
    CHECK(std::abs(static_cast<int>(result.telemetry.width) - 86) <= 3);
    CHECK(std::abs(static_cast<int>(result.telemetry.height) - 46) <= 2);
    const Bytes wire = buildAimFrame(result.telemetry);
    const ProtocolFrame frame = asFrame(wire);
    CHECK_EQ(static_cast<int>(frame.type), 0x01);
    CHECK_EQ(frame.seq, std::uint16_t{0});
    CHECK(unpackAimPayload(frame.payload) == result.telemetry);
}

TEST_CASE(pipeline_initial_no_target_is_searching_zero) {
    AppConfig config;
    config.targetColor = Color::Blue;
    VisionPipeline pipeline(config);
    const ProcessResult result = pipeline.process(scene(one(320, 240, Color::Red)), 10.0);
    CHECK(!result.track.valid);
    CHECK(!result.telemetry.valid);
    CHECK(result.telemetry.state == TrackingState::Searching);
    CHECK(result.telemetry.color == Color::Blue);
    CHECK_EQ(result.telemetry.targetId, std::uint16_t{0});
    CHECK_EQ(result.telemetry.errorX, 0);
    CHECK_EQ(result.telemetry.errorY, 0);
    CHECK_EQ(result.telemetry.confidence, 0);
    CHECK_EQ(result.telemetry.uptimeMs, std::uint32_t{0});
    const ProcessResult later = pipeline.process(scene({}), 10.25);
    CHECK_EQ(later.telemetry.frameSeq, std::uint32_t{1});
    CHECK_EQ(later.telemetry.uptimeMs, std::uint32_t{250});
    CHECK(later.telemetry.state == TrackingState::Searching);
    CHECK(unpackAimPayload(asFrame(buildAimFrame(later.telemetry)).payload) == later.telemetry);
}

TEST_CASE(pipeline_loss_telemetry_is_canonical_zero) {
    VisionPipeline pipeline;
    const ProcessResult first = pipeline.process(scene(one(440, 300)), 0.0);
    CHECK(first.telemetry.valid);
    CHECK(first.telemetry.errorX > 0);
    CHECK(first.telemetry.errorY > 0);
    CHECK_EQ(first.telemetry.targetId, std::uint16_t{1});
    const ProcessResult lost = pipeline.process(scene({}), 1.0 / 30.0);
    CHECK(!lost.track.valid);
    CHECK(!lost.telemetry.valid);
    CHECK(lost.telemetry.state == TrackingState::Lost);
    CHECK_EQ(lost.telemetry.targetId, std::uint16_t{0});
    CHECK_EQ(lost.telemetry.confidence, 0);
    CHECK_EQ(lost.telemetry.centerX, 0);
    CHECK_EQ(lost.telemetry.centerY, 0);
    CHECK_EQ(lost.telemetry.width, 0);
    CHECK_EQ(lost.telemetry.height, 0);
    CHECK_EQ(lost.telemetry.errorX, 0);
    CHECK_EQ(lost.telemetry.errorY, 0);
    CHECK_EQ(lost.telemetry.frameSeq, std::uint32_t{1});
    CHECK_EQ(lost.telemetry.uptimeMs, std::uint32_t{33});
    const Bytes payload = asFrame(buildAimFrame(lost.telemetry)).payload;
    CHECK_EQ(static_cast<int>(payload[8]), 0);
    CHECK_EQ(static_cast<int>(payload[9]), 0);
    CHECK_EQ(static_cast<int>(payload[10]), static_cast<int>(TrackingState::Lost));
    CHECK_EQ(static_cast<int>(payload[11]), static_cast<int>(Color::Red));
    for (std::size_t i = 12; i < payload.size(); ++i) CHECK_EQ(static_cast<int>(payload[i]), 0);
    for (int index = 0; index < 90; ++index) {
        const ProcessResult later = pipeline.process(scene({}), (index + 2) / 30.0);
        CHECK(!later.telemetry.valid);
        CHECK_EQ(later.telemetry.errorX, 0);
        CHECK_EQ(later.telemetry.errorY, 0);
    }
}

TEST_CASE(pipeline_uart_set_color_switches_and_resets) {
    VisionPipeline pipeline;
    const cv::Mat redImage = scene(one(320, 240, Color::Red));
    const cv::Mat blueImage = scene(one(320, 240, Color::Blue));
    CHECK(pipeline.process(redImage, 0.0).telemetry.valid);
    CHECK_EQ(pipeline.process(redImage, 1.0 / 30.0).telemetry.targetId, std::uint16_t{1});
    const ProtocolFrame request = asFrame(buildSetColorFrame(0x1234, Color::Blue));
    const auto reply = pipeline.handleCommand(request);
    CHECK(reply.has_value());
    const ProtocolFrame replyFrame = asFrame(*reply);
    CHECK_EQ(replyFrame.seq, std::uint16_t{0x1234});
    CHECK(replyAck(reply).result == AckResult::Ok);
    CHECK(pipeline.color() == Color::Blue);

    const ProcessResult oldColour = pipeline.process(redImage, 2.0 / 30.0);
    CHECK(!oldColour.telemetry.valid);
    CHECK(oldColour.telemetry.color == Color::Blue);
    CHECK(oldColour.telemetry.state == TrackingState::Searching);
    CHECK_EQ(oldColour.telemetry.errorX, 0);
    const ProcessResult newColour = pipeline.process(blueImage, 3.0 / 30.0);
    CHECK(newColour.telemetry.valid);
    CHECK(newColour.telemetry.color == Color::Blue);
    CHECK_EQ(newColour.telemetry.targetId, std::uint16_t{1});
    CHECK(newColour.track.detection.has_value());
    if (newColour.track.detection.has_value()) {
        CHECK(newColour.track.detection->color == Color::Blue);
    }

    const auto duplicate = pipeline.handleCommand(asFrame(buildSetColorFrame(0x1235, Color::Blue)));
    CHECK(replyAck(duplicate).result == AckResult::Ok);
    const ProcessResult missing = pipeline.process(scene({}), 4.0 / 30.0);
    CHECK(missing.telemetry.state == TrackingState::Lost);
}

TEST_CASE(pipeline_invalid_commands_and_ping) {
    VisionPipeline pipeline;
    const cv::Mat image = scene(one(320, 240, Color::Red));
    CHECK(pipeline.process(image, 0.0).telemetry.valid);
    struct CommandCase {
        ProtocolFrame frame;
        AckResult expected;
    };
    const std::vector<CommandCase> cases = {
        {ProtocolFrame{0x10, 1, {0}}, AckResult::BadArgument},
        {ProtocolFrame{0x10, 2, {2, 2}}, AckResult::BadArgument},
        {ProtocolFrame{0x11, 3, {1}}, AckResult::BadArgument},
        {ProtocolFrame{0x66, 4, {}}, AckResult::Unsupported},
        {ProtocolFrame{0x11, 5, {}}, AckResult::Ok},
    };
    for (const auto& item : cases) {
        const auto reply = pipeline.handleCommand(item.frame);
        CHECK(reply.has_value());
        if (reply.has_value()) {
            const ProtocolFrame replyFrame = asFrame(*reply);
            CHECK_EQ(replyFrame.seq, item.frame.seq);
            CHECK(replyAck(reply).result == item.expected);
        }
    }
    CHECK(pipeline.color() == Color::Red);
    const ProcessResult after = pipeline.process(image, 1.0 / 30.0);
    CHECK(after.telemetry.valid);
    CHECK_EQ(after.telemetry.targetId, std::uint16_t{1});
    CHECK(!pipeline.handleCommand(ProtocolFrame{0x01, 6, {}}).has_value());
    CHECK(!pipeline.handleCommand(ProtocolFrame{0x80, 7, {1, 2}}).has_value());
}

TEST_CASE(pipeline_local_colour_switch_syncs_dispatcher) {
    VisionPipeline pipeline;
    const cv::Mat redImage = scene(one(320, 240, Color::Red));
    CHECK(!pipeline.setColor(Color::Red));
    CHECK(pipeline.process(redImage, 0.0).telemetry.valid);
    CHECK(!pipeline.setColor(Color::Red));
    CHECK(pipeline.process(scene({}), 1.0 / 30.0).telemetry.state == TrackingState::Lost);
    CHECK(pipeline.setColor(Color::Blue));
    const auto redundant = pipeline.handleCommand(ProtocolFrame{0x10, 8, {2}});
    CHECK(replyAck(redundant).result == AckResult::Ok);
    CHECK(pipeline.color() == Color::Blue);
    const cv::Mat blueImage = scene(one(320, 240, Color::Blue));
    CHECK(pipeline.process(blueImage, 2.0 / 30.0).telemetry.valid);
    CHECK_EQ(pipeline.process(blueImage, 3.0 / 30.0).telemetry.targetId, std::uint16_t{1});
    CHECK(pipeline.setColor(Color::Red));
    CHECK(pipeline.process(scene({}), 4.0 / 30.0).telemetry.state == TrackingState::Searching);
    CHECK_THROWS_AS(pipeline.setColor("green"), std::invalid_argument);
    CHECK(pipeline.color() == Color::Red);
}

TEST_CASE(pipeline_moving_target_is_continuous) {
    AppConfig config;
    config.targetColor = Color::Blue;
    VisionPipeline pipeline(config);
    for (int index = 0; index < 70; ++index) {
        const double timestamp = index / 30.0;
        const double targetX = 200.0 + 150.0 * timestamp;
        const cv::Mat image = scene(one(targetX, 240.0, Color::Blue));
        const ProcessResult result = pipeline.process(image, timestamp);
        CHECK(result.telemetry.valid);
        CHECK(result.telemetry.color == Color::Blue);
        CHECK_EQ(result.telemetry.frameSeq, static_cast<std::uint32_t>(index));
        CHECK_EQ(result.telemetry.targetId, std::uint16_t{1});
        CHECK(result.telemetry.state == TrackingState::Tracking);
        CHECK(result.telemetry.errorX >= -1000 && result.telemetry.errorX <= 1000);
        CHECK(result.telemetry.errorY >= -1000 && result.telemetry.errorY <= 1000);
        CHECK(std::abs(static_cast<double>(result.telemetry.centerX) - targetX) < 14.0);
        CHECK(std::abs(static_cast<double>(result.telemetry.centerY) - 240.0) < 4.0);
        CHECK_EQ(result.telemetry.errorX, static_cast<std::int16_t>(std::lround(result.track.errorX * 1000.0)));
        CHECK_EQ(result.telemetry.errorY, static_cast<std::int16_t>(std::lround(result.track.errorY * 1000.0)));
    }
}

TEST_CASE(pipeline_uses_roi_and_falls_back_on_target_jump) {
    VisionPipeline pipeline;
    const ProcessResult first = pipeline.process(scene(one(320, 240)), 0.0);
    CHECK(first.telemetry.valid);
    CHECK(!first.detection.roiUsed);

    const ProcessResult second = pipeline.process(scene(one(323, 240)), 1.0 / 30.0);
    CHECK(second.telemetry.valid);
    CHECK(second.detection.roiUsed);
    CHECK_NEAR(second.track.centerX, 323.0, 2.0);
    CHECK_NEAR(second.track.centerY, 240.0, 2.0);

    // A sudden >ROI jump must fall back to a full-frame scan instead of reporting lost.
    const ProcessResult jump = pipeline.process(scene(one(560, 240)), 2.0 / 30.0);
    CHECK(jump.telemetry.valid);
    CHECK(!jump.detection.roiUsed);
    CHECK_NEAR(jump.track.centerX, 560.0, 2.0);
}

TEST_CASE(pipeline_undistorter_keeps_raw_frames_when_preview_is_not_due) {
    CameraCalibration calibration;
    calibration.imageWidth = kWidth;
    calibration.imageHeight = kHeight;
    calibration.cameraMatrix = (cv::Mat_<double>(3, 3) << 500.0, 0.0, 320.0, 0.0, 500.0,
                                240.0, 0.0, 0.0, 1.0);
    calibration.distortion = cv::Mat::zeros(1, 5, CV_64F);
    const Undistorter undistorter(calibration);
    VisionPipeline pipeline;

    const ProcessResult first =
        pipeline.process(scene(one(320, 240)), 0.0, &undistorter, false);
    CHECK(first.telemetry.valid);
    CHECK(!first.detection.roiUsed);
    CHECK(first.processedImage.empty());

    const ProcessResult roiOnly =
        pipeline.process(scene(one(323, 240)), 1.0 / 30.0, &undistorter, false);
    CHECK(roiOnly.telemetry.valid);
    CHECK(roiOnly.detection.roiUsed);
    CHECK(roiOnly.processedImage.empty());

    const ProcessResult shown =
        pipeline.process(scene(one(326, 240)), 2.0 / 30.0, &undistorter, true);
    CHECK(shown.telemetry.valid);
    CHECK(shown.detection.roiUsed);
    CHECK_EQ(shown.processedImage.cols, kWidth);
    CHECK_EQ(shown.processedImage.rows, kHeight);
    CHECK_EQ(shown.processedImage.type(), CV_8UC3);
}

TEST_CASE(camera_mjpeg_framer_splits_arbitrary_chunks) {
    const cv::Mat firstImage = scene(one(280, 240));
    const cv::Mat secondImage = scene(one(380, 260));
    Bytes firstJpeg, secondJpeg;
    CHECK(cv::imencode(".jpg", firstImage, firstJpeg));
    CHECK(cv::imencode(".jpg", secondImage, secondJpeg));
    Bytes stream = {0x00, 0x11, 0xFF};
    stream.insert(stream.end(), firstJpeg.begin(), firstJpeg.end());
    stream.insert(stream.end(), secondJpeg.begin(), secondJpeg.end());
    MjpegFramer framer;
    std::vector<Bytes> frames;
    for (const std::uint8_t byte : stream) {
        auto part = framer.feed(&byte, 1);
        for (auto& frame : part) frames.push_back(std::move(frame));
    }
    CHECK_EQ(frames.size(), std::size_t{2});
    if (frames.size() == 2) {
        CHECK(frames[0] == firstJpeg);
        CHECK(frames[1] == secondJpeg);
    }
    // A chunk may contain both frames at once.
    framer.reset();
    frames = framer.feed(stream.data(), stream.size());
    CHECK_EQ(frames.size(), std::size_t{2});
    // Incomplete frame stays buffered.
    framer.reset();
    Bytes partial(firstJpeg.begin(), firstJpeg.begin() + 20);
    CHECK(framer.feed(partial.data(), partial.size()).empty());
    Bytes rest(firstJpeg.begin() + 20, firstJpeg.end());
    auto completed = framer.feed(rest.data(), rest.size());
    CHECK_EQ(completed.size(), std::size_t{1});
    if (!completed.empty()) CHECK(completed[0] == firstJpeg);
}

TEST_CASE(camera_file_source_reads_frames_and_timestamps) {
    const auto dir = rmvtest::freshDir("camera_file");
    const auto path = dir / "input.avi";
    {
        cv::VideoWriter writer(path.string(), cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), 30.0,
                               cv::Size(kWidth, kHeight));
        CHECK(writer.isOpened());
        if (writer.isOpened()) {
            for (int index = 0; index < 3; ++index) {
                writer.write(scene(one(280 + index * 10, 240)));
            }
            writer.release();
        }
    }
    CameraConfig config;
    config.fps = 30;
    std::unique_ptr<CameraSource> source = createCameraSource(path.string(), config);
    CHECK_NEAR(source->fps(), 30.0, 0.5);
    auto first = source->read();
    auto second = source->read();
    auto third = source->read();
    auto end = source->read();
    CHECK(first.has_value() && second.has_value() && third.has_value());
    CHECK(!end.has_value());
    if (first && second && third) {
        CHECK_EQ(first->image.cols, kWidth);
        CHECK_EQ(first->image.rows, kHeight);
        CHECK(first->image.type() == CV_8UC3);
        CHECK_NEAR(second->timestampS - first->timestampS, 1.0 / 30.0, 0.002);
        CHECK_NEAR(third->timestampS - second->timestampS, 1.0 / 30.0, 0.002);
        CHECK_EQ(static_cast<int>(second->sequence), 1);
    }
    source->close();
}

TEST_CASE(camera_factory_rejects_bad_sources) {
    CameraConfig config;
    CHECK_THROWS_AS(createCameraSource("missing_video.mp4", config), CameraError);
    CHECK_THROWS_AS(createCameraSource("", config), CameraError);
    CHECK_THROWS_AS(createCameraSource("usb:abc", config), CameraError);
#ifndef __linux__
    CHECK_THROWS_AS(createCameraSource("csi", config), CameraError);
#endif
}
