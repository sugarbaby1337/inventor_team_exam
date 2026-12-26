#include <cstdint>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

#include "rmv/config.hpp"
#include "rmv/protocol.hpp"
#include "test_framework.hpp"
#include "test_util.hpp"

using namespace rmv;
using Bytes = std::vector<std::uint8_t>;

namespace {

std::string hex(const Bytes& bytes) {
    std::ostringstream out;
    out << std::uppercase << std::hex << std::setfill('0');
    for (std::size_t i = 0; i < bytes.size(); ++i) {
        if (i) out << ' ';
        out << std::setw(2) << static_cast<int>(bytes[i]);
    }
    return out.str();
}

AimTelemetry sampleAim() {
    AimTelemetry telemetry;
    telemetry.uptimeMs = 0x12345678u;
    telemetry.frameSeq = 0xABCD0099u;
    telemetry.targetId = 7;
    telemetry.state = TrackingState::Tracking;
    telemetry.color = Color::Red;
    telemetry.confidence = 93;
    telemetry.valid = true;
    telemetry.centerX = 333;
    telemetry.centerY = 240;
    telemetry.width = 86;
    telemetry.height = 46;
    telemetry.errorX = 41;
    telemetry.errorY = -2;
    return telemetry;
}

AimTelemetry invalidAim() {
    AimTelemetry telemetry;
    telemetry.uptimeMs = 1234;
    telemetry.frameSeq = 9;
    telemetry.state = TrackingState::Lost;
    telemetry.color = Color::Blue;
    return telemetry;
}

Ack ackOf(const Bytes& reply) {
    FrameParser parser;
    const auto frames = parser.feed(reply);
    if (frames.size() != 1 || frames.front().type != static_cast<std::uint8_t>(MessageType::Ack)) {
        throw std::runtime_error("reply is not one ACK frame");
    }
    return unpackAckPayload(frames.front().payload);
}

}  // namespace

TEST_CASE(protocol_crc_check_value) {
    const std::string text = "123456789";
    CHECK_EQ(crc16CcittFalse(reinterpret_cast<const std::uint8_t*>(text.data()), text.size()),
             0x29B1);
}

TEST_CASE(protocol_frame_layout_and_roundtrip) {
    const Bytes wire = encodeFrame(static_cast<std::uint8_t>(MessageType::Ping), 0x1234, nullptr, 0);
    CHECK_EQ(wire.size(), kFrameOverhead);
    CHECK_EQ(static_cast<int>(wire[0]), 0xA5);
    CHECK_EQ(static_cast<int>(wire[1]), 0x5A);
    CHECK_EQ(static_cast<int>(wire[2]), 1);
    CHECK_EQ(static_cast<int>(wire[3]), 0x11);
    CHECK_EQ(static_cast<int>(wire[4]), 0x34);
    CHECK_EQ(static_cast<int>(wire[5]), 0x12);
    CHECK_EQ(static_cast<int>(wire[6]), 0);
    FrameParser parser;
    const auto frames = parser.feed(wire);
    CHECK_EQ(frames.size(), std::size_t{1});
    CHECK_EQ(static_cast<int>(frames[0].type), 0x11);
    CHECK_EQ(frames[0].seq, std::uint16_t{0x1234});
    CHECK(frames[0].payload.empty());
    CHECK_EQ(parser.droppedBytes(), std::size_t{0});
    CHECK_EQ(parser.crcErrors(), std::size_t{0});
}

TEST_CASE(protocol_parser_fragmented_concatenated) {
    const Bytes first = encodeFrame(static_cast<std::uint8_t>(MessageType::SetColor), 1, {2});
    const Bytes second = encodeFrame(static_cast<std::uint8_t>(MessageType::Ping), 2);
    Bytes combined = first;
    combined.insert(combined.end(), second.begin(), second.end());
    FrameParser parser;
    std::vector<ProtocolFrame> frames;
    for (const std::uint8_t byte : combined) {
        auto part = parser.feed(&byte, 1);
        frames.insert(frames.end(), part.begin(), part.end());
    }
    CHECK_EQ(frames.size(), std::size_t{2});
    CHECK_EQ(static_cast<int>(frames[0].type), 0x10);
    CHECK(frames[0].payload == Bytes{2});
    CHECK_EQ(static_cast<int>(frames[1].type), 0x11);
    CHECK_EQ(parser.droppedBytes(), std::size_t{0});
    CHECK_EQ(parser.crcErrors(), std::size_t{0});
}

TEST_CASE(protocol_parser_skips_garbage_and_resyncs) {
    const Bytes wire = encodeFrame(static_cast<std::uint8_t>(MessageType::Ping), 7);
    Bytes noisy = {0x00, 0x11, 0xA5, 0x99, 'n', 'o', 'i', 's', 'e', 0xA5};
    noisy.insert(noisy.end(), wire.begin(), wire.end());
    FrameParser parser;
    const auto frames = parser.feed(noisy);
    CHECK_EQ(frames.size(), std::size_t{1});
    CHECK_EQ(frames[0].seq, std::uint16_t{7});
    CHECK(parser.droppedBytes() > 0);
}

TEST_CASE(protocol_parser_crc_error_recovery) {
    Bytes corrupt = encodeFrame(static_cast<std::uint8_t>(MessageType::SetColor), 10, {1});
    corrupt[7] ^= 0x01;
    const Bytes good = encodeFrame(static_cast<std::uint8_t>(MessageType::SetColor), 11, {2});
    FrameParser parser;
    CHECK(parser.feed(corrupt).empty());
    CHECK_EQ(parser.crcErrors(), std::size_t{1});
    const auto frames = parser.feed(good);
    CHECK_EQ(frames.size(), std::size_t{1});
    CHECK_EQ(frames[0].seq, std::uint16_t{11});
    CHECK(frames[0].payload == Bytes{2});
}

TEST_CASE(protocol_encode_limits) {
    CHECK_THROWS_AS(encodeFrame(1, 0, Bytes(65)), ProtocolError);
    CHECK_THROWS_AS(encodeFrame(1, 0, nullptr, 1), ProtocolError);
}

TEST_CASE(protocol_aim_roundtrip_and_invariants) {
    CHECK_EQ(kAimPayloadSize, std::size_t{26});
    const AimTelemetry telemetry = sampleAim();
    const Bytes payload = packAimPayload(telemetry);
    CHECK_EQ(payload.size(), std::size_t{26});
    CHECK(unpackAimPayload(payload) == telemetry);
    const Bytes wire = buildAimFrame(telemetry);
    FrameParser parser;
    const auto frames = parser.feed(wire);
    CHECK_EQ(frames.size(), std::size_t{1});
    CHECK_EQ(static_cast<int>(frames[0].type), 0x01);
    CHECK_EQ(frames[0].seq, std::uint16_t{0x0099});
    CHECK(unpackAimPayload(frames[0].payload) == telemetry);

    const AimTelemetry invalid = invalidAim();
    CHECK(unpackAimPayload(packAimPayload(invalid)) == invalid);
    AimTelemetry bad = sampleAim();
    bad.valid = false;
    CHECK_THROWS_AS(packAimPayload(bad), ProtocolError);
    bad = sampleAim();
    bad.state = TrackingState::Lost;
    CHECK_THROWS_AS(packAimPayload(bad), ProtocolError);
    bad = sampleAim();
    bad.targetId = 0;
    CHECK_THROWS_AS(packAimPayload(bad), ProtocolError);
    bad = sampleAim();
    bad.confidence = 101;
    CHECK_THROWS_AS(packAimPayload(bad), ProtocolError);
    bad = sampleAim();
    bad.errorX = -1001;
    CHECK_THROWS_AS(packAimPayload(bad), ProtocolError);
    AimTelemetry badInvalid = invalidAim();
    badInvalid.errorY = 1;
    CHECK_THROWS_AS(packAimPayload(badInvalid), ProtocolError);

    Bytes payloadBad = payload;
    payloadBad[11] = 9;
    CHECK_THROWS_AS(unpackAimPayload(payloadBad), ProtocolError);
    payloadBad = payload;
    payloadBad[13] |= 0x02;
    CHECK_THROWS_AS(unpackAimPayload(payloadBad), ProtocolError);
    payloadBad = payload;
    payloadBad.pop_back();
    CHECK_THROWS_AS(unpackAimPayload(payloadBad), ProtocolError);
}

TEST_CASE(protocol_golden_wire_vectors) {
    CHECK_EQ(hex(buildPingFrame(0x1234)), std::string("A5 5A 01 11 34 12 00 3A AA"));
    CHECK_EQ(hex(buildSetColorFrame(1, Color::Blue)),
             std::string("A5 5A 01 10 01 00 01 02 2D 2A"));
    CHECK_EQ(hex(buildAckFrame(1, 0x10, AckResult::Ok)),
             std::string("A5 5A 01 80 01 00 02 10 00 CD 5A"));
    AimTelemetry telemetry;
    telemetry.uptimeMs = 1000;
    telemetry.frameSeq = 42;
    telemetry.targetId = 3;
    telemetry.state = TrackingState::Tracking;
    telemetry.color = Color::Red;
    telemetry.confidence = 95;
    telemetry.valid = true;
    telemetry.centerX = 333;
    telemetry.centerY = 240;
    telemetry.width = 86;
    telemetry.height = 46;
    telemetry.errorX = 41;
    telemetry.errorY = -2;
    CHECK_EQ(hex(buildAimFrame(telemetry)),
             std::string("A5 5A 01 01 2A 00 1A E8 03 00 00 2A 00 00 00 03 00 01 01 5F 01 "
                         "4D 01 F0 00 56 00 2E 00 29 00 FE FF 7D 38"));
}

TEST_CASE(protocol_ack_helpers) {
    const Ack ack = ackOf(buildAckFrame(9, 0x10, AckResult::Unsupported));
    CHECK_EQ(static_cast<int>(ack.ackedType), 0x10);
    CHECK(ack.result == AckResult::Unsupported);
    CHECK_THROWS_AS(unpackAckPayload(std::vector<std::uint8_t>{0}), ProtocolError);
}

TEST_CASE(protocol_dispatcher_switch_ack_idempotent) {
    std::vector<Color> changes;
    CommandDispatcher dispatcher(Color::Red, [&](Color color) { changes.push_back(color); });
    auto reply = dispatcher.handle(ProtocolFrame{0x10, 1, {2}});
    CHECK(reply.has_value());
    const Ack first = ackOf(*reply);
    CHECK(first.result == AckResult::Ok);
    CHECK(dispatcher.activeColor() == Color::Blue);
    CHECK_EQ(changes.size(), std::size_t{1});

    reply = dispatcher.handle(ProtocolFrame{0x10, 2, {2}});
    CHECK(reply.has_value());
    CHECK(ackOf(*reply).result == AckResult::Ok);
    CHECK_EQ(changes.size(), std::size_t{1});

    reply = dispatcher.handle(ProtocolFrame{0x10, 3, {0}});
    CHECK(reply.has_value());
    CHECK(ackOf(*reply).result == AckResult::BadArgument);
    CHECK(dispatcher.activeColor() == Color::Blue);

    reply = dispatcher.handle(ProtocolFrame{0x10, 4, {1, 2}});
    CHECK(reply.has_value());
    CHECK(ackOf(*reply).result == AckResult::BadArgument);
    reply = dispatcher.handle(ProtocolFrame{0x11, 5, {0}});
    CHECK(reply.has_value());
    CHECK(ackOf(*reply).result == AckResult::BadArgument);
    reply = dispatcher.handle(ProtocolFrame{0x11, 6, {}});
    CHECK(reply.has_value());
    CHECK(ackOf(*reply).result == AckResult::Ok);
    reply = dispatcher.handle(ProtocolFrame{0x66, 7, {1}});
    CHECK(reply.has_value());
    const Ack unknown = ackOf(*reply);
    CHECK_EQ(static_cast<int>(unknown.ackedType), 0x66);
    CHECK(unknown.result == AckResult::Unsupported);
    CHECK(!dispatcher.handle(ProtocolFrame{0x01, 8, {}}).has_value());
    CHECK(!dispatcher.handle(ProtocolFrame{0x80, 9, {1, 2}}).has_value());
}

TEST_CASE(config_example_matches_defaults) {
    const AppConfig config = loadConfig(rmvtest::sourceDir() / "config.toml");
    const AppConfig defaults = defaultConfig();
    CHECK(config.targetColor == defaults.targetColor);
    CHECK_EQ(config.camera.source, std::string("csi"));
    CHECK_EQ(config.camera.width, 640);
    CHECK_EQ(config.camera.height, 480);
    CHECK_EQ(config.camera.fps, 60);
    CHECK_NEAR(config.camera.exposureEv, 0.0, 1e-12);
    CHECK_EQ(config.detector.redHueRanges.size(), std::size_t{2});
    CHECK_EQ(config.detector.redHueRanges[0].low, 0);
    CHECK_EQ(config.detector.redHueRanges[0].high, 12);
    CHECK_NEAR(config.detector.minColorFraction, 0.20, 1e-12);
    CHECK_NEAR(config.detector.minBarArea, 12.0, 1e-12);
    CHECK_NEAR(config.detector.minBarHeight, 9.0, 1e-12);
    CHECK_NEAR(config.detector.maxBarAspect, 20.0, 1e-12);
    CHECK_NEAR(config.detector.maxSpacingRatio, 4.0, 1e-12);
    CHECK_NEAR(config.detector.spacingRatioIdeal, 2.40, 1e-12);
    CHECK_NEAR(config.detector.maxCenterYDiffRatio, 1.0, 1e-12);
    CHECK_NEAR(config.tracker.alpha, 0.55, 1e-12);
    CHECK_EQ(config.serial.port, std::string("/dev/serial0"));
    CHECK_EQ(config.serial.baud, 115200);
    CHECK(config.calibration.enabled);
    CHECK_EQ(config.calibration.file, std::string("camera.yml"));
    CHECK_EQ(config.calibration.boardCols, 9);
    CHECK_EQ(config.calibration.boardRows, 6);
    CHECK_NEAR(config.calibration.squareMm, 19.7359, 1e-9);
    CHECK_EQ(config.calibration.minImages, 8);
    CHECK_THROWS_AS(loadConfig(rmvtest::freshDir("config_missing") / "nope.toml"), ConfigError);
}

TEST_CASE(config_partial_override_and_coercion) {
    const auto dir = rmvtest::freshDir("config_override");
    const auto path = rmvtest::writeText(
        dir / "config.toml",
        "target_color = \"BLUE\"\n"
        "[camera]\n"
        "source = \"usb:1\"\n"
        "width = 1280\nheight = 720\nfps = 60\nexposure_ev = -1.5\nfourcc = \"YUYV\"\nbuffer_count = 2\n"
        "[tracker]\n"
        "alpha = 1\nbeta = 0\nreacquire_window_s = 0.2\nmax_dt_s = 0.1\n"
        "[serial]\n"
        "enabled = false\nport = \"  /dev/ttyUSB0  \"\nbaud = 921600\n"
        "[calibration]\n"
        "enabled = true\nfile = \"calib/my.yml\"\nboard_cols = 7\nboard_rows = 5\n"
        "square_mm = 25.0\nmin_images = 12\n");
    const AppConfig config = loadConfig(path);
    CHECK(config.targetColor == Color::Blue);
    CHECK_EQ(config.camera.width, 1280);
    CHECK_EQ(config.camera.height, 720);
    CHECK_EQ(config.camera.fps, 60);
    CHECK_NEAR(config.camera.exposureEv, -1.5, 1e-12);
    CHECK_EQ(config.serial.port, std::string("/dev/ttyUSB0"));
    CHECK(!config.serial.enabled);
    CHECK_EQ(config.serial.baud, 921600);
    CHECK_NEAR(config.tracker.alpha, 1.0, 1e-12);
    CHECK_NEAR(config.tracker.beta, 0.0, 1e-12);
    CHECK(config.calibration.enabled);
    CHECK_EQ(config.calibration.file, std::string("calib/my.yml"));
    CHECK_EQ(config.calibration.boardCols, 7);
    CHECK_EQ(config.calibration.boardRows, 5);
    CHECK_NEAR(config.calibration.squareMm, 25.0, 1e-12);
    CHECK_EQ(config.calibration.minImages, 12);
}

TEST_CASE(config_invalid_values_are_rejected) {
    const std::vector<std::string> invalid = {
        "target_color = \"green\"\n",
        "surprise = 1\n",
        "[camera]\nunknown = 1\n",
        "[camera]\nwidth = 10\n",
        "[camera]\nheight = 4\n",
        "[camera]\nfps = 0\n",
        "[camera]\nexposure_ev = 3.1\n",
        "[camera]\nexposure_ev = -3.1\n",
        "[camera]\nexposure_ev = \"bright\"\n",
        "[camera]\nfourcc = \"TOOLONG\"\n",
        "[camera]\nbuffer_count = 0\n",
        "[camera]\nsource = \"   \"\n",
        "[detector]\nred_hue_ranges = [[12, 0]]\n",
        "[detector]\nblue_hue_ranges = [[0, 180]]\n",
        "[detector]\nblue_hue_ranges = []\n",
        "[detector]\nmin_value = 256\n",
        "[detector]\nmin_color_fraction = 1.1\n",
        "[detector]\nmin_color_fraction = -0.1\n",
        "[detector]\nmin_saturation = 256\n",
        "[detector]\nmorph_kernel = 4\n",
        "[detector]\nmorph_kernel = 2\n",
        "[detector]\nmin_spacing_ratio = 4.0\nmax_spacing_ratio = 3.0\n",
        "[detector]\nmin_armor_aspect = 5.0\nmax_armor_aspect = 4.0\n",
        "[detector]\nmax_bar_tilt_deg = 95.0\n",
        "[detector]\nmax_tilt_diff_deg = 0.0\n",
        "[detector]\nmin_bar_fill = 0.0\n",
        "[detector]\nmin_confidence = 1.1\n",
        "[detector]\nmin_value = true\n",
        "[detector]\nmin_height_ratio = \"wide\"\n",
        "[tracker]\nalpha = 0.0\n",
        "[tracker]\nbeta = 1.1\n",
        "[tracker]\nmax_dt_s = 0.0\n",
        "[tracker]\nmax_dt_s = 0.3\nreacquire_window_s = 0.2\n",
        "[tracker]\nassoc_gate_ratio = 0.0\n",
        "[tracker]\nassoc_gate_min_px = -1.0\n",
        "[tracker]\nreacquire_center_weight = 1.1\n",
        "[tracker]\nalpha = \"fast\"\n",
        "[serial]\nenabled = \"yes\"\n",
        "[serial]\nbaud = 0\n",
        "[serial]\nwrite_timeout_s = 0.0\n",
        "[serial]\nport = \"\"\n",
        "[calibration]\nboard_cols = 1\n",
        "[calibration]\nboard_rows = 30\n",
        "[calibration]\nsquare_mm = 0.0\n",
        "[calibration]\nmin_images = 2\n",
        "[calibration]\nfile = \"\"\n",
        "[calibration]\nenabled = \"yes\"\n",
        "[calibration]\nunknown = 1\n",
        "[camera\nwidth = 640\n",
        "[camera]\nwidth = 640\nwidth = 320\n",
        "mystery = [1, 2]\n",
    };
    const auto dir = rmvtest::freshDir("config_invalid");
    for (std::size_t index = 0; index < invalid.size(); ++index) {
        const auto path = dir / ("bad_" + std::to_string(index) + ".toml");
        rmvtest::writeText(path, invalid[index]);
        CHECK_THROWS_AS(loadConfig(path), ConfigError);
    }
}

TEST_CASE(config_color_parse) {
    CHECK(parseColor("red") == Color::Red);
    CHECK(parseColor(" RED ") == Color::Red);
    CHECK(parseColor("r") == Color::Red);
    CHECK(parseColor("blue") == Color::Blue);
    CHECK(parseColor("B") == Color::Blue);
    CHECK_THROWS_AS(parseColor("green"), std::invalid_argument);
    CHECK_THROWS_AS(parseColor(""), std::invalid_argument);
}
