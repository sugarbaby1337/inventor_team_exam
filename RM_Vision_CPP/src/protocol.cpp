#include "rmv/protocol.hpp"

#include <algorithm>
#include <limits>

namespace rmv {
namespace {

void appendU16(std::vector<std::uint8_t>& out, std::uint16_t value) {
    out.push_back(static_cast<std::uint8_t>(value & 0xFFu));
    out.push_back(static_cast<std::uint8_t>((value >> 8) & 0xFFu));
}

void appendU32(std::vector<std::uint8_t>& out, std::uint32_t value) {
    for (int shift = 0; shift < 32; shift += 8) {
        out.push_back(static_cast<std::uint8_t>((value >> shift) & 0xFFu));
    }
}

std::uint16_t readU16(const std::uint8_t* data) {
    return static_cast<std::uint16_t>(static_cast<std::uint16_t>(data[0]) |
                                      (static_cast<std::uint16_t>(data[1]) << 8));
}

std::uint32_t readU32(const std::uint8_t* data) {
    return static_cast<std::uint32_t>(data[0]) |
           (static_cast<std::uint32_t>(data[1]) << 8) |
           (static_cast<std::uint32_t>(data[2]) << 16) |
           (static_cast<std::uint32_t>(data[3]) << 24);
}

bool isTracking(TrackingState state) { return state == TrackingState::Tracking; }
bool isColor(Color color) { return color == Color::Red || color == Color::Blue; }

void require(bool condition, const std::string& message) {
    if (!condition) {
        throw ProtocolError(message);
    }
}

}  // namespace

bool AimTelemetry::operator==(const AimTelemetry& other) const {
    return uptimeMs == other.uptimeMs && frameSeq == other.frameSeq &&
           targetId == other.targetId && state == other.state && color == other.color &&
           confidence == other.confidence && valid == other.valid &&
           centerX == other.centerX && centerY == other.centerY && width == other.width &&
           height == other.height && errorX == other.errorX && errorY == other.errorY;
}

std::uint16_t crc16CcittFalse(const std::uint8_t* data, std::size_t length) {
    std::uint16_t crc = 0xFFFFu;
    for (std::size_t i = 0; i < length; ++i) {
        crc ^= static_cast<std::uint16_t>(static_cast<std::uint16_t>(data[i]) << 8);
        for (int bit = 0; bit < 8; ++bit) {
            if ((crc & 0x8000u) != 0u) {
                crc = static_cast<std::uint16_t>((crc << 1) ^ 0x1021u);
            } else {
                crc = static_cast<std::uint16_t>(crc << 1);
            }
        }
    }
    return crc;
}

std::uint16_t crc16CcittFalse(const std::vector<std::uint8_t>& data) {
    return crc16CcittFalse(data.data(), data.size());
}

std::vector<std::uint8_t> encodeFrame(std::uint8_t type, std::uint16_t seq,
                                       const std::uint8_t* payload,
                                       std::size_t payloadLength) {
    if (payloadLength > kMaxPayload) {
        throw ProtocolError("payload 超过 " + std::to_string(kMaxPayload) + " 字节");
    }
    if (payloadLength > 0 && payload == nullptr) {
        throw ProtocolError("payload 为空指针");
    }
    std::vector<std::uint8_t> frame;
    frame.reserve(kFrameOverhead + payloadLength);
    frame.push_back(kSof0);
    frame.push_back(kSof1);
    frame.push_back(kProtocolVersion);
    frame.push_back(type);
    appendU16(frame, seq);
    frame.push_back(static_cast<std::uint8_t>(payloadLength));
    if (payloadLength > 0) {
        frame.insert(frame.end(), payload, payload + payloadLength);
    }
    const std::uint16_t crc = crc16CcittFalse(frame.data() + 2, 5u + payloadLength);
    appendU16(frame, crc);
    return frame;
}

std::vector<std::uint8_t> encodeFrame(std::uint8_t type, std::uint16_t seq,
                                       const std::vector<std::uint8_t>& payload) {
    return encodeFrame(type, seq, payload.empty() ? nullptr : payload.data(), payload.size());
}

std::vector<ProtocolFrame> FrameParser::feed(const std::uint8_t* data, std::size_t length) {
    if (length > 0 && data != nullptr) {
        buffer_.insert(buffer_.end(), data, data + length);
    }
    std::vector<ProtocolFrame> frames;
    const std::uint8_t sof[2] = {kSof0, kSof1};
    for (;;) {
        const auto startIt = std::search(buffer_.begin(), buffer_.end(), sof, sof + 2);
        if (startIt == buffer_.end()) {
            const bool keepLast = !buffer_.empty() && buffer_.back() == kSof0;
            const std::size_t remove = buffer_.size() - (keepLast ? 1u : 0u);
            droppedBytes_ += remove;
            if (keepLast) {
                buffer_.erase(buffer_.begin(), buffer_.end() - 1);
            } else {
                buffer_.clear();
            }
            break;
        }
        const std::size_t start = static_cast<std::size_t>(startIt - buffer_.begin());
        if (start > 0) {
            droppedBytes_ += start;
            buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(start));
        }
        if (buffer_.size() < kHeaderSize) {
            break;
        }
        const std::uint8_t version = buffer_[2];
        const std::uint8_t payloadLength = buffer_[6];
        if (version != kProtocolVersion || payloadLength > kMaxPayload) {
            ++droppedBytes_;
            buffer_.erase(buffer_.begin());
            continue;
        }
        const std::size_t total = kFrameOverhead + payloadLength;
        if (buffer_.size() < total) {
            break;
        }
        const std::uint16_t expectedCrc = readU16(buffer_.data() + 7u + payloadLength);
        const std::uint16_t computedCrc = crc16CcittFalse(buffer_.data() + 2, 5u + payloadLength);
        if (expectedCrc != computedCrc) {
            ++crcErrors_;
            ++droppedBytes_;
            buffer_.erase(buffer_.begin());
            continue;
        }
        ProtocolFrame frame;
        frame.type = buffer_[3];
        frame.seq = readU16(buffer_.data() + 4);
        frame.payload.assign(buffer_.begin() + 7, buffer_.begin() + 7 + payloadLength);
        frames.push_back(std::move(frame));
        buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(total));
    }
    return frames;
}

std::vector<ProtocolFrame> FrameParser::feed(const std::vector<std::uint8_t>& data) {
    return feed(data.data(), data.size());
}

void FrameParser::reset() {
    buffer_.clear();
    droppedBytes_ = 0;
    crcErrors_ = 0;
}

AimTelemetry makeInvalidAim(std::uint32_t uptimeMs, std::uint32_t frameSeq,
                            TrackingState state, Color color) {
    require(!isTracking(state), "无效目标不能使用 TRACKING 状态");
    require(isColor(color), "AIM.color 必须是 RED 或 BLUE");
    AimTelemetry telemetry;
    telemetry.uptimeMs = uptimeMs;
    telemetry.frameSeq = frameSeq;
    telemetry.state = state;
    telemetry.color = color;
    return telemetry;
}

std::vector<std::uint8_t> packAimPayload(const AimTelemetry& telemetry) {
    require(isColor(telemetry.color), "AIM.color 必须是 RED 或 BLUE");
    const std::uint8_t stateValue = toInt(telemetry.state);
    require(stateValue <= 2, "AIM.state 枚举值无效");
    if (telemetry.valid) {
        require(telemetry.state == TrackingState::Tracking, "有效目标必须使用 TRACKING 状态");
        require(telemetry.targetId != 0, "有效目标的 target_id 不能为 0");
    } else {
        require(telemetry.state != TrackingState::Tracking, "无效目标不能使用 TRACKING 状态");
        require(telemetry.targetId == 0 && telemetry.confidence == 0 &&
                    telemetry.centerX == 0 && telemetry.centerY == 0 &&
                    telemetry.width == 0 && telemetry.height == 0 &&
                    telemetry.errorX == 0 && telemetry.errorY == 0,
                "无效目标必须携带全零的 ID/几何/误差/置信度");
    }
    require(telemetry.confidence <= 100, "AIM 字段 confidence 超出范围 [0, 100]");
    require(telemetry.errorX >= -1000 && telemetry.errorX <= 1000 &&
                telemetry.errorY >= -1000 && telemetry.errorY <= 1000,
            "AIM 字段 error 超出范围 [-1000, 1000]");

    std::vector<std::uint8_t> payload;
    payload.reserve(kAimPayloadSize);
    appendU32(payload, telemetry.uptimeMs);
    appendU32(payload, telemetry.frameSeq);
    appendU16(payload, telemetry.targetId);
    payload.push_back(stateValue);
    payload.push_back(toInt(telemetry.color));
    payload.push_back(telemetry.confidence);
    payload.push_back(telemetry.valid ? 1u : 0u);
    appendU16(payload, telemetry.centerX);
    appendU16(payload, telemetry.centerY);
    appendU16(payload, telemetry.width);
    appendU16(payload, telemetry.height);
    appendU16(payload, static_cast<std::uint16_t>(telemetry.errorX));
    appendU16(payload, static_cast<std::uint16_t>(telemetry.errorY));
    return payload;
}

AimTelemetry unpackAimPayload(const std::uint8_t* payload, std::size_t length) {
    require(payload != nullptr && length == kAimPayloadSize,
            "AIM payload 长度应为 " + std::to_string(kAimPayloadSize));
    const std::uint8_t flags = payload[13];
    require((flags & static_cast<std::uint8_t>(~0x01u)) == 0, "AIM 含未知 flags");
    require(payload[10] <= 2, "AIM state 枚举值无效");
    require(payload[11] == 1 || payload[11] == 2, "AIM color 枚举值无效");

    AimTelemetry telemetry;
    telemetry.uptimeMs = readU32(payload);
    telemetry.frameSeq = readU32(payload + 4);
    telemetry.targetId = readU16(payload + 8);
    telemetry.state = static_cast<TrackingState>(payload[10]);
    telemetry.color = static_cast<Color>(payload[11]);
    telemetry.confidence = payload[12];
    telemetry.valid = (flags & 0x01u) != 0;
    telemetry.centerX = readU16(payload + 14);
    telemetry.centerY = readU16(payload + 16);
    telemetry.width = readU16(payload + 18);
    telemetry.height = readU16(payload + 20);
    telemetry.errorX = static_cast<std::int16_t>(readU16(payload + 22));
    telemetry.errorY = static_cast<std::int16_t>(readU16(payload + 24));
    (void)packAimPayload(telemetry);  // canonical valid/invalid invariants
    return telemetry;
}

std::vector<std::uint8_t> buildAimFrame(const AimTelemetry& telemetry) {
    const std::vector<std::uint8_t> payload = packAimPayload(telemetry);
    return encodeFrame(static_cast<std::uint8_t>(MessageType::Aim),
                       static_cast<std::uint16_t>(telemetry.frameSeq & 0xFFFFu), payload);
}

std::vector<std::uint8_t> buildSetColorFrame(std::uint16_t seq, Color color) {
    require(isColor(color), "SET_COLOR 颜色无效");
    const std::uint8_t payload = toInt(color);
    return encodeFrame(static_cast<std::uint8_t>(MessageType::SetColor), seq, &payload, 1u);
}

std::vector<std::uint8_t> buildPingFrame(std::uint16_t seq) {
    return encodeFrame(static_cast<std::uint8_t>(MessageType::Ping), seq);
}

std::vector<std::uint8_t> buildAckFrame(std::uint16_t seq, std::uint8_t ackedType,
                                        AckResult result) {
    std::uint8_t payload[2] = {ackedType, static_cast<std::uint8_t>(result)};
    return encodeFrame(static_cast<std::uint8_t>(MessageType::Ack), seq, payload, 2u);
}

Ack unpackAckPayload(const std::uint8_t* payload, std::size_t length) {
    require(payload != nullptr && length == 2u, "ACK payload 长度应为 2");
    require(payload[1] <= static_cast<std::uint8_t>(AckResult::Unsupported),
            "ACK result 值无效");
    return Ack{payload[0], static_cast<AckResult>(payload[1])};
}

CommandDispatcher::CommandDispatcher(Color activeColor, ColorCallback onColorChange)
    : activeColor_(activeColor), onColorChange_(std::move(onColorChange)) {}

std::optional<std::vector<std::uint8_t>> CommandDispatcher::handle(const ProtocolFrame& frame) {
    const std::uint8_t type = frame.type;
    if (type == static_cast<std::uint8_t>(MessageType::Aim) ||
        type == static_cast<std::uint8_t>(MessageType::Ack)) {
        return std::nullopt;
    }
    if (type == static_cast<std::uint8_t>(MessageType::SetColor)) {
        if (frame.payload.size() != 1 ||
            (frame.payload[0] != toInt(Color::Red) && frame.payload[0] != toInt(Color::Blue))) {
            return buildAckFrame(frame.seq, type, AckResult::BadArgument);
        }
        const Color requested = static_cast<Color>(frame.payload[0]);
        const bool changed = requested != activeColor_;
        activeColor_ = requested;
        if (changed && onColorChange_) {
            onColorChange_(requested);
        }
        return buildAckFrame(frame.seq, type, AckResult::Ok);
    }
    if (type == static_cast<std::uint8_t>(MessageType::Ping)) {
        if (!frame.payload.empty()) {
            return buildAckFrame(frame.seq, type, AckResult::BadArgument);
        }
        return buildAckFrame(frame.seq, type, AckResult::Ok);
    }
    return buildAckFrame(frame.seq, type, AckResult::Unsupported);
}

}  // namespace rmv
