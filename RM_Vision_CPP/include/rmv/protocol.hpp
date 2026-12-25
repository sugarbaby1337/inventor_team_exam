#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <stdexcept>
#include <vector>

#include "rmv/types.hpp"

namespace rmv {

class ProtocolError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

constexpr std::uint8_t kSof0 = 0xA5;
constexpr std::uint8_t kSof1 = 0x5A;
constexpr std::uint8_t kProtocolVersion = 1;
constexpr std::size_t kHeaderSize = 7;
constexpr std::size_t kCrcSize = 2;
constexpr std::size_t kFrameOverhead = kHeaderSize + kCrcSize;
constexpr std::size_t kMaxPayload = 64;
constexpr std::size_t kAimPayloadSize = 26;

enum class MessageType : std::uint8_t {
    Aim = 0x01,
    SetColor = 0x10,
    Ping = 0x11,
    Ack = 0x80,
};

enum class AckResult : std::uint8_t { Ok = 0, BadArgument = 1, Unsupported = 2 };

struct ProtocolFrame {
    std::uint8_t type = 0;
    std::uint16_t seq = 0;
    std::vector<std::uint8_t> payload;
};

struct AimTelemetry {
    std::uint32_t uptimeMs = 0;
    std::uint32_t frameSeq = 0;
    std::uint16_t targetId = 0;
    TrackingState state = TrackingState::Searching;
    Color color = Color::Red;
    std::uint8_t confidence = 0;
    bool valid = false;
    std::uint16_t centerX = 0;
    std::uint16_t centerY = 0;
    std::uint16_t width = 0;
    std::uint16_t height = 0;
    std::int16_t errorX = 0;
    std::int16_t errorY = 0;

    bool operator==(const AimTelemetry& other) const;
    bool operator!=(const AimTelemetry& other) const { return !(*this == other); }
};

struct Ack {
    std::uint8_t ackedType = 0;
    AckResult result = AckResult::Ok;

    bool operator==(const Ack& other) const {
        return ackedType == other.ackedType && result == other.result;
    }
};

std::uint16_t crc16CcittFalse(const std::uint8_t* data, std::size_t length);
std::uint16_t crc16CcittFalse(const std::vector<std::uint8_t>& data);

std::vector<std::uint8_t> encodeFrame(std::uint8_t type, std::uint16_t seq,
                                       const std::uint8_t* payload = nullptr,
                                       std::size_t payloadLength = 0);
std::vector<std::uint8_t> encodeFrame(std::uint8_t type, std::uint16_t seq,
                                       const std::vector<std::uint8_t>& payload);

class FrameParser {
public:
    std::vector<ProtocolFrame> feed(const std::uint8_t* data, std::size_t length);
    std::vector<ProtocolFrame> feed(const std::vector<std::uint8_t>& data);
    void reset();
    std::size_t droppedBytes() const { return droppedBytes_; }
    std::size_t crcErrors() const { return crcErrors_; }

private:
    std::vector<std::uint8_t> buffer_;
    std::size_t droppedBytes_ = 0;
    std::size_t crcErrors_ = 0;
};

std::vector<std::uint8_t> packAimPayload(const AimTelemetry& telemetry);
AimTelemetry unpackAimPayload(const std::uint8_t* payload, std::size_t length);
inline AimTelemetry unpackAimPayload(const std::vector<std::uint8_t>& payload) {
    return unpackAimPayload(payload.data(), payload.size());
}
AimTelemetry makeInvalidAim(std::uint32_t uptimeMs, std::uint32_t frameSeq,
                            TrackingState state, Color color);
std::vector<std::uint8_t> buildAimFrame(const AimTelemetry& telemetry);
std::vector<std::uint8_t> buildSetColorFrame(std::uint16_t seq, Color color);
std::vector<std::uint8_t> buildPingFrame(std::uint16_t seq);
std::vector<std::uint8_t> buildAckFrame(std::uint16_t seq, std::uint8_t ackedType,
                                        AckResult result);
Ack unpackAckPayload(const std::uint8_t* payload, std::size_t length);
inline Ack unpackAckPayload(const std::vector<std::uint8_t>& payload) {
    return unpackAckPayload(payload.data(), payload.size());
}

class CommandDispatcher {
public:
    using ColorCallback = std::function<void(Color)>;

    CommandDispatcher(Color activeColor, ColorCallback onColorChange = {});
    std::optional<std::vector<std::uint8_t>> handle(const ProtocolFrame& frame);
    void syncColor(Color color) { activeColor_ = color; }
    Color activeColor() const { return activeColor_; }

private:
    Color activeColor_;
    ColorCallback onColorChange_;
};

}  // namespace rmv
