#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/videoio.hpp>

#include "rmv/config.hpp"
#include "rmv/types.hpp"

namespace rmv {

class CameraError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

class CameraSource {
public:
    virtual ~CameraSource() = default;
    virtual std::optional<Frame> read() = 0;
    virtual double fps() const = 0;
    virtual void close() {}
    virtual std::uint64_t droppedFrames() const { return 0; }
    virtual bool supportsExposureEv() const { return false; }
    virtual void setExposureEv(double ev) {
        (void)ev;
        throw CameraError("当前摄像头来源不支持曝光补偿调节（仅 CSI 摄像头支持）");
    }
};

// Splits a concatenated MJPEG byte stream into complete JPEG images.
class MjpegFramer {
public:
    std::vector<std::vector<std::uint8_t>> feed(const std::uint8_t* data, std::size_t length);
    void reset() { buffer_.clear(); }

private:
    std::vector<std::uint8_t> buffer_;
};

class OpenCvCameraSource final : public CameraSource {
public:
    OpenCvCameraSource(const CameraConfig& config, const std::string& capture, bool isFile);
    ~OpenCvCameraSource() override;
    std::optional<Frame> read() override;
    double fps() const override { return isFile_ ? fileFps_ : static_cast<double>(config_.fps); }
    void close() override;

private:
    CameraConfig config_;
    cv::VideoCapture capture_;
    bool isFile_ = false;
    bool resizeFrames_ = false;
    double fileFps_ = 30.0;
    double baseTimeS_ = 0.0;
    std::uint64_t sequence_ = 0;
};

#ifdef __linux__
class CsiMjpegSource final : public CameraSource {
public:
    explicit CsiMjpegSource(const CameraConfig& config);
    ~CsiMjpegSource() override;
    std::optional<Frame> read() override;
    double fps() const override { return static_cast<double>(config_.fps); }
    void close() override;
    bool supportsExposureEv() const override { return true; }
    void setExposureEv(double ev) override;
    std::uint64_t droppedFrames() const override { return droppedFrames_; }

private:
    void startProcess();
    void stopProcess();
    void drainAvailableFrames();

    CameraConfig config_;
    int fd_ = -1;
    long long pid_ = -1;
    MjpegFramer framer_;
    std::deque<std::vector<std::uint8_t>> pendingJpegs_;
    std::uint64_t sequence_ = 0;
    std::uint64_t droppedFrames_ = 0;
};
#endif

// Pure argument construction is cross-platform so it can be unit tested off-device.
std::vector<std::string> buildCsiCommand(const std::string& program,
                                         const CameraConfig& config);

std::unique_ptr<CameraSource> createCameraSource(const std::string& source,
                                                 const CameraConfig& config);

}  // namespace rmv
