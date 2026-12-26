#include "rmv/camera.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <sstream>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#ifdef __linux__
#include <csignal>
#include <fcntl.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

namespace rmv {
namespace {

double steadySeconds() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

std::string trim(std::string text) {
    const auto first = text.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) {
        return {};
    }
    const auto last = text.find_last_not_of(" \t\r\n");
    return text.substr(first, last - first + 1);
}

bool startsWith(const std::string& text, const std::string& prefix) {
    return text.size() >= prefix.size() && text.compare(0, prefix.size(), prefix) == 0;
}

bool allDigits(const std::string& text) {
    return !text.empty() &&
           std::all_of(text.begin(), text.end(),
                       [](unsigned char ch) { return ch >= '0' && ch <= '9'; });
}

}  // namespace

std::vector<std::vector<std::uint8_t>> MjpegFramer::feed(const std::uint8_t* data,
                                                         std::size_t length) {
    if (length > 0 && data != nullptr) {
        buffer_.insert(buffer_.end(), data, data + length);
    }
    std::vector<std::vector<std::uint8_t>> frames;
    const std::uint8_t soi[2] = {0xFF, 0xD8};
    const std::uint8_t eoi[2] = {0xFF, 0xD9};
    for (;;) {
        const auto begin = std::search(buffer_.begin(), buffer_.end(), soi, soi + 2);
        if (begin == buffer_.end()) {
            const bool keepLast = !buffer_.empty() && buffer_.back() == 0xFF;
            buffer_.erase(buffer_.begin(), buffer_.end() - (keepLast ? 1 : 0));
            break;
        }
        if (begin != buffer_.begin()) {
            buffer_.erase(buffer_.begin(), begin);
        }
        const auto end = std::search(buffer_.begin() + 2, buffer_.end(), eoi, eoi + 2);
        if (end == buffer_.end()) {
            if (buffer_.size() > 32u * 1024u * 1024u) {
                throw CameraError("MJPEG 单帧超过 32 MiB，视频流可能已损坏");
            }
            break;
        }
        const auto frameEnd = end + 2;
        frames.emplace_back(buffer_.begin(), frameEnd);
        buffer_.erase(buffer_.begin(), frameEnd);
    }
    return frames;
}

OpenCvCameraSource::OpenCvCameraSource(const CameraConfig& config, const std::string& capture,
                                       bool isFile)
    : config_(config), isFile_(isFile), baseTimeS_(steadySeconds()) {
    fileFps_ = static_cast<double>(config.fps);
    if (isFile_) {
        if (!capture_.open(capture)) {
            throw CameraError("无法打开视频文件: " + capture);
        }
        const double detectedFps = capture_.get(cv::CAP_PROP_FPS);
        if (detectedFps >= 1.0 && detectedFps <= 240.0) {
            fileFps_ = detectedFps;
        }
    } else {
        int index = 0;
        try {
            index = std::stoi(capture);
        } catch (const std::exception&) {
            throw CameraError("无效的摄像头编号: " + capture);
        }
        if (index < 0) {
            throw CameraError("无效的摄像头编号: " + capture);
        }
        if (!capture_.open(index, cv::CAP_V4L2)) {
            capture_.release();
            capture_.open(index);
        }
        if (!capture_.isOpened()) {
            throw CameraError("无法打开 V4L2/USB 摄像头 " + capture +
                              "。检查 `ls -l /dev/video*` 和 `v4l2-ctl --list-devices`。");
        }
        const int fourcc = cv::VideoWriter::fourcc(config_.fourcc[0], config_.fourcc[1],
                                                   config_.fourcc[2], config_.fourcc[3]);
        capture_.set(cv::CAP_PROP_FOURCC, fourcc);
        capture_.set(cv::CAP_PROP_FRAME_WIDTH, config_.width);
        capture_.set(cv::CAP_PROP_FRAME_HEIGHT, config_.height);
        capture_.set(cv::CAP_PROP_FPS, config_.fps);
        capture_.set(cv::CAP_PROP_BUFFERSIZE, 1);
        const int actualWidth = static_cast<int>(std::lround(capture_.get(cv::CAP_PROP_FRAME_WIDTH)));
        const int actualHeight = static_cast<int>(std::lround(capture_.get(cv::CAP_PROP_FRAME_HEIGHT)));
        resizeFrames_ = actualWidth > 0 && actualHeight > 0 &&
                        (actualWidth != config_.width || actualHeight != config_.height);
    }
}

OpenCvCameraSource::~OpenCvCameraSource() { close(); }

std::optional<Frame> OpenCvCameraSource::read() {
    cv::Mat image;
    if (!capture_.read(image) || image.empty()) {
        if (isFile_) {
            return std::nullopt;
        }
        throw CameraError("USB/V4L2 摄像头取帧失败（设备可能已断开）");
    }
    if (image.channels() == 1) {
        cv::cvtColor(image, image, cv::COLOR_GRAY2BGR);
    } else if (image.channels() == 4) {
        cv::cvtColor(image, image, cv::COLOR_BGRA2BGR);
    }
    if (!isFile_ && resizeFrames_) {
        cv::resize(image, image, cv::Size(config_.width, config_.height), 0.0, 0.0,
                   cv::INTER_AREA);
    }
    const std::uint64_t sequence = sequence_++;
    const double timestamp = isFile_ ? baseTimeS_ + static_cast<double>(sequence) / fileFps_
                                     : steadySeconds();
    Frame frame;
    frame.image = std::move(image);
    frame.timestampS = timestamp;
    frame.sequence = sequence;
    return frame;
}

void OpenCvCameraSource::close() {
    if (capture_.isOpened()) {
        capture_.release();
    }
}

std::vector<std::string> buildCsiCommand(const std::string& program,
                                         const CameraConfig& config) {
    std::ostringstream exposure;
    exposure << std::fixed << std::setprecision(1) << config.exposureEv;
    return {program,
            "--camera", "0",
            "--timeout", "0",
            "--nopreview",
            "--width", std::to_string(config.width),
            "--height", std::to_string(config.height),
            "--framerate", std::to_string(config.fps),
            "--ev", exposure.str(),
            "--codec", "mjpeg",
            "--inline",
            "--output", "-"};
}

#ifdef __linux__
namespace {

std::string findCsiProgram() {
    const char* pathEnv = std::getenv("PATH");
    if (pathEnv == nullptr) {
        return {};
    }
    std::string paths(pathEnv);
    std::vector<std::string> directories;
    std::size_t start = 0;
    while (start <= paths.size()) {
        const std::size_t colon = paths.find(':', start);
        directories.push_back(paths.substr(start, colon == std::string::npos ? std::string::npos
                                                                               : colon - start));
        if (colon == std::string::npos) break;
        start = colon + 1;
    }
    for (const char* name : {"rpicam-vid", "libcamera-vid"}) {
        for (const auto& directory : directories) {
            const std::string candidate = (directory.empty() ? std::string(".") : directory) +
                                          "/" + name;
            if (::access(candidate.c_str(), X_OK) == 0) {
                return candidate;
            }
        }
    }
    return {};
}

}  // namespace

CsiMjpegSource::CsiMjpegSource(const CameraConfig& config) : config_(config) {
    startProcess();
}

void CsiMjpegSource::startProcess() {
    const std::string program = findCsiProgram();
    if (program.empty()) {
        throw CameraError(
            "找不到 rpicam-vid 或 libcamera-vid。请确认 Raspberry Pi OS 的摄像头应用已安装，"
            "并先运行 `rpicam-hello --list-cameras` 检查 CSI 摄像头。");
    }
    const std::vector<std::string> args = buildCsiCommand(program, config_);
    int pipeFd[2];
    if (::pipe(pipeFd) != 0) {
        throw CameraError("创建 CSI 视频管道失败");
    }
    const pid_t child = ::fork();
    if (child < 0) {
        ::close(pipeFd[0]);
        ::close(pipeFd[1]);
        throw CameraError("启动 CSI 摄像头进程失败");
    }
    if (child == 0) {
        ::close(pipeFd[0]);
        ::dup2(pipeFd[1], STDOUT_FILENO);
        ::close(pipeFd[1]);
        // The parent may read keys from the terminal; rpicam-vid must not compete for stdin.
        const int devnull = ::open("/dev/null", O_RDONLY);
        if (devnull >= 0) {
            ::dup2(devnull, STDIN_FILENO);
            if (devnull > STDIN_FILENO) ::close(devnull);
        }
        std::vector<char*> argv;
        argv.reserve(args.size() + 1);
        for (const auto& arg : args) {
            argv.push_back(const_cast<char*>(arg.c_str()));
        }
        argv.push_back(nullptr);
        ::execv(argv[0], argv.data());
        ::_exit(127);
    }
    ::close(pipeFd[1]);
    fd_ = pipeFd[0];
    pid_ = static_cast<long long>(child);
    framer_.reset();
    pendingJpegs_.clear();
}

void CsiMjpegSource::stopProcess() {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
    if (pid_ > 0) {
        ::kill(static_cast<pid_t>(pid_), SIGTERM);
        int status = 0;
        while (::waitpid(static_cast<pid_t>(pid_), &status, 0) < 0 && errno == EINTR) {
        }
        pid_ = -1;
    }
    pendingJpegs_.clear();
    framer_.reset();
}

void CsiMjpegSource::setExposureEv(double ev) {
    if (!std::isfinite(ev) || ev < -3.0 || ev > 3.0) {
        throw CameraError("曝光补偿必须在 -3.0..+3.0 EV 内");
    }
    if (std::abs(ev - config_.exposureEv) < 1e-9) {
        return;
    }
    const double oldExposure = config_.exposureEv;
    config_.exposureEv = ev;
    try {
        stopProcess();
        startProcess();
    } catch (...) {
        const std::exception_ptr failure = std::current_exception();
        config_.exposureEv = oldExposure;
        stopProcess();
        try {
            startProcess();
        } catch (const std::exception& rollbackError) {
            throw CameraError(std::string("曝光调整失败，且恢复原曝光失败: ") +
                              rollbackError.what());
        }
        std::rethrow_exception(failure);
    }
}

CsiMjpegSource::~CsiMjpegSource() { close(); }

std::optional<Frame> CsiMjpegSource::read() {
    if (fd_ < 0) {
        throw CameraError("CSI 摄像头已经关闭");
    }
    while (pendingJpegs_.empty()) {
        std::uint8_t chunk[16384];
        ssize_t count = 0;
        do {
            count = ::read(fd_, chunk, sizeof(chunk));
        } while (count < 0 && errno == EINTR);
        if (count < 0) {
            throw CameraError(std::string("CSI 摄像头读取失败: ") + std::strerror(errno));
        }
        if (count == 0) {
            throw CameraError(
                "CSI 摄像头视频流结束。检查摄像头排线、`rpicam-hello --list-cameras` 以及"
                "是否有其他进程占用摄像头。");
        }
        auto frames = framer_.feed(chunk, static_cast<std::size_t>(count));
        for (auto& jpeg : frames) {
            pendingJpegs_.push_back(std::move(jpeg));
        }
    }
    drainAvailableFrames();
    // If processing is slower than capture, always decode the newest complete JPEG.
    // Queuing old fields only adds latency and makes aiming react to stale positions.
    std::vector<std::uint8_t> jpeg;
    if (pendingJpegs_.size() > 1) {
        droppedFrames_ += pendingJpegs_.size() - 1;
        jpeg = std::move(pendingJpegs_.back());
        pendingJpegs_.clear();
    } else {
        jpeg = std::move(pendingJpegs_.front());
        pendingJpegs_.pop_front();
    }
    cv::Mat image = cv::imdecode(jpeg, cv::IMREAD_COLOR);
    if (image.empty()) {
        throw CameraError("CSI MJPEG 帧解码失败");
    }
    if (image.cols != config_.width || image.rows != config_.height) {
        cv::resize(image, image, cv::Size(config_.width, config_.height), 0.0, 0.0,
                   cv::INTER_AREA);
    }
    const std::uint64_t sequence = sequence_++;
    Frame frame;
    frame.image = std::move(image);
    frame.timestampS = steadySeconds();
    frame.sequence = sequence;
    return frame;
}

void CsiMjpegSource::drainAvailableFrames() {
    const int oldFlags = ::fcntl(fd_, F_GETFL, 0);
    if (oldFlags < 0) return;
    if (::fcntl(fd_, F_SETFL, oldFlags | O_NONBLOCK) < 0) return;
    std::uint8_t chunk[16384];
    for (;;) {
        const ssize_t count = ::read(fd_, chunk, sizeof(chunk));
        if (count > 0) {
            auto frames = framer_.feed(chunk, static_cast<std::size_t>(count));
            for (auto& jpeg : frames) pendingJpegs_.push_back(std::move(jpeg));
        } else if (count < 0 && errno == EINTR) {
            continue;
        } else {
            break;
        }
    }
    ::fcntl(fd_, F_SETFL, oldFlags);
}

void CsiMjpegSource::close() {
    stopProcess();
}
#endif

std::unique_ptr<CameraSource> createCameraSource(const std::string& source,
                                                 const CameraConfig& config) {
    const std::string cleaned = trim(source);
    if (cleaned == "csi") {
#ifdef __linux__
        return std::make_unique<CsiMjpegSource>(config);
#else
        throw CameraError("CSI/MJPEG 摄像头进程方式仅在 Linux 树莓派上可用；"
                          "本机请用 `--source usb:0` 或视频文件做离线测试。");
#endif
    }
    if (startsWith(cleaned, "usb:")) {
        const std::string index = cleaned.substr(4);
        if (!allDigits(index)) {
            throw CameraError("USB 摄像头编号无效: " + cleaned);
        }
        return std::make_unique<OpenCvCameraSource>(config, index, false);
    }
    if (startsWith(cleaned, "v4l2:")) {
        return std::make_unique<OpenCvCameraSource>(config, cleaned.substr(5), false);
    }
    if (allDigits(cleaned)) {
        return std::make_unique<OpenCvCameraSource>(config, cleaned, false);
    }
    const std::string path =
        startsWith(cleaned, "file:") ? cleaned.substr(5) : cleaned;
    std::error_code error;
    if (path.empty() || !std::filesystem::is_regular_file(path, error)) {
        throw CameraError("未知的摄像头来源 '" + source +
                          "'。CSI 用 `csi`，USB 用 `usb:0`，视频文件请传入存在的路径。");
    }
    return std::make_unique<OpenCvCameraSource>(config, path, true);
}

}  // namespace rmv
