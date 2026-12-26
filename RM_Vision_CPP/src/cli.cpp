#include "rmv/cli.hpp"

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <future>
#include <iomanip>
#include <iostream>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#ifdef __linux__
#include <termios.h>
#include <unistd.h>
#endif

#include "rmv/camera.hpp"
#include "rmv/calibration.hpp"
#include "rmv/config.hpp"
#include "rmv/exposure.hpp"
#include "rmv/overlay.hpp"
#include "rmv/pipeline.hpp"
#include "rmv/protocol.hpp"
#include "rmv/serial_port.hpp"

namespace rmv {
namespace {

enum class LogLevel : int { Debug = 0, Info = 1, Warning = 2, Error = 3 };
LogLevel gLogLevel = LogLevel::Info;
volatile std::sig_atomic_t gStopRequested = 0;

void onSignal(int) { gStopRequested = 1; }

#ifdef __linux__
class TerminalKeyboard {
public:
    TerminalKeyboard() = default;
    ~TerminalKeyboard() { restore(); }
    TerminalKeyboard(const TerminalKeyboard&) = delete;
    TerminalKeyboard& operator=(const TerminalKeyboard&) = delete;

    void enable() {
        if (::isatty(STDIN_FILENO) == 0) return;
        if (::tcgetattr(STDIN_FILENO, &original_) != 0) return;
        termios raw = original_;
        raw.c_lflag &= static_cast<tcflag_t>(~(ICANON | ECHO));
        raw.c_cc[VMIN] = 0;
        raw.c_cc[VTIME] = 0;
        if (::tcsetattr(STDIN_FILENO, TCSANOW, &raw) == 0) {
            enabled_ = true;
        }
    }

    bool enabled() const { return enabled_; }

    // Returns -1 when no character is available. ISIG stays enabled so Ctrl+C still
    // delivers SIGINT and the normal cleanup path restores the terminal settings.
    int poll() {
        if (!enabled_) return -1;
        unsigned char ch = 0;
        const ssize_t count = ::read(STDIN_FILENO, &ch, 1);
        return count == 1 ? static_cast<int>(ch) : -1;
    }

private:
    void restore() {
        if (enabled_) {
            ::tcsetattr(STDIN_FILENO, TCSANOW, &original_);
            enabled_ = false;
        }
    }

    termios original_{};
    bool enabled_ = false;
};
#else
class TerminalKeyboard {
public:
    void enable() {}
    bool enabled() const { return false; }
    int poll() { return -1; }
};
#endif

// Runs the blocking camera read/decode on a worker while the main thread processes the
// previous frame. Exposure changes explicitly pause it first because they restart rpicam-vid.
class PrefetchReader {
public:
    PrefetchReader(CameraSource& source, bool enabled) : source_(source), enabled_(enabled) {
        if (enabled_) start();
    }
    ~PrefetchReader() { pause(); }
    PrefetchReader(const PrefetchReader&) = delete;
    PrefetchReader& operator=(const PrefetchReader&) = delete;

    std::optional<Frame> take() {
        if (!future_.valid()) return source_.read();
        std::future<std::optional<Frame>> current = std::move(future_);
        return current.get();
    }

    void start() {
        if (!enabled_ || future_.valid()) return;
        future_ = std::async(std::launch::async, [this] { return source_.read(); });
    }

    void pause() {
        if (!future_.valid()) return;
        std::future<std::optional<Frame>> current = std::move(future_);
        try {
            (void)current.get();
        } catch (...) {
            // The main loop reports read failures through take(); a destructor must not throw.
        }
    }

private:
    CameraSource& source_;
    bool enabled_ = true;
    std::future<std::optional<Frame>> future_;
};

struct ExposureSliderState {
    int* value = nullptr;
    int width = 0;
    int height = 0;
    bool dragging = false;
};

void drawExposureSlider(cv::Mat& image, int position) {
    const ExposureSliderBounds bounds = exposureSliderBounds(image.cols, image.rows);
    cv::rectangle(image,
                  cv::Rect(bounds.x0 - 16, bounds.hitTop, bounds.x1 - bounds.x0 + 32,
                           bounds.hitBottom - bounds.hitTop),
                  cv::Scalar(15, 18, 22), cv::FILLED);
    cv::putText(image, "EXPOSURE  -3.0 EV  ..  +3.0 EV", cv::Point(bounds.x0, bounds.y - 12),
                cv::FONT_HERSHEY_SIMPLEX, 0.36, cv::Scalar(220, 225, 230), 1, cv::LINE_AA);
    cv::line(image, cv::Point(bounds.x0, bounds.y), cv::Point(bounds.x1, bounds.y),
             cv::Scalar(160, 170, 180), 3, cv::LINE_AA);
    const int knobX =
        bounds.x0 + static_cast<int>(std::lround(
                         static_cast<double>(position) / kExposureSliderMaxPos *
                         static_cast<double>(bounds.x1 - bounds.x0)));
    cv::circle(image, cv::Point(knobX, bounds.y), 8, cv::Scalar(80, 235, 120), cv::FILLED,
               cv::LINE_AA);
    cv::circle(image, cv::Point(knobX, bounds.y), 9, cv::Scalar(235, 245, 235), 1, cv::LINE_AA);
}

void onExposureSliderMouse(int event, int x, int y, int flags, void* userdata) {
    auto* state = static_cast<ExposureSliderState*>(userdata);
    if (state == nullptr || state->value == nullptr || state->width <= 0 || state->height <= 0) {
        return;
    }
    const ExposureSliderBounds bounds = exposureSliderBounds(state->width, state->height);
    if (event == cv::EVENT_LBUTTONDOWN) {
        if (y >= bounds.hitTop && y <= bounds.hitBottom) {
            state->dragging = true;
            *state->value = exposureSliderValueAtX(x, bounds.x0, bounds.x1);
        }
    } else if (event == cv::EVENT_MOUSEMOVE && state->dragging) {
        if ((flags & cv::EVENT_FLAG_LBUTTON) != 0) {
            *state->value = exposureSliderValueAtX(x, bounds.x0, bounds.x1);
        } else {
            state->dragging = false;
        }
    } else if (event == cv::EVENT_LBUTTONUP && state->dragging) {
        *state->value = exposureSliderValueAtX(x, bounds.x0, bounds.x1);
        state->dragging = false;
    }
}

const char* levelName(LogLevel level) {
    switch (level) {
        case LogLevel::Debug: return "DEBUG";
        case LogLevel::Info: return "INFO";
        case LogLevel::Warning: return "WARNING";
        case LogLevel::Error: return "ERROR";
    }
    return "INFO";
}

void logMessage(LogLevel level, const std::string& message) {
    if (static_cast<int>(level) < static_cast<int>(gLogLevel)) {
        return;
    }
    const std::time_t now = std::time(nullptr);
    std::tm local{};
#ifdef _WIN32
    localtime_s(&local, &now);
#else
    localtime_r(&now, &local);
#endif
    char timeText[16];
    std::strftime(timeText, sizeof(timeText), "%H:%M:%S", &local);
    std::cerr << timeText << ' ' << levelName(level) << " rm_vision: " << message << '\n';
}

double steadySeconds() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

class CliError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

struct CliOptions {
    bool help = false;
    std::optional<std::filesystem::path> config;
    std::optional<std::string> source;
    std::optional<Color> color;
    std::optional<std::string> serial;
    bool noSerial = false;
    std::optional<int> baud;
    bool display = false;
    bool prefetch = true;
    int displayFps = 30;
    std::optional<std::string> record;
    int maxFrames = 0;
    bool printTelemetry = false;
    std::string logLevel = "INFO";
    std::optional<std::string> calibration;
    bool noCalibration = false;
};

const char* kUsage =
    "用法: rm-vision-cpp [选项]\n"
    "  --config PATH          TOML 配置；省略时尝试读取 ./config.toml\n"
    "  --source SOURCE        csi、usb:0、v4l2:/dev/video0 或视频文件路径\n"
    "  --color red|blue       启动时选择的敌方颜色\n"
    "  --serial PORT          UART 设备，例如 /dev/serial0\n"
    "  --no-serial            不打开串口（离线/无电控调试）\n"
    "  --baud N               UART 波特率\n"
    "  --display              显示预览窗口，r/b 切换红蓝，q 退出\n"
    "  --display-fps N        预览窗口最高刷新率（默认 30，可设 15 降低 CPU 占用）\n"
    "  --no-prefetch          关闭后台预取下一帧（默认开启）\n"
    "  --record VIDEO         录制带标注的视频（.avi 用 MJPG，其余用 mp4v）\n"
    "  --max-frames N         处理 N 帧后退出；0 表示不限制\n"
    "  --print-telemetry      逐帧打印 AIM 遥测\n"
    "  --calibration PATH     指定 camera.yml；覆盖 [calibration] file 并启用去畸变\n"
    "  --no-calibration       本次运行关闭去畸变，直接使用原始摄像头画面\n"
    "  --log-level LEVEL      DEBUG / INFO / WARNING / ERROR\n"
    "  -h, --help             显示本帮助\n";

int parseInteger(const std::string& text, const std::string& option) {
    try {
        std::size_t used = 0;
        const int value = std::stoi(text, &used, 10);
        if (used != text.size()) {
            throw std::invalid_argument("trailing");
        }
        return value;
    } catch (const std::exception&) {
        throw CliError("选项 " + option + " 需要整数，收到 '" + text + "'");
    }
}

std::string takeValue(const std::vector<std::string>& args, std::size_t& index,
                      const std::string& option) {
    if (index + 1 >= args.size()) {
        throw CliError("选项 " + option + " 缺少参数");
    }
    return args[++index];
}

CliOptions parseOptions(const std::vector<std::string>& args) {
    CliOptions options;
    for (std::size_t i = 0; i < args.size(); ++i) {
        const std::string& arg = args[i];
        if (arg == "-h" || arg == "--help") {
            options.help = true;
        } else if (arg == "--config") {
            options.config = std::filesystem::path(takeValue(args, i, arg));
        } else if (arg == "--source") {
            options.source = takeValue(args, i, arg);
        } else if (arg == "--color") {
            try {
                options.color = parseColor(takeValue(args, i, arg));
            } catch (const std::invalid_argument& error) {
                throw CliError(error.what());
            }
        } else if (arg == "--serial") {
            if (options.noSerial) {
                throw CliError("--serial 与 --no-serial 不能同时使用");
            }
            options.serial = takeValue(args, i, arg);
        } else if (arg == "--no-serial") {
            if (options.serial.has_value()) {
                throw CliError("--serial 与 --no-serial 不能同时使用");
            }
            options.noSerial = true;
        } else if (arg == "--baud") {
            options.baud = parseInteger(takeValue(args, i, arg), arg);
        } else if (arg == "--display") {
            options.display = true;
        } else if (arg == "--display-fps") {
            options.displayFps = parseInteger(takeValue(args, i, arg), arg);
        } else if (arg == "--no-prefetch") {
            options.prefetch = false;
        } else if (arg == "--record") {
            options.record = takeValue(args, i, arg);
        } else if (arg == "--max-frames") {
            options.maxFrames = parseInteger(takeValue(args, i, arg), arg);
        } else if (arg == "--print-telemetry") {
            options.printTelemetry = true;
        } else if (arg == "--calibration") {
            if (options.noCalibration) {
                throw CliError("--calibration 与 --no-calibration 不能同时使用");
            }
            options.calibration = takeValue(args, i, arg);
        } else if (arg == "--no-calibration") {
            if (options.calibration.has_value()) {
                throw CliError("--calibration 与 --no-calibration 不能同时使用");
            }
            options.noCalibration = true;
        } else if (arg == "--log-level") {
            options.logLevel = takeValue(args, i, arg);
            if (options.logLevel != "DEBUG" && options.logLevel != "INFO" &&
                options.logLevel != "WARNING" && options.logLevel != "ERROR") {
                throw CliError("--log-level 必须是 DEBUG/INFO/WARNING/ERROR");
            }
        } else {
            throw CliError("未知选项: " + arg + "（用 --help 查看说明）");
        }
    }
    return options;
}

AppConfig runtimeConfig(const CliOptions& options) {
    AppConfig config = loadConfigOrDefault(options.config.value_or(std::filesystem::path{}));
    if (options.color.has_value()) {
        config.targetColor = *options.color;
    }
    if (options.source.has_value()) {
        config.camera.source = *options.source;
    }
    if (options.baud.has_value()) {
        if (*options.baud <= 0) {
            throw ConfigError("--baud 必须大于 0");
        }
        config.serial.baud = *options.baud;
    }
    if (options.noSerial) {
        config.serial.enabled = false;
    } else if (options.serial.has_value()) {
        config.serial.enabled = true;
        config.serial.port = *options.serial;
    }
    if (options.maxFrames < 0) {
        throw ConfigError("--max-frames 不能为负数");
    }
    if (options.displayFps < 1 || options.displayFps > 120) {
        throw ConfigError("--display-fps 必须在 1..120 内");
    }
    if (options.noCalibration) {
        config.calibration.enabled = false;
    } else if (options.calibration.has_value()) {
        config.calibration.enabled = true;
        config.calibration.file = *options.calibration;
    }
    return validateConfig(std::move(config));
}

std::string formatTelemetry(const AimTelemetry& telemetry) {
    std::ostringstream out;
    out << "seq=" << std::setw(6) << telemetry.frameSeq << " t=" << std::setw(7)
        << telemetry.uptimeMs << "ms " << stateLabel(telemetry.state) << " "
        << colorLabel(telemetry.color) << " valid=" << (telemetry.valid ? 1 : 0)
        << " id=" << std::setw(3) << telemetry.targetId << " conf=" << std::setw(3)
        << static_cast<int>(telemetry.confidence) << "% center=(" << std::setw(4)
        << telemetry.centerX << "," << std::setw(4) << telemetry.centerY << ") size=("
        << std::setw(4) << telemetry.width << "," << std::setw(4) << telemetry.height
        << ") err=(" << std::showpos << telemetry.errorX << "," << telemetry.errorY
        << std::noshowpos << ") per-mille";
    return out.str();
}

class RateMeter {
public:
    double update() {
        const double now = steadySeconds();
        if (last_.has_value()) {
            const double delta = now - *last_;
            if (delta > 0.0) {
                const double instant = 1.0 / delta;
                value_ = value_.has_value() ? *value_ * 0.85 + instant * 0.15 : instant;
            }
        }
        last_ = now;
        return value_.value_or(0.0);
    }

private:
    std::optional<double> last_;
    std::optional<double> value_;
};

int runCliImpl(const CliOptions& options) {
    const AppConfig config = runtimeConfig(options);
    std::optional<Undistorter> undistorter;
    if (config.calibration.enabled) {
        const std::filesystem::path calibrationPath(config.calibration.file);
        std::error_code existsError;
        const bool exists = std::filesystem::is_regular_file(calibrationPath, existsError);
        if (exists) {
            CameraCalibration calibration = loadCameraCalibration(calibrationPath);
            std::ostringstream info;
            info << "标定: 已加载 " << calibrationPath.string() << " (" << calibration.imageWidth
                 << "x" << calibration.imageHeight << ", RMS=" << std::fixed
                 << std::setprecision(3) << calibration.rms << " px, fx="
                 << calibration.cameraMatrix.at<double>(0, 0) << ")，已启用去畸变";
            logMessage(LogLevel::Info, info.str());
            undistorter.emplace(calibration);
        } else if (options.calibration.has_value()) {
            throw CalibrationError("找不到 --calibration 指定的标定文件: " +
                                   calibrationPath.string());
        } else {
            logMessage(LogLevel::Warning,
                       "未找到标定文件 " + calibrationPath.string() +
                           "，将使用未去畸变画面；运行 ./build/calib calib <图片目录> 生成 camera.yml，"
                           "或用 --no-calibration 显式关闭标定");
        }
    }
    std::unique_ptr<CameraSource> source = createCameraSource(config.camera.source, config.camera);
    PrefetchReader prefetch(*source, options.prefetch);
    std::unique_ptr<SerialLink> link;
    if (config.serial.enabled) {
        link = std::make_unique<SerialLink>(config.serial.port, config.serial.baud,
                                            config.serial.writeTimeoutS);
    }
    VisionPipeline pipeline(config);
    FrameParser rxParser;
    RateMeter rate;
    std::optional<cv::VideoWriter> writer;
    bool displayEnabled = options.display;
#ifdef __linux__
    if (displayEnabled && std::getenv("DISPLAY") == nullptr &&
        std::getenv("WAYLAND_DISPLAY") == nullptr) {
        displayEnabled = false;
        logMessage(LogLevel::Warning,
                   "当前没有图形会话（DISPLAY/WAYLAND_DISPLAY 未设置），已禁用 --display，"
                   "程序按无窗口模式继续运行；曝光滑块需要从树莓派桌面终端启动。");
    }
#endif
    const bool exposureControlAvailable = source->supportsExposureEv();
    bool exposureSliderCreated = false;
    int exposureSliderPos = exposureEvToSlider(config.camera.exposureEv);
    int appliedExposureSlider = exposureSliderPos;
    int observedExposureSlider = exposureSliderPos;
    bool exposureChangePending = false;
    std::chrono::steady_clock::time_point exposureChangedAt{};
    ExposureSliderState exposureMouseState;
    exposureMouseState.value = &exposureSliderPos;
    std::optional<std::chrono::steady_clock::time_point> lastDisplay;
    const std::chrono::duration<double> displayPeriod(1.0 / options.displayFps);
#ifdef __linux__
    bool windowPositioned = false;
#endif
    gStopRequested = 0;
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    logMessage(LogLevel::Info,
               "启动: source=" + config.camera.source + " " + std::to_string(config.camera.width) +
                   "x" + std::to_string(config.camera.height) + " target=" +
                   colorLabel(config.targetColor) +
                   " serial=" +
                   (link ? config.serial.port + "@" + std::to_string(config.serial.baud)
                         : std::string("disabled")) +
                   " display=" + (displayEnabled ? "on" : "off") +
                   " calibration=" + (undistorter.has_value() ? "on" : "off"));

    const double started = steadySeconds();
    int processed = 0;
    bool hadResult = false;
    TrackingState lastState = TrackingState::Searching;
    TerminalKeyboard terminalKeys;
    terminalKeys.enable();
    if (terminalKeys.enabled()) {
        logMessage(LogLevel::Info,
                   "终端按键已启用: q/Q=退出，r/R=红色，b/B=蓝色（鼠标仍需点击预览窗口操作）");
    }
    auto handleKey = [&](int key) -> bool {
        if (key == 'q' || key == 'Q' || key == 27) {
            return true;
        }
        if (key == 'r' || key == 'R' || key == 'b' || key == 'B') {
            const Color requested =
                (key == 'r' || key == 'R') ? Color::Red : Color::Blue;
            const bool changed = pipeline.setColor(requested);
            logMessage(LogLevel::Info,
                       std::string("键盘切换颜色 -> ") + colorLabel(requested) +
                           (changed ? "" : "（未变化）"));
        }
        return false;
    };
    try {
        for (;;) {
            if (gStopRequested != 0) {
                break;
            }
            bool quitFromTerminal = false;
            for (;;) {
                const int terminalKey = terminalKeys.poll();
                if (terminalKey < 0) break;
                if (handleKey(terminalKey)) {
                    quitFromTerminal = true;
                    break;
                }
            }
            if (quitFromTerminal) {
                ++processed;
                break;
            }
            std::optional<Frame> frame = prefetch.take();
            if (!frame.has_value()) {
                break;
            }
            prefetch.start();
            if (link) {
                const std::vector<std::uint8_t> received = link->readAvailable();
                if (!received.empty()) {
                    for (const ProtocolFrame& command : rxParser.feed(received)) {
                        auto reply = pipeline.handleCommand(command);
                        if (reply.has_value()) {
                            link->write(*reply);
                            if (command.type == static_cast<std::uint8_t>(MessageType::SetColor)) {
                                FrameParser replyParser;
                                const auto replyFrames = replyParser.feed(*reply);
                                std::string result = "?";
                                if (!replyFrames.empty()) {
                                    try {
                                        result = std::to_string(static_cast<int>(
                                            unpackAckPayload(replyFrames.front().payload).result));
                                    } catch (const ProtocolError&) {
                                    }
                                }
                                logMessage(LogLevel::Info,
                                           "收到 SET_COLOR 请求: color=" +
                                               std::to_string(command.payload.empty()
                                                                  ? 0
                                                                  : command.payload[0]) +
                                               " result=" + result + " active=" +
                                               colorLabel(pipeline.color()));
                            }
                        }
                    }
                }
            }

            const auto displayNow = std::chrono::steady_clock::now();
            bool showDisplay = false;
            if (displayEnabled) {
                showDisplay =
                    !lastDisplay.has_value() || displayNow - *lastDisplay >= displayPeriod;
            }
            // Full undistortion is only needed for a frame that will actually be drawn/recorded.
            // Other frames stay raw and the pipeline only undistorts the tracking ROI.
            const bool needProcessedImage = showDisplay || options.record.has_value();
            ProcessResult result = pipeline.process(
                frame->image, frame->timestampS,
                undistorter.has_value() ? &*undistorter : nullptr, needProcessedImage);
            hadResult = true;
            lastState = result.telemetry.state;
            if (link) {
                link->write(buildAimFrame(result.telemetry));
            }
            if (options.printTelemetry) {
                std::cout << formatTelemetry(result.telemetry) << '\n' << std::flush;
            }
            const double measuredFps = rate.update();
            std::optional<cv::Mat> canvas;
            if (showDisplay || options.record.has_value()) {
                const std::string exposureText =
                    exposureControlAvailable
                        ? formatExposureEv(exposureSliderToEv(exposureSliderPos))
                        : std::string();
                canvas = annotateFrame(result.processedImage, result.detection, result.track,
                                       pipeline.color(), measuredFps, result.elapsedMs,
                                       exposureText);
            }
            if (options.record.has_value() && canvas.has_value()) {
                if (!writer.has_value()) {
                    const std::filesystem::path path(*options.record);
                    if (path.has_parent_path()) {
                        std::filesystem::create_directories(path.parent_path());
                    }
                    std::string extension = path.extension().string();
                    std::transform(extension.begin(), extension.end(), extension.begin(),
                                   [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
                    const bool avi = extension == ".avi";
                    const int fourcc = avi ? cv::VideoWriter::fourcc('M', 'J', 'P', 'G')
                                           : cv::VideoWriter::fourcc('m', 'p', '4', 'v');
                    writer.emplace(path.string(), fourcc, source->fps(),
                                   cv::Size(canvas->cols, canvas->rows));
                    if (!writer->isOpened()) {
                        writer.reset();
                        throw CameraError("无法创建录制文件 " + path.string());
                    }
                    logMessage(LogLevel::Info,
                               "正在录制: " + path.string() + " (" +
                                   std::to_string(static_cast<int>(source->fps() * 10.0) / 10.0) +
                                   " fps)");
                }
                writer->write(*canvas);
            }
            if (displayEnabled) {
                try {
                    if (showDisplay && canvas.has_value()) {
                        if (exposureControlAvailable) {
                            exposureMouseState.width = canvas->cols;
                            exposureMouseState.height = canvas->rows;
                            drawExposureSlider(*canvas, exposureSliderPos);
                        }
                        cv::imshow("RM Vision", *canvas);
#ifdef __linux__
                        if (!windowPositioned) {
                            // On the Pi desktop the window manager can place a new 640x480 window
                            // too low on a 646-pixel-high screen, hiding the bottom exposure band.
                            // Move it to a safe top-left position once so the slider is clickable.
                            cv::moveWindow("RM Vision", 20, 50);
                            windowPositioned = true;
                        }
#endif
                        if (exposureControlAvailable && !exposureSliderCreated) {
                            // Draw the slider into the image and use a mouse callback instead of
                            // cv::createTrackbar. OpenCV's Qt trackbar is a QSlider that takes
                            // keyboard focus (Qt::StrongFocus), so after adding it q/r/b and ESC
                            // no longer reach the window's key handler. The in-image slider keeps
                            // keyboard events working while still allowing mouse dragging.
                            cv::setMouseCallback("RM Vision", onExposureSliderMouse,
                                                 &exposureMouseState);
                            exposureSliderCreated = true;
                            observedExposureSlider = exposureSliderPos;
                            logMessage(LogLevel::Info,
                                       "曝光滑块已启用（画面底部，用鼠标拖动）: -3.0..+3.0 EV，"
                                       "拖动停止约 0.35 秒后应用（CSI 相机）");
                        }
                        lastDisplay = displayNow;
                    }
                    // waitKey must still run on frames where imshow is skipped: it polls the
                    // window keyboard/mouse events and the q/r/b hotkeys. Only the expensive
                    // annotation+imshow is capped by --display-fps, so UART/tracking keeps its
                    // full rate while a 60 fps pipeline no longer pays GUI cost on every frame.
                    const int key = cv::waitKey(1) & 0xFF;
                    if (handleKey(key)) {
                        ++processed;
                        break;
                    }
                    if (exposureSliderCreated && exposureSliderPos != observedExposureSlider) {
                        observedExposureSlider = exposureSliderPos;
                        exposureChangePending = true;
                        exposureChangedAt = std::chrono::steady_clock::now();
                    }
                    if (exposureSliderCreated && exposureChangePending &&
                        exposureSliderPos != appliedExposureSlider &&
                        std::chrono::steady_clock::now() - exposureChangedAt >=
                            std::chrono::milliseconds(350)) {
                        const double requestedEv = exposureSliderToEv(exposureSliderPos);
                        logMessage(LogLevel::Info,
                                   "正在应用曝光补偿 " + formatExposureEv(requestedEv) +
                                       "（重启 CSI 相机，可能短暂黑屏）");
                        // Stop the in-flight read before replacing rpicam-vid.
                        prefetch.pause();
                        try {
                            source->setExposureEv(requestedEv);
                            appliedExposureSlider = exposureSliderPos;
                            exposureChangePending = false;
                            logMessage(LogLevel::Info,
                                       "曝光补偿已生效: " + formatExposureEv(requestedEv));
                        } catch (const CameraError& exposureError) {
                            exposureChangePending = false;
                            exposureSliderPos = appliedExposureSlider;
                            observedExposureSlider = appliedExposureSlider;
                            logMessage(LogLevel::Warning,
                                       std::string("曝光调整失败，已恢复原曝光: ") +
                                           exposureError.what());
                        }
                        prefetch.start();
                    }
                } catch (const cv::Exception& error) {
                    displayEnabled = false;
                    logMessage(LogLevel::Warning,
                               std::string("当前 OpenCV 无法打开窗口（可能是 headless 构建），继续"
                                           "无窗口运行；需要预览时请安装带 GUI 的 OpenCV。原因: ") +
                                   error.what());
                }
            }
            ++processed;
            if (options.maxFrames > 0 && processed >= options.maxFrames) {
                break;
            }
        }
    } catch (...) {
        if (writer.has_value()) writer->release();
        if (displayEnabled) {
            try { cv::destroyAllWindows(); } catch (const cv::Exception&) {}
        }
        throw;
    }
    prefetch.pause();
    if (writer.has_value()) writer->release();
    if (displayEnabled) {
        try { cv::destroyAllWindows(); } catch (const cv::Exception&) {}
    }
    const double elapsed = steadySeconds() - started;
    if (processed > 0) {
        std::ostringstream summary;
        summary << "结束: frames=" << processed << " elapsed=" << std::fixed << std::setprecision(2)
                << elapsed << "s throughput=" << std::setprecision(1)
                << processed / std::max(elapsed, 1e-9) << " fps last="
                << (hadResult ? stateLabel(lastState) : "NONE")
                << " dropped=" << source->droppedFrames();
        logMessage(LogLevel::Info, summary.str());
    } else {
        logMessage(LogLevel::Warning, "没有处理到任何帧");
    }
    return gStopRequested != 0 ? 130 : 0;
}

}  // namespace

int runCli(const std::vector<std::string>& args) {
    CliOptions options;
    try {
        options = parseOptions(args);
    } catch (const CliError& error) {
        std::cerr << "ERROR rm_vision: " << error.what() << '\n';
        return 2;
    }
    if (options.help) {
        std::cout << kUsage;
        return 0;
    }
    if (options.logLevel == "DEBUG") gLogLevel = LogLevel::Debug;
    else if (options.logLevel == "INFO") gLogLevel = LogLevel::Info;
    else if (options.logLevel == "WARNING") gLogLevel = LogLevel::Warning;
    else gLogLevel = LogLevel::Error;
    try {
        return runCliImpl(options);
    } catch (const ConfigError& error) {
        logMessage(LogLevel::Error, std::string("配置错误: ") + error.what());
        return 2;
    } catch (const CalibrationError& error) {
        logMessage(LogLevel::Error, std::string("标定错误: ") + error.what());
        return 2;
    } catch (const CameraError& error) {
        logMessage(LogLevel::Error, error.what());
        return 2;
    } catch (const LinkError& error) {
        logMessage(LogLevel::Error, error.what());
        return 2;
    } catch (const cv::Exception& error) {
        logMessage(LogLevel::Error, std::string("OpenCV 错误: ") + error.what());
        return 2;
    } catch (const std::exception& error) {
        logMessage(LogLevel::Error, std::string("运行错误: ") + error.what());
        return 2;
    }
}

int runCli(int argc, char** argv) {
    std::vector<std::string> args;
    for (int i = 1; i < argc; ++i) {
        args.emplace_back(argv[i]);
    }
    return runCli(args);
}

}  // namespace rmv
