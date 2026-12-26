// Camera-calibration tool merged into RM_Vision_CPP.
// It uses the user's existing printed chessboard; no printable board generator is included.
//
//   ./build/calib capture <dir> [--source csi|usb:0|v4l2:/dev/video0]
//   ./build/calib calib <dir> [--output camera.yml] [--compare calib_compare.png]
//   ./build/calib synth <dir>             (optional offline self-test, not real calibration)
//
// Board geometry defaults come from [calibration] in config.toml. CLI options override them.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "rmv/calibration.hpp"
#include "rmv/camera.hpp"
#include "rmv/config.hpp"

namespace {

using rmv::CalibrationBoard;
using rmv::CalibrationError;

class ToolError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

const char* kUsage =
    "相机标定工具（使用现成棋盘格纸，不生成可打印棋盘格）\n"
    "用法:\n"
    "  calib capture <输出目录> [选项]\n"
    "      用主程序同一套摄像头后端实时预览；棋盘格显示 BOARD OK 时按空格保存原图。\n"
    "  calib calib <图片目录> [选项]\n"
    "      用目录中的 jpg/jpeg/png/bmp 标定，写出 camera.yml 和去畸变对比图。\n"
    "  calib synth <输出目录> [选项]\n"
    "      可选：生成 14 张合成标定图验证流程（内部绘制，仅自检，不是实机精度证明）。\n"
    "\n"
    "通用选项:\n"
    "  --config PATH          读取该 config.toml（默认 ./config.toml，不存在则用内置默认值）\n"
    "  --cols N               棋盘格内角点列数（不是方格数）\n"
    "  --rows N               棋盘格内角点行数\n"
    "  --square-mm X          实测方格边长，单位 mm\n"
    "  --min-images N         最少有效图片数\n"
    "  -h, --help             显示本帮助\n"
    "\n"
    "capture 额外选项:\n"
    "  --source SOURCE        csi（默认）、usb:0、v4l2:/dev/video0\n"
    "  --width N --height N   标定照片分辨率（默认取 config.toml [camera]）\n"
    "  --fps N                摄像头帧率\n"
    "\n"
    "calib 额外选项:\n"
    "  --output PATH          标定文件输出路径（默认 camera.yml）\n"
    "  --compare PATH         去畸变前后对比图（默认 calib_compare.png）\n";

struct Options {
    bool help = false;
    std::string mode;
    std::vector<std::string> positional;
    std::optional<std::filesystem::path> config;
    std::optional<std::string> source;
    std::optional<int> width;
    std::optional<int> height;
    std::optional<int> fps;
    std::optional<int> cols;
    std::optional<int> rows;
    std::optional<double> squareMm;
    std::optional<int> minImages;
    std::optional<std::filesystem::path> output;
    std::optional<std::filesystem::path> compare;
};

int parseInteger(const std::string& text, const std::string& option) {
    try {
        std::size_t used = 0;
        const int value = std::stoi(text, &used, 10);
        if (used != text.size()) throw std::invalid_argument("trailing");
        return value;
    } catch (const std::exception&) {
        throw ToolError("选项 " + option + " 需要整数，收到 '" + text + "'");
    }
}

double parseDouble(const std::string& text, const std::string& option) {
    try {
        std::size_t used = 0;
        const double value = std::stod(text, &used);
        if (used != text.size() || !std::isfinite(value)) {
            throw std::invalid_argument("invalid");
        }
        return value;
    } catch (const std::exception&) {
        throw ToolError("选项 " + option + " 需要有限数字，收到 '" + text + "'");
    }
}

std::string takeValue(const std::vector<std::string>& args, std::size_t& index,
                      const std::string& option) {
    if (index + 1 >= args.size()) {
        throw ToolError("选项 " + option + " 缺少参数");
    }
    return args[++index];
}

Options parseOptions(int argc, char** argv) {
    Options options;
    if (argc < 2) {
        options.help = true;
        return options;
    }
    std::vector<std::string> args;
    for (int i = 1; i < argc; ++i) args.emplace_back(argv[i]);
    options.mode = args.front();
    if (options.mode == "-h" || options.mode == "--help") {
        options.help = true;
        return options;
    }
    for (std::size_t i = 1; i < args.size(); ++i) {
        const std::string& arg = args[i];
        if (arg == "-h" || arg == "--help") options.help = true;
        else if (arg == "--config") options.config = takeValue(args, i, arg);
        else if (arg == "--source") options.source = takeValue(args, i, arg);
        else if (arg == "--width") options.width = parseInteger(takeValue(args, i, arg), arg);
        else if (arg == "--height") options.height = parseInteger(takeValue(args, i, arg), arg);
        else if (arg == "--fps") options.fps = parseInteger(takeValue(args, i, arg), arg);
        else if (arg == "--cols") options.cols = parseInteger(takeValue(args, i, arg), arg);
        else if (arg == "--rows") options.rows = parseInteger(takeValue(args, i, arg), arg);
        else if (arg == "--square-mm") options.squareMm = parseDouble(takeValue(args, i, arg), arg);
        else if (arg == "--min-images") options.minImages = parseInteger(takeValue(args, i, arg), arg);
        else if (arg == "--output") options.output = takeValue(args, i, arg);
        else if (arg == "--compare") options.compare = takeValue(args, i, arg);
        else if (!arg.empty() && arg[0] == '-') throw ToolError("未知选项: " + arg);
        else options.positional.push_back(arg);
    }
    return options;
}

CalibrationBoard makeBoard(const rmv::AppConfig& config, const Options& options) {
    CalibrationBoard board;
    board.cols = options.cols.value_or(config.calibration.boardCols);
    board.rows = options.rows.value_or(config.calibration.boardRows);
    board.squareMm = options.squareMm.value_or(config.calibration.squareMm);
    board.minImages = options.minImages.value_or(config.calibration.minImages);
    rmv::validateCalibrationBoard(board);
    return board;
}

bool writeImage(const std::filesystem::path& path, const cv::Mat& image) {
    if (path.has_parent_path()) {
        std::error_code error;
        std::filesystem::create_directories(path.parent_path(), error);
        if (error) return false;
    }
    std::vector<std::uint8_t> encoded;
    if (!cv::imencode(path.extension().string(), image, encoded)) return false;
    std::ofstream output(path, std::ios::binary);
    if (!output) return false;
    output.write(reinterpret_cast<const char*>(encoded.data()),
                 static_cast<std::streamsize>(encoded.size()));
    return static_cast<bool>(output);
}

cv::Mat makeSyntheticBoard(int cols, int rows, int squarePixels) {
    const int squaresX = cols + 1;
    const int squaresY = rows + 1;
    cv::Mat board(squaresY * squarePixels, squaresX * squarePixels, CV_8UC1, cv::Scalar(255));
    for (int row = 0; row < squaresY; ++row) {
        for (int col = 0; col < squaresX; ++col) {
            if ((row + col) % 2 == 0) {
                cv::rectangle(board,
                              cv::Rect(col * squarePixels, row * squarePixels, squarePixels,
                                       squarePixels),
                              cv::Scalar(0), cv::FILLED);
            }
        }
    }
    return board;
}

int runSynth(const std::filesystem::path& outDir, const CalibrationBoard& board) {
    std::error_code error;
    std::filesystem::create_directories(outDir, error);
    if (error) throw ToolError("无法创建输出目录: " + outDir.string());

    const int squarePixels = 40;
    const cv::Mat boardImage = makeSyntheticBoard(board.cols, board.rows, squarePixels);
    const float boardWidthMm = static_cast<float>((board.cols + 1) * board.squareMm);
    const float boardHeightMm = static_cast<float>((board.rows + 1) * board.squareMm);
    const std::vector<cv::Point3f> outer = {{0, 0, 0},
                                             {boardWidthMm, 0, 0},
                                             {boardWidthMm, boardHeightMm, 0},
                                             {0, boardHeightMm, 0}};

    // Ground truth only for this synthetic self-test (not a real camera calibration).
    const double fx = 520.0, fy = 522.0, cx = 318.0, cy = 242.0;
    const cv::Mat K = (cv::Mat_<double>(3, 3) << fx, 0, cx, 0, fy, cy, 0, 0, 1);
    const cv::Mat D = (cv::Mat_<double>(1, 5) << -0.28, 0.09, 0.001, -0.0005, 0.0);

    cv::RNG rng(12345);
    for (int index = 0; index < 14; ++index) {
        const cv::Mat rvec =
            (cv::Mat_<double>(3, 1) << rng.uniform(-35, 35) * CV_PI / 180.0,
             rng.uniform(-30, 30) * CV_PI / 180.0, rng.uniform(-40, 40) * CV_PI / 180.0);
        const double z = 380.0 + rng.uniform(0, 260);
        const cv::Mat tvec =
            (cv::Mat_<double>(3, 1) << rng.uniform(-70, 70), rng.uniform(-60, 60), z);
        std::vector<cv::Point2f> projected;
        cv::projectPoints(outer, rvec, tvec, K, D, projected);
        const cv::Mat sourceQuad =
            (cv::Mat_<cv::Point2f>(4, 1) << cv::Point2f(0, 0),
             cv::Point2f(static_cast<float>(boardImage.cols), 0),
             cv::Point2f(static_cast<float>(boardImage.cols),
                         static_cast<float>(boardImage.rows)),
             cv::Point2f(0, static_cast<float>(boardImage.rows)));
        const cv::Mat homography = cv::getPerspectiveTransform(sourceQuad, projected);
        cv::Mat image(480, 640, CV_8UC1, cv::Scalar(120));
        cv::warpPerspective(boardImage, image, homography, image.size(), cv::INTER_LINEAR,
                            cv::BORDER_TRANSPARENT);
        cv::GaussianBlur(image, image, cv::Size(3, 3), 0.6);
        const std::filesystem::path path =
            outDir / ("synth_" + std::string(index < 10 ? "0" : "") + std::to_string(index) + ".jpg");
        if (!writeImage(path, image)) {
            throw ToolError("写入合成图失败: " + path.string());
        }
    }
    std::cout << "已生成 14 张合成自检图到 " << outDir.string() << "\n"
              << "合成真值 fx=" << fx << " fy=" << fy << " cx=" << cx << " cy=" << cy << "\n"
              << "注意：合成图只用于检查角点检测和标定流程，不代表真实相机精度。\n";
    return 0;
}

int runCalib(const std::filesystem::path& imageDir, const std::filesystem::path& outputPath,
             const std::filesystem::path& comparePath, const CalibrationBoard& board) {
    const std::vector<std::filesystem::path> images = rmv::collectCalibrationImages(imageDir);
    const rmv::CalibrationReport report = rmv::calibrateFromImages(images, board);
    for (const auto& message : report.messages) {
        std::cout << "  " << message << "\n";
    }
    std::cout << "成功使用 " << report.usedImages << " / " << report.totalImages << " 张"
              << "（不可读 " << report.skippedUnreadable << "，无棋盘格 " << report.skippedNoBoard
              << "，分辨率不一致 " << report.skippedWrongSize << "）\n";

    const rmv::CameraCalibration& calibration = report.calibration;
    std::cout << std::fixed << std::setprecision(6);
    std::cout << "\n===== 标定结果 =====\n"
              << "图像尺寸 = " << calibration.imageWidth << "x" << calibration.imageHeight << "\n"
              << "重投影误差 RMS = " << calibration.rms
              << " 像素（<0.5 很好，0.5~1 可用，>1 建议重拍；仍需确认拍摄覆盖和去畸变效果）\n"
              << "内参 K =\n" << calibration.cameraMatrix << "\n"
              << "畸变 D =\n" << calibration.distortion << "\n"
              << "fx=" << calibration.cameraMatrix.at<double>(0, 0)
              << "  fy=" << calibration.cameraMatrix.at<double>(1, 1)
              << "  cx=" << calibration.cameraMatrix.at<double>(0, 2)
              << "  cy=" << calibration.cameraMatrix.at<double>(1, 2) << "\n";

    if (!report.perViewRms.empty()) {
        double worst = 0.0;
        int worstIndex = 0;
        for (std::size_t i = 0; i < report.perViewRms.size(); ++i) {
            if (report.perViewRms[i] > worst) {
                worst = report.perViewRms[i];
                worstIndex = static_cast<int>(i);
            }
        }
        std::cout << "各视图重投影 RMS: [";
        for (std::size_t i = 0; i < report.perViewRms.size(); ++i) {
            if (i) std::cout << ", ";
            std::cout << std::fixed << std::setprecision(3) << report.perViewRms[i];
        }
        std::cout << "]\n";
        if (worst > std::max(1.0, calibration.rms * 2.0)) {
            std::cout << "警告: 第 " << (worstIndex + 1) << " 张有效图 RMS=" << worst
                      << " px 明显偏高，可能模糊/倾斜过大/角点误检，建议检查并重拍该姿态。\n";
        }
    }

    rmv::saveCameraCalibration(outputPath, calibration);
    std::cout << "已保存标定文件: " << outputPath.string() << "\n";

    const cv::Mat raw = cv::imread(report.usedPaths.front().string(), cv::IMREAD_COLOR);
    if (!raw.empty()) {
        const rmv::Undistorter undistorter(calibration);
        const cv::Mat undistorted = undistorter.apply(raw);
        cv::Mat comparison;
        cv::hconcat(raw, undistorted, comparison);
        if (!writeImage(comparePath, comparison)) {
            std::cout << "警告: 去畸变对比图写入失败: " << comparePath.string() << "\n";
        } else {
            std::cout << "已保存去畸变对比图（左原图 / 右去畸变）: " << comparePath.string()
                      << "\n";
        }
    }
    std::cout << "\n使用方式：\n"
              << "  1) 主程序默认读取当前目录的 camera.yml 并自动去畸变。\n"
              << "  2) 若输出到其他文件，运行时加 --calibration " << outputPath.string() << "\n"
              << "  3) 临时关闭去畸变：--no-calibration，或在 config.toml 设置 [calibration] enabled=false\n"
              << "  4) 标定文件与输入画面分辨率必须一致；换分辨率/换摄像头后需重新标定。\n";
    return 0;
}

std::uint64_t nextCaptureIndex(const std::filesystem::path& directory) {
    std::uint64_t index = 0;
    for (;; ++index) {
        std::ostringstream name;
        name << "frame_" << std::setw(3) << std::setfill('0') << index << ".jpg";
        if (!std::filesystem::exists(directory / name.str())) return index;
    }
}

int runCapture(const std::filesystem::path& outDir, const rmv::AppConfig& config,
               const CalibrationBoard& board) {
    std::error_code error;
    std::filesystem::create_directories(outDir, error);
    if (error) throw ToolError("无法创建拍照目录: " + outDir.string());

    auto source = rmv::createCameraSource(config.camera.source, config.camera);
    const cv::Size patternSize(board.cols, board.rows);
    std::uint64_t nextIndex = nextCaptureIndex(outDir);
    int savedThisRun = 0;
    bool boardFound = false;
    std::vector<cv::Point2f> boardCorners;
    double lastPreviewCheckS = -1.0;
    constexpr double kPreviewCheckIntervalS = 0.35;
    const std::string windowName = "RM Vision Calibration Capture";
    std::cout << "棋盘格内角点 " << board.cols << "x" << board.rows
              << "，照片保存到 " << outDir.string() << "\n"
              << "空格=保存（保存前会再做一次准确校验）  q/ESC=退出\n"
              << "提示：预览检测已限频；如果窗口仍未获得键盘焦点，请先点击一下摄像头窗口。\n";
    try {
        cv::namedWindow(windowName, cv::WINDOW_NORMAL);
        cv::resizeWindow(windowName, 640, 480);
        auto drawPreview = [&](const cv::Mat& image, bool found,
                               const std::vector<cv::Point2f>& corners) {
            cv::Mat preview = image.clone();
            if (found && !corners.empty()) {
                cv::drawChessboardCorners(preview, patternSize, corners, true);
            }
            std::ostringstream status;
            status << "saved:" << savedThisRun << "   " << (found ? "BOARD OK" : "no board")
                   << "   [SPACE]=save  [q]=quit";
            cv::putText(preview, status.str(), cv::Point(8, 25), cv::FONT_HERSHEY_SIMPLEX, 0.6,
                        found ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
            return preview;
        };
        for (;;) {
            std::optional<rmv::Frame> frame = source->read();
            if (!frame.has_value()) break;
            // Show every new frame immediately and poll keys with a 1 ms wait. Do this BEFORE
            // any board detection so q/Esc stays responsive even when a check is due.
            cv::imshow(windowName, drawPreview(frame->image, boardFound, boardCorners));
            const int key = cv::waitKey(1) & 0xFF;
            if (key == 'q' || key == 27) break;

            if (key == ' ' || key == 's' || key == 'S') {
                // Saving is infrequent (manual key press): run the accurate detector on THIS
                // frame, so a stale preview result can never allow a bad image to be saved.
                cv::Mat gray;
                cv::cvtColor(frame->image, gray, cv::COLOR_BGR2GRAY);
                std::vector<cv::Point2f> corners;
                boardFound = cv::findChessboardCornersSB(
                    gray, patternSize, corners,
                    cv::CALIB_CB_EXHAUSTIVE | cv::CALIB_CB_ACCURACY);
                boardCorners = boardFound ? corners : std::vector<cv::Point2f>{};
                lastPreviewCheckS =
                    std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
                        .count();
                if (!boardFound) {
                    std::cout << "当前帧准确校验未找到完整棋盘格，不保存；请让整张棋盘清晰入镜后再按空格。\n";
                    continue;
                }
                std::ostringstream name;
                name << "frame_" << std::setw(3) << std::setfill('0') << nextIndex << ".jpg";
                const std::filesystem::path path = outDir / name.str();
                if (!writeImage(path, frame->image)) {
                    std::cerr << "保存失败: " << path.string() << "\n";
                    continue;
                }
                std::cout << "已保存 " << path.string() << "\n";
                ++nextIndex;
                ++savedThisRun;
                continue;
            }

            // Heavy corner detection is throttled. The fast default mode is used only for the
            // preview; saved images are verified with EXHAUSTIVE|ACCURACY above. Earlier versions
            // ran the accurate detector every frame, which could queue up seconds of latency on
            // a Raspberry Pi 4 and delay q/Esc until the user thought the window was stuck.
            const double nowS =
                std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
                    .count();
            if (lastPreviewCheckS < 0.0 || nowS - lastPreviewCheckS >= kPreviewCheckIntervalS) {
                cv::Mat gray;
                cv::cvtColor(frame->image, gray, cv::COLOR_BGR2GRAY);
                std::vector<cv::Point2f> corners;
                boardFound = cv::findChessboardCornersSB(gray, patternSize, corners);
                boardCorners = boardFound ? corners : std::vector<cv::Point2f>{};
                lastPreviewCheckS = nowS;
                cv::imshow(windowName, drawPreview(frame->image, boardFound, boardCorners));
                const int keyAfterCheck = cv::waitKey(1) & 0xFF;
                if (keyAfterCheck == 'q' || keyAfterCheck == 27) break;
            }
        }
    } catch (const cv::Exception& error) {
        try { cv::destroyAllWindows(); } catch (const cv::Exception&) {}
        throw CalibrationError(
            std::string("拍照预览窗口不可用（需要带 GUI 的 OpenCV 和图形显示环境）: ") +
            error.what() +
            "。可改用系统 rpicam-still 拍照到目录，再执行 `calib calib <目录>`。");
    }
    try { cv::destroyAllWindows(); } catch (const cv::Exception&) {}
    std::cout << "本次保存 " << savedThisRun << " 张到 " << outDir.string()
              << "。建议共 15~30 张，覆盖四角、中心、远近和不同倾斜。\n";
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        const Options options = parseOptions(argc, argv);
        if (options.help) {
            std::cout << kUsage;
            return argc < 2 ? 1 : 0;
        }
        if (options.mode != "capture" && options.mode != "calib" && options.mode != "synth") {
            throw ToolError("未知模式 '" + options.mode +
                            "'。已移除 gen（不再生成棋盘格）；可用模式：capture / calib / synth");
        }
        if (options.positional.size() != 1) {
            throw ToolError("模式 " + options.mode + " 需要且只能提供一个目录参数");
        }
        const std::filesystem::path directory(options.positional.front());
        rmv::AppConfig config = rmv::loadConfigOrDefault(
            options.config.value_or(std::filesystem::path{}));
        const CalibrationBoard board = makeBoard(config, options);

        if (options.mode == "capture") {
            if (options.source.has_value()) config.camera.source = *options.source;
            if (options.width.has_value()) config.camera.width = *options.width;
            if (options.height.has_value()) config.camera.height = *options.height;
            if (options.fps.has_value()) config.camera.fps = *options.fps;
            config = rmv::validateConfig(std::move(config));
            return runCapture(directory, config, board);
        }
        if (options.mode == "synth") {
            return runSynth(directory, board);
        }
        const std::filesystem::path outputPath = options.output.value_or("camera.yml");
        const std::filesystem::path comparePath =
            options.compare.value_or("calib_compare.png");
        return runCalib(directory, outputPath, comparePath, board);
    } catch (const rmv::ConfigError& error) {
        std::cerr << "配置错误: " << error.what() << "\n";
        return 1;
    } catch (const rmv::CameraError& error) {
        std::cerr << "摄像头错误: " << error.what() << "\n";
        return 1;
    } catch (const rmv::CalibrationError& error) {
        std::cerr << "标定错误: " << error.what() << "\n";
        return 1;
    } catch (const ToolError& error) {
        std::cerr << "参数/工具错误: " << error.what() << "\n\n" << kUsage;
        return 1;
    } catch (const cv::Exception& error) {
        std::cerr << "OpenCV 错误: " << error.what() << "\n";
        return 1;
    } catch (const std::exception& error) {
        std::cerr << "运行错误: " << error.what() << "\n";
        return 1;
    }
}
