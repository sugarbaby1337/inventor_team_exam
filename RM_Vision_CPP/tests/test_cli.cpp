#include <filesystem>
#include <sstream>
#include <string>
#include <vector>

#include <opencv2/videoio.hpp>

#include "rmv/cli.hpp"
#include "rmv/calibration.hpp"
#include "rmv/config.hpp"
#include "rmv/synthetic.hpp"
#include "test_framework.hpp"
#include "test_util.hpp"

using namespace rmv;

namespace {

class StreamCapture {
public:
    StreamCapture() : oldOut_(std::cout.rdbuf(out_.rdbuf())), oldErr_(std::cerr.rdbuf(err_.rdbuf())) {}
    ~StreamCapture() {
        std::cout.rdbuf(oldOut_);
        std::cerr.rdbuf(oldErr_);
    }
    std::string out() const { return out_.str(); }
    std::string err() const { return err_.str(); }
    void clear() {
        out_.str("");
        out_.clear();
        err_.str("");
        err_.clear();
    }

private:
    std::ostringstream out_;
    std::ostringstream err_;
    std::streambuf* oldOut_;
    std::streambuf* oldErr_;
};

std::vector<std::string> lines(const std::string& text) {
    std::vector<std::string> result;
    std::istringstream input(text);
    std::string line;
    while (std::getline(input, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (!line.empty()) result.push_back(line);
    }
    return result;
}

void makeVideo(const std::filesystem::path& path,
               const std::vector<std::vector<ArmorSpec>>& frames) {
    cv::VideoWriter writer(path.string(), cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), 30.0,
                           cv::Size(640, 480));
    CHECK(writer.isOpened());
    if (!writer.isOpened()) return;
    for (std::size_t index = 0; index < frames.size(); ++index) {
        const cv::Mat image =
            renderScene(640, 480, frames[index], cv::Scalar(30, 33, 38), 1.0, 100 + index);
        writer.write(image);
    }
    writer.release();
}

ArmorSpec armor(double cx, double cy, Color color) {
    ArmorSpec value;
    value.cx = cx;
    value.cy = cy;
    value.color = color;
    return value;
}

int videoFrameCount(const std::filesystem::path& path) {
    cv::VideoCapture capture(path.string());
    int count = 0;
    cv::Mat frame;
    while (capture.read(frame)) ++count;
    return count;
}

}  // namespace

TEST_CASE(cli_help_and_argument_errors) {
    StreamCapture capture;
    CHECK_EQ(runCli({"--help"}), 0);
    CHECK(capture.out().find("--config") != std::string::npos);
    capture.clear();
    CHECK_EQ(runCli({"--color", "green"}), 2);
    capture.clear();
    CHECK_EQ(runCli({"--definitely-unknown"}), 2);
    capture.clear();
    CHECK_EQ(runCli({"--max-frames", "abc"}), 2);
    capture.clear();
    CHECK_EQ(runCli({"--serial", "/dev/null", "--no-serial"}), 2);
    capture.clear();
    CHECK_EQ(runCli({"--display-fps", "0", "--no-serial"}), 2);
    CHECK_EQ(runCli({"--display-fps", "121", "--no-serial"}), 2);
    CHECK(capture.err().find("--display-fps") != std::string::npos);
}

TEST_CASE(cli_offline_replay_prints_telemetry_and_records_annotated_video) {
    const auto dir = rmvtest::freshDir("cli_record");
    const auto source = dir / "input.avi";
    const auto record = dir / "annotated.avi";
    std::vector<std::vector<ArmorSpec>> frames;
    for (int index = 0; index < 8; ++index) {
        frames.push_back({armor(360.0 + index * 5.0, 240.0, Color::Red)});
    }
    makeVideo(source, frames);
    CHECK(std::filesystem::is_regular_file(source));
    StreamCapture capture;
    const int rc = runCli({"--config", (rmvtest::sourceDir() / "config.toml").string(),
                           "--source", source.string(), "--color", "red", "--no-serial",
                           "--no-calibration", "--print-telemetry", "--record", record.string(),
                           "--max-frames", "4", "--log-level", "WARNING"});
    CHECK_EQ(rc, 0);
    const std::vector<std::string> outputLines = lines(capture.out());
    CHECK_EQ(outputLines.size(), std::size_t{4});
    for (const auto& line : outputLines) {
        CHECK(line.find("TRACKING RED") != std::string::npos);
        CHECK(line.find("valid=1") != std::string::npos);
        CHECK(line.find("per-mille") != std::string::npos);
    }
    if (!outputLines.empty()) {
        CHECK(outputLines[0].find("seq=     0") != std::string::npos);
        CHECK(outputLines[0].find("err=(+") != std::string::npos);
    }
    CHECK(std::filesystem::is_regular_file(record));
    CHECK_EQ(videoFrameCount(record), 4);
}

TEST_CASE(cli_offline_reports_loss_with_zero_error) {
    const auto dir = rmvtest::freshDir("cli_loss");
    const auto source = dir / "with_gap.avi";
    std::vector<std::vector<ArmorSpec>> frames;
    for (int index = 0; index < 3; ++index) frames.push_back({armor(320, 240, Color::Blue)});
    for (int index = 0; index < 3; ++index) frames.push_back({});
    makeVideo(source, frames);
    StreamCapture capture;
    const int rc = runCli({"--source", source.string(), "--color", "blue", "--no-serial",
                           "--no-calibration", "--print-telemetry", "--max-frames", "6",
                           "--log-level", "ERROR"});
    CHECK_EQ(rc, 0);
    const std::vector<std::string> outputLines = lines(capture.out());
    CHECK_EQ(outputLines.size(), std::size_t{6});
    for (std::size_t i = 0; i < outputLines.size(); ++i) {
        const auto& line = outputLines[i];
        if (i < 3) {
            CHECK(line.find("TRACKING BLUE") != std::string::npos);
            CHECK(line.find("valid=1") != std::string::npos);
        } else {
            CHECK(line.find("LOST BLUE") != std::string::npos);
            CHECK(line.find("valid=0") != std::string::npos);
            CHECK(line.find("err=(+0,+0)") != std::string::npos);
            CHECK(line.find("id=  0") != std::string::npos);
            CHECK(line.find("conf=  0%") != std::string::npos);
        }
    }
}

TEST_CASE(cli_missing_source_bad_config_and_bad_baud_return_two) {
    const auto dir = rmvtest::freshDir("cli_errors");
    {
        StreamCapture capture;
        CHECK_EQ(runCli({"--source", (dir / "missing_video.mp4").string(), "--no-serial",
                         "--no-calibration", "--log-level", "ERROR"}),
                 2);
        CHECK(capture.err().find("未知的摄像头来源") != std::string::npos);
    }
    {
        const auto badConfig = rmvtest::writeText(dir / "bad.toml", "target_color = \"green\"\n");
        StreamCapture capture;
        CHECK_EQ(runCli({"--config", badConfig.string(), "--no-serial", "--log-level", "ERROR"}), 2);
        CHECK(capture.err().find("target_color") != std::string::npos);
    }
    {
        StreamCapture capture;
        CHECK_EQ(runCli({"--baud", "0", "--no-serial", "--log-level", "ERROR"}), 2);
    }
    {
        StreamCapture capture;
        CHECK_EQ(runCli({"--max-frames", "-1", "--no-serial", "--log-level", "ERROR"}), 2);
    }
}

TEST_CASE(cli_calibration_enabled_uses_undistorter_and_reports_bad_files) {
    const auto dir = rmvtest::freshDir("cli_calibration");
    const auto source = dir / "input.avi";
    makeVideo(source, {{armor(320, 240, Color::Red)},
                       {armor(330, 240, Color::Red)},
                       {armor(340, 240, Color::Red)}});
    CameraCalibration calibration;
    calibration.imageWidth = 640;
    calibration.imageHeight = 480;
    calibration.cameraMatrix =
        (cv::Mat_<double>(3, 3) << 520.0, 0.0, 320.0, 0.0, 522.0, 240.0, 0.0, 0.0, 1.0);
    calibration.distortion = (cv::Mat_<double>(1, 5) << 0.0, 0.0, 0.0, 0.0, 0.0);
    calibration.rms = 0.2;
    const auto calibrationPath = dir / "camera.yml";
    saveCameraCalibration(calibrationPath, calibration);

    {
        StreamCapture capture;
        const int rc = runCli({"--source", source.string(), "--color", "red", "--no-serial",
                               "--calibration", calibrationPath.string(), "--print-telemetry",
                               "--max-frames", "2", "--log-level", "ERROR"});
        CHECK_EQ(rc, 0);
        const auto outputLines = lines(capture.out());
        CHECK_EQ(outputLines.size(), std::size_t{2});
        for (const auto& line : outputLines) {
            CHECK(line.find("TRACKING RED") != std::string::npos);
            CHECK(line.find("valid=1") != std::string::npos);
        }
    }
    {
        StreamCapture capture;
        const int rc = runCli({"--source", source.string(), "--color", "red", "--no-serial",
                               "--calibration", (dir / "missing.yml").string(), "--max-frames",
                               "1", "--log-level", "ERROR"});
        CHECK_EQ(rc, 2);
        CHECK(capture.err().find("找不到 --calibration 指定的标定文件") != std::string::npos);
    }
    {
        CameraCalibration wrongSize = calibration;
        wrongSize.imageWidth = 320;
        wrongSize.imageHeight = 240;
        wrongSize.cameraMatrix.at<double>(0, 2) = 160.0;
        wrongSize.cameraMatrix.at<double>(1, 2) = 120.0;
        const auto wrongPath = dir / "wrong_size.yml";
        saveCameraCalibration(wrongPath, wrongSize);
        StreamCapture capture;
        const int rc = runCli({"--source", source.string(), "--color", "red", "--no-serial",
                               "--calibration", wrongPath.string(), "--max-frames", "1",
                               "--log-level", "ERROR"});
        CHECK_EQ(rc, 2);
        CHECK(capture.err().find("与 camera.yml 的 320x240 不一致") != std::string::npos);
    }
    {
        StreamCapture capture;
        const int rc = runCli({"--source", source.string(), "--color", "red", "--no-serial",
                               "--calibration", calibrationPath.string(), "--no-calibration",
                               "--max-frames", "1", "--log-level", "ERROR"});
        CHECK_EQ(rc, 2);
        CHECK(capture.err().find("不能同时使用") != std::string::npos);
    }
}

TEST_CASE(cli_missing_default_calibration_warns_and_continues) {
    const auto dir = rmvtest::freshDir("cli_missing_calibration");
    const auto source = dir / "input.avi";
    makeVideo(source, {{armor(320, 240, Color::Red)}, {armor(320, 240, Color::Red)}});
    const auto absent = dir / "no_such_calibration.yml";
    const auto configPath = rmvtest::writeText(
        dir / "config.toml",
        "[calibration]\nenabled = true\nfile = \"" +
            absent.generic_string() +
            "\"\n");
    StreamCapture capture;
    const int rc = runCli({"--config", configPath.string(), "--source", source.string(),
                           "--no-serial", "--print-telemetry", "--max-frames", "2",
                           "--log-level", "WARNING"});
    CHECK_EQ(rc, 0);
    CHECK(capture.err().find("未找到标定文件") != std::string::npos);
    const auto outputLines = lines(capture.out());
    CHECK_EQ(outputLines.size(), std::size_t{2});
    if (!outputLines.empty()) CHECK(outputLines[0].find("valid=1") != std::string::npos);
}
