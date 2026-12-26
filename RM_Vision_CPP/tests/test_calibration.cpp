#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "rmv/calibration.hpp"
#include "test_framework.hpp"
#include "test_util.hpp"

using namespace rmv;

namespace {

CameraCalibration makeCalibration(int width = 640, int height = 480, double distortion = 0.0) {
    CameraCalibration calibration;
    calibration.imageWidth = width;
    calibration.imageHeight = height;
    calibration.cameraMatrix =
        (cv::Mat_<double>(3, 3) << 520.0, 0.0, width / 2.0, 0.0, 522.0, height / 2.0, 0.0, 0.0,
         1.0);
    calibration.distortion = (cv::Mat_<double>(1, 5) << distortion, 0.01, 0.0, 0.0, 0.0);
    calibration.rms = 0.23;
    return calibration;
}

void touchFile(const std::filesystem::path& path) {
    std::ofstream output(path, std::ios::binary);
    output << "x";
}

}  // namespace

TEST_CASE(calibration_save_load_roundtrip) {
    const auto dir = rmvtest::freshDir("calibration_roundtrip");
    const auto path = dir / "nested" / "camera.yml";
    const CameraCalibration original = makeCalibration(640, 480, -0.21);
    saveCameraCalibration(path, original);
    CHECK(std::filesystem::is_regular_file(path));
    const CameraCalibration loaded = loadCameraCalibration(path);
    CHECK_EQ(loaded.imageWidth, 640);
    CHECK_EQ(loaded.imageHeight, 480);
    CHECK_EQ(loaded.cameraMatrix.rows, 3);
    CHECK_EQ(loaded.cameraMatrix.cols, 3);
    CHECK_EQ(loaded.distortion.rows, 1);
    CHECK_EQ(loaded.distortion.cols, 5);
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
            CHECK_NEAR(loaded.cameraMatrix.at<double>(row, col),
                       original.cameraMatrix.at<double>(row, col), 1e-9);
        }
    }
    for (int index = 0; index < 5; ++index) {
        CHECK_NEAR(loaded.distortion.at<double>(0, index),
                   original.distortion.at<double>(0, index), 1e-9);
    }
    CHECK_NEAR(loaded.rms, original.rms, 1e-9);
}

TEST_CASE(calibration_validation_rejects_bad_values) {
    const CameraCalibration good = makeCalibration();
    validateCameraCalibration(good);  // must not throw

    CameraCalibration bad = good;
    bad.imageWidth = 0;
    CHECK_THROWS_AS(validateCameraCalibration(bad), CalibrationError);
    bad = good;
    bad.cameraMatrix = cv::Mat::eye(2, 2, CV_64F);
    CHECK_THROWS_AS(validateCameraCalibration(bad), CalibrationError);
    bad = good;
    bad.cameraMatrix = cv::Mat::eye(3, 3, CV_32F);
    CHECK_THROWS_AS(validateCameraCalibration(bad), CalibrationError);
    bad = good;
    bad.distortion = (cv::Mat_<double>(1, 3) << 0.0, 0.0, 0.0);
    CHECK_THROWS_AS(validateCameraCalibration(bad), CalibrationError);
    bad = good;
    bad.distortion.at<double>(0, 0) = std::numeric_limits<double>::quiet_NaN();
    CHECK_THROWS_AS(validateCameraCalibration(bad), CalibrationError);
    bad = good;
    bad.rms = -1.0;
    CHECK_THROWS_AS(validateCameraCalibration(bad), CalibrationError);
    bad = good;
    bad.cameraMatrix.at<double>(0, 0) = 0.0;
    CHECK_THROWS_AS(validateCameraCalibration(bad), CalibrationError);
    bad = good;
    bad.cameraMatrix.at<double>(0, 1) = 0.5;
    CHECK_THROWS_AS(validateCameraCalibration(bad), CalibrationError);
    bad = good;
    bad.cameraMatrix.at<double>(0, 2) = 5000.0;
    CHECK_THROWS_AS(validateCameraCalibration(bad), CalibrationError);

    const auto dir = rmvtest::freshDir("calibration_bad");
    CHECK_THROWS_AS(loadCameraCalibration(dir / "missing.yml"), CalibrationError);
    const auto malformed = rmvtest::writeText(dir / "malformed.yml", "not: [valid yaml\n");
    CHECK_THROWS_AS(loadCameraCalibration(malformed), CalibrationError);
    const auto missingMatrix =
        rmvtest::writeText(dir / "missing_matrix.yml",
                           "%YAML:1.0\nimage_width: 640\nimage_height: 480\n");
    CHECK_THROWS_AS(loadCameraCalibration(missingMatrix), CalibrationError);

    bad = good;
    bad.imageWidth = 0;
    CHECK_THROWS_AS(saveCameraCalibration(dir / "should_not_exist.yml", bad), CalibrationError);
    CHECK(!std::filesystem::exists(dir / "should_not_exist.yml"));
}

TEST_CASE(calibration_board_and_image_collection) {
    CalibrationBoard board;
    validateCalibrationBoard(board);
    CHECK_EQ(board.cols, 9);
    CHECK_EQ(board.rows, 6);
    CHECK_NEAR(board.squareMm, 19.7359, 1e-12);
    board.cols = 1;
    CHECK_THROWS_AS(validateCalibrationBoard(board), CalibrationError);
    board = CalibrationBoard{};
    board.rows = 30;
    CHECK_THROWS_AS(validateCalibrationBoard(board), CalibrationError);
    board = CalibrationBoard{};
    board.squareMm = 0.0;
    CHECK_THROWS_AS(validateCalibrationBoard(board), CalibrationError);
    board = CalibrationBoard{};
    board.minImages = 2;
    CHECK_THROWS_AS(validateCalibrationBoard(board), CalibrationError);

    const auto dir = rmvtest::freshDir("calibration_collect");
    touchFile(dir / "b.JPG");
    touchFile(dir / "a.png");
    touchFile(dir / "c.jpeg");
    touchFile(dir / "notes.txt");
    std::filesystem::create_directory(dir / "subdir");
    touchFile(dir / "subdir" / "ignored.jpg");
    const auto files = collectCalibrationImages(dir);
    CHECK_EQ(files.size(), std::size_t{3});
    if (files.size() == 3) {
        CHECK_EQ(files[0].filename().string(), std::string("a.png"));
        CHECK_EQ(files[1].filename().string(), std::string("b.JPG"));
        CHECK_EQ(files[2].filename().string(), std::string("c.jpeg"));
    }
    const auto emptyDir = rmvtest::freshDir("calibration_collect_empty");
    CHECK_THROWS_AS(collectCalibrationImages(emptyDir), CalibrationError);
    CHECK_THROWS_AS(collectCalibrationImages(emptyDir / "missing"), CalibrationError);
    CHECK_THROWS_AS(calibrateFromImages({}, board), CalibrationError);
}

TEST_CASE(undistorter_identity_keeps_geometry) {
    const CameraCalibration calibration = makeCalibration(640, 480, 0.0);
    const Undistorter undistorter(calibration);
    CHECK_EQ(undistorter.width(), 640);
    CHECK_EQ(undistorter.height(), 480);
    cv::Mat image(480, 640, CV_8UC3, cv::Scalar(30, 33, 38));
    cv::rectangle(image, cv::Point(100, 150), cv::Point(180, 240), cv::Scalar(0, 0, 255),
                  cv::FILLED);
    const cv::Mat output = undistorter.apply(image);
    CHECK_EQ(output.cols, 640);
    CHECK_EQ(output.rows, 480);
    CHECK_EQ(output.type(), CV_8UC3);
    cv::Mat sourceMask;
    cv::Mat outputMask;
    cv::inRange(image, cv::Scalar(0, 0, 200), cv::Scalar(50, 50, 255), sourceMask);
    cv::inRange(output, cv::Scalar(0, 0, 200), cv::Scalar(50, 50, 255), outputMask);
    const cv::Moments sourceMoments = cv::moments(sourceMask, true);
    const cv::Moments outputMoments = cv::moments(outputMask, true);
    CHECK(sourceMoments.m00 > 0.0);
    CHECK_NEAR(outputMoments.m10 / outputMoments.m00, sourceMoments.m10 / sourceMoments.m00, 0.25);
    CHECK_NEAR(outputMoments.m01 / outputMoments.m00, sourceMoments.m01 / sourceMoments.m00, 0.25);
    CHECK(outputMoments.m00 > sourceMoments.m00 * 0.97 &&
          outputMoments.m00 < sourceMoments.m00 * 1.03);
}

TEST_CASE(undistorter_distortion_and_mismatch_checks) {
    const CameraCalibration calibration = makeCalibration(640, 480, -0.28);
    const Undistorter undistorter(calibration);
    cv::Mat image(480, 640, CV_8UC3, cv::Scalar(30, 33, 38));
    for (int x = 0; x < 640; x += 40) {
        cv::line(image, cv::Point(x, 0), cv::Point(x, 479), cv::Scalar(200, 200, 200), 1);
    }
    const cv::Mat output = undistorter.apply(image);
    CHECK(cv::norm(output, image, cv::NORM_L1) > 0.0);
    CHECK_EQ(output.cols, 640);
    CHECK_EQ(output.rows, 480);

    cv::Mat wrongSize(240, 320, CV_8UC3, cv::Scalar(0, 0, 0));
    CHECK_THROWS_AS(undistorter.apply(wrongSize), CalibrationError);
    cv::Mat wrongType(480, 640, CV_8UC1, cv::Scalar(0));
    CHECK_THROWS_AS(undistorter.apply(wrongType), CalibrationError);
    CHECK_THROWS_AS(undistorter.apply(cv::Mat()), CalibrationError);
}

TEST_CASE(undistorter_roi_matches_full_frame_crop) {
    const CameraCalibration calibration = makeCalibration(640, 480, -0.28);
    const Undistorter undistorter(calibration);
    cv::Mat image(480, 640, CV_8UC3, cv::Scalar(30, 33, 38));
    for (int x = 0; x < 640; x += 40) {
        cv::line(image, cv::Point(x, 0), cv::Point(x, 479), cv::Scalar(200, 200, 200), 1);
    }
    for (int y = 0; y < 480; y += 40) {
        cv::line(image, cv::Point(0, y), cv::Point(639, y), cv::Scalar(0, 180, 255), 1);
    }
    const cv::Mat full = undistorter.apply(image);
    const std::vector<cv::Rect> regions = {
        cv::Rect(0, 0, 640, 480), cv::Rect(80, 60, 220, 160),
        cv::Rect(0, 0, 160, 140), cv::Rect(520, 330, 120, 150)};
    for (const cv::Rect& roi : regions) {
        const cv::Mat partial = undistorter.applyRoi(image, roi);
        CHECK_EQ(partial.cols, roi.width);
        CHECK_EQ(partial.rows, roi.height);
        CHECK_EQ(partial.type(), CV_8UC3);
        CHECK_EQ(cv::norm(partial, full(roi), cv::NORM_INF), 0.0);
    }
    CHECK_THROWS_AS(undistorter.applyRoi(image, cv::Rect(700, 0, 20, 20)), CalibrationError);
}
