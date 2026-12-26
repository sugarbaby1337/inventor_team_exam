#include "rmv/calibration.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <system_error>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace rmv {
namespace {

void requireCondition(bool condition, const std::string& message) {
    if (!condition) {
        throw CalibrationError(message);
    }
}

std::string lowerExtension(const std::filesystem::path& path) {
    std::string extension = path.extension().string();
    std::transform(extension.begin(), extension.end(), extension.begin(),
                   [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
    return extension;
}

bool isSupportedImage(const std::filesystem::path& path) {
    const std::string extension = lowerExtension(path);
    return extension == ".jpg" || extension == ".jpeg" || extension == ".png" ||
           extension == ".bmp";
}

double matrixValueFinite(const cv::Mat& matrix, int row, int col) {
    const double value = matrix.at<double>(row, col);
    requireCondition(std::isfinite(value), "标定矩阵含非有限数");
    return value;
}

}  // namespace

void validateCalibrationBoard(const CalibrationBoard& board) {
    requireCondition(board.cols >= 2 && board.cols <= 20,
                     "标定板内角点列数必须在 2..20");
    requireCondition(board.rows >= 2 && board.rows <= 20,
                     "标定板内角点行数必须在 2..20");
    requireCondition(std::isfinite(board.squareMm) && board.squareMm > 0.0 &&
                         board.squareMm <= 500.0,
                     "标定板方格边长必须是 (0, 500] mm 内的有限数");
    requireCondition(board.minImages >= 3 && board.minImages <= 500,
                     "最少有效图片数必须在 3..500");
}

void validateCameraCalibration(const CameraCalibration& calibration) {
    requireCondition(calibration.imageWidth >= 16 && calibration.imageHeight >= 16,
                     "标定图像尺寸无效");
    requireCondition(!calibration.cameraMatrix.empty() &&
                         calibration.cameraMatrix.rows == 3 &&
                         calibration.cameraMatrix.cols == 3,
                     "camera_matrix 必须是 3x3 矩阵");
    requireCondition(!calibration.distortion.empty(),
                     "distortion_coefficients 不能为空");
    requireCondition(calibration.distortion.total() >= 4 &&
                         calibration.distortion.total() <= 14,
                     "distortion_coefficients 长度必须在 4..14");
    requireCondition(calibration.cameraMatrix.type() == CV_64FC1,
                     "camera_matrix 必须是 CV_64F");
    requireCondition(calibration.distortion.type() == CV_64FC1 &&
                         calibration.distortion.rows == 1,
                     "distortion_coefficients 必须是 1xN 的 CV_64F 矩阵");
    requireCondition(std::isfinite(calibration.rms) && calibration.rms >= 0.0,
                     "标定 RMS 必须是非负有限数");

    const double fx = matrixValueFinite(calibration.cameraMatrix, 0, 0);
    const double fy = matrixValueFinite(calibration.cameraMatrix, 1, 1);
    const double cx = matrixValueFinite(calibration.cameraMatrix, 0, 2);
    const double cy = matrixValueFinite(calibration.cameraMatrix, 1, 2);
    const double skew = matrixValueFinite(calibration.cameraMatrix, 0, 1);
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
            (void)matrixValueFinite(calibration.cameraMatrix, row, col);
        }
    }
    for (std::size_t index = 0; index < calibration.distortion.total(); ++index) {
        requireCondition(std::isfinite(calibration.distortion.at<double>(0, index)),
                         "distortion_coefficients 含非有限数");
    }
    requireCondition(fx > 0.0 && fy > 0.0, "camera_matrix 的 fx/fy 必须大于 0");
    requireCondition(std::abs(skew) < 1e-6, "camera_matrix 的 skew 必须为 0");
    requireCondition(std::abs(matrixValueFinite(calibration.cameraMatrix, 1, 0)) < 1e-9 &&
                         std::abs(matrixValueFinite(calibration.cameraMatrix, 2, 0)) < 1e-9 &&
                         std::abs(matrixValueFinite(calibration.cameraMatrix, 2, 1)) < 1e-9 &&
                         std::abs(matrixValueFinite(calibration.cameraMatrix, 2, 2) - 1.0) < 1e-9,
                     "camera_matrix 的最后一行/列不符合针孔模型");
    requireCondition(cx >= 0.0 && cx <= static_cast<double>(calibration.imageWidth) &&
                         cy >= 0.0 && cy <= static_cast<double>(calibration.imageHeight),
                     "camera_matrix 主点超出标定图像范围，可能文件与相机/分辨率不匹配");
}

std::vector<std::filesystem::path> collectCalibrationImages(
    const std::filesystem::path& directory) {
    std::error_code error;
    requireCondition(std::filesystem::is_directory(directory, error),
                     "标定图片目录不存在: " + directory.string());
    std::vector<std::filesystem::path> files;
    for (std::filesystem::directory_iterator it(directory, error), end;
         it != end && !error; it.increment(error)) {
        if (it->is_regular_file(error) && isSupportedImage(it->path())) {
            files.push_back(it->path());
        }
    }
    requireCondition(!error, "读取标定图片目录失败: " + directory.string());
    std::sort(files.begin(), files.end());
    requireCondition(!files.empty(),
                     "目录里没有 .jpg/.jpeg/.png/.bmp 标定图片: " + directory.string());
    return files;
}

CalibrationReport calibrateFromImages(const std::vector<std::filesystem::path>& images,
                                      const CalibrationBoard& board) {
    validateCalibrationBoard(board);
    requireCondition(!images.empty(), "没有提供标定图片");

    std::vector<cv::Point3f> pattern;
    pattern.reserve(static_cast<std::size_t>(board.cols * board.rows));
    for (int row = 0; row < board.rows; ++row) {
        for (int col = 0; col < board.cols; ++col) {
            pattern.emplace_back(static_cast<float>(col * board.squareMm),
                                 static_cast<float>(row * board.squareMm), 0.0f);
        }
    }

    CalibrationReport report;
    report.totalImages = static_cast<int>(images.size());
    std::vector<std::vector<cv::Point3f>> objectPoints;
    std::vector<std::vector<cv::Point2f>> imagePoints;
    cv::Size imageSize;
    bool haveImageSize = false;
    const cv::Size patternSize(board.cols, board.rows);

    for (const auto& path : images) {
        const cv::Mat gray = cv::imread(path.string(), cv::IMREAD_GRAYSCALE);
        if (gray.empty()) {
            ++report.skippedUnreadable;
            report.messages.push_back("跳过（无法读取）: " + path.string());
            continue;
        }
        if (!haveImageSize) {
            imageSize = gray.size();
            haveImageSize = true;
        } else if (gray.size() != imageSize) {
            ++report.skippedWrongSize;
            report.messages.push_back(
                "跳过（分辨率 " + std::to_string(gray.cols) + "x" +
                std::to_string(gray.rows) + " 与首张 " + std::to_string(imageSize.width) +
                "x" + std::to_string(imageSize.height) + " 不一致）: " + path.string());
            continue;
        }
        std::vector<cv::Point2f> corners;
        const bool found = cv::findChessboardCornersSB(
            gray, patternSize, corners,
            cv::CALIB_CB_EXHAUSTIVE | cv::CALIB_CB_ACCURACY);
        if (!found || static_cast<int>(corners.size()) != board.cols * board.rows) {
            ++report.skippedNoBoard;
            report.messages.push_back("跳过（找不到 " + std::to_string(board.cols) + "x" +
                                      std::to_string(board.rows) + " 内角点）: " + path.string());
            continue;
        }
        objectPoints.push_back(pattern);
        imagePoints.push_back(corners);
        report.usedPaths.push_back(path);
    }
    report.usedImages = static_cast<int>(objectPoints.size());

    requireCondition(report.usedImages >= board.minImages,
                     "有效标定图片太少（" + std::to_string(report.usedImages) + "/" +
                         std::to_string(report.totalImages) + "），至少需要 " +
                         std::to_string(board.minImages) + " 张。建议 15~30 张，覆盖四角、中心和不同倾斜角度");

    cv::Mat cameraMatrix;
    cv::Mat distortion;
    std::vector<cv::Mat> rvecs;
    std::vector<cv::Mat> tvecs;
    double rms = 0.0;
    try {
        rms = cv::calibrateCamera(objectPoints, imagePoints, imageSize, cameraMatrix,
                                  distortion, rvecs, tvecs);
    } catch (const cv::Exception& error) {
        throw CalibrationError(std::string("OpenCV calibrateCamera 失败: ") + error.what());
    }
    requireCondition(std::isfinite(rms) && rms >= 0.0, "calibrateCamera 返回了无效 RMS");
    cameraMatrix.convertTo(cameraMatrix, CV_64F);
    distortion = distortion.reshape(1, 1).clone();
    distortion.convertTo(distortion, CV_64F);

    CameraCalibration calibration;
    calibration.imageWidth = imageSize.width;
    calibration.imageHeight = imageSize.height;
    calibration.cameraMatrix = cameraMatrix;
    calibration.distortion = distortion;
    calibration.rms = rms;
    validateCameraCalibration(calibration);

    for (std::size_t index = 0; index < objectPoints.size(); ++index) {
        std::vector<cv::Point2f> projected;
        cv::projectPoints(objectPoints[index], rvecs[index], tvecs[index], cameraMatrix,
                          distortion, projected);
        double sumSquared = 0.0;
        for (std::size_t point = 0; point < projected.size(); ++point) {
            const cv::Point2f difference = projected[point] - imagePoints[index][point];
            sumSquared += static_cast<double>(difference.x) * difference.x +
                          static_cast<double>(difference.y) * difference.y;
        }
        report.perViewRms.push_back(
            std::sqrt(sumSquared / static_cast<double>(projected.size())));
    }
    report.calibration = calibration;
    return report;
}

CameraCalibration loadCameraCalibration(const std::filesystem::path& path) {
    cv::FileStorage storage;
    try {
        storage.open(path.string(), cv::FileStorage::READ);
    } catch (const cv::Exception& error) {
        throw CalibrationError("无法打开标定文件 " + path.string() + ": " + error.what());
    }
    requireCondition(storage.isOpened(), "无法打开标定文件: " + path.string());

    CameraCalibration calibration;
    cv::Mat rawDistortion;
    try {
        const cv::FileNode widthNode = storage["image_width"];
        const cv::FileNode heightNode = storage["image_height"];
        const cv::FileNode matrixNode = storage["camera_matrix"];
        const cv::FileNode distortionNode = storage["distortion_coefficients"];
        requireCondition(!widthNode.empty() && !heightNode.empty(),
                         "标定文件缺少 image_width/image_height: " + path.string());
        requireCondition(!matrixNode.empty() && !distortionNode.empty(),
                         "标定文件缺少 camera_matrix/distortion_coefficients: " + path.string());
        widthNode >> calibration.imageWidth;
        heightNode >> calibration.imageHeight;
        matrixNode >> calibration.cameraMatrix;
        distortionNode >> rawDistortion;
        const cv::FileNode rmsNode = storage["rms"];
        if (!rmsNode.empty()) {
            rmsNode >> calibration.rms;
        } else {
            calibration.rms = 0.0;
        }
    } catch (const cv::Exception& error) {
        storage.release();
        throw CalibrationError("读取标定文件失败 " + path.string() + ": " + error.what());
    }
    storage.release();

    requireCondition(!calibration.cameraMatrix.empty() && !rawDistortion.empty(),
                     "标定文件中的矩阵为空: " + path.string());
    calibration.cameraMatrix.convertTo(calibration.cameraMatrix, CV_64F);
    calibration.distortion = rawDistortion.reshape(1, 1).clone();
    calibration.distortion.convertTo(calibration.distortion, CV_64F);
    try {
        validateCameraCalibration(calibration);
    } catch (const CalibrationError& error) {
        throw CalibrationError("标定文件内容无效 " + path.string() + ": " + error.what());
    }
    return calibration;
}

void saveCameraCalibration(const std::filesystem::path& path,
                           const CameraCalibration& calibration) {
    validateCameraCalibration(calibration);
    if (path.has_parent_path()) {
        std::error_code error;
        std::filesystem::create_directories(path.parent_path(), error);
        requireCondition(!error, "无法创建标定输出目录: " + path.parent_path().string());
    }
    try {
        cv::FileStorage storage(path.string(), cv::FileStorage::WRITE);
        requireCondition(storage.isOpened(), "无法写入标定文件: " + path.string());
        storage << "image_width" << calibration.imageWidth;
        storage << "image_height" << calibration.imageHeight;
        storage << "camera_matrix" << calibration.cameraMatrix;
        storage << "distortion_coefficients" << calibration.distortion;
        storage << "rms" << calibration.rms;
        storage.release();
    } catch (const cv::Exception& error) {
        throw CalibrationError("保存标定文件失败 " + path.string() + ": " + error.what());
    }
}

Undistorter::Undistorter(const CameraCalibration& calibration)
    : calibration_(calibration) {
    validateCameraCalibration(calibration_);
    try {
        cv::initUndistortRectifyMap(
            calibration_.cameraMatrix, calibration_.distortion, cv::noArray(),
            calibration_.cameraMatrix, cv::Size(calibration_.imageWidth, calibration_.imageHeight),
            // Fixed-point maps are the standard OpenCV fast path for remap on ARM: about
            // 20% cheaper than CV_32FC1 linear remap on the Pi 4, with subpixel accuracy
            // preserved by cv::remap's INTER_LINEAR handling of CV_16SC2/CV_16UC1 maps.
            CV_16SC2, map1_, map2_);
    } catch (const cv::Exception& error) {
        throw CalibrationError(std::string("生成去畸变映射失败: ") + error.what());
    }
    requireCondition(!map1_.empty() && !map2_.empty(), "生成去畸变映射失败");
}

cv::Mat Undistorter::apply(const cv::Mat& image) const {
    requireCondition(!image.empty(), "去畸变输入图像为空");
    requireCondition(image.type() == CV_8UC3, "去畸变需要 8-bit 3 通道 BGR 图像");
    requireCondition(image.cols == calibration_.imageWidth &&
                         image.rows == calibration_.imageHeight,
                     "输入图像 " + std::to_string(image.cols) + "x" +
                         std::to_string(image.rows) + " 与 camera.yml 的 " +
                         std::to_string(calibration_.imageWidth) + "x" +
                         std::to_string(calibration_.imageHeight) +
                         " 不一致；请用当前分辨率重新标定，或关闭标定 (--no-calibration / [calibration] enabled=false)");
    cv::Mat output;
    cv::remap(image, output, map1_, map2_, cv::INTER_LINEAR, cv::BORDER_CONSTANT,
              cv::Scalar(0, 0, 0));
    return output;
}

cv::Mat Undistorter::applyRoi(const cv::Mat& image, const cv::Rect& roi) const {
    requireCondition(!image.empty(), "去畸变输入图像为空");
    requireCondition(image.type() == CV_8UC3, "去畸变需要 8-bit 3 通道 BGR 图像");
    requireCondition(image.cols == calibration_.imageWidth &&
                         image.rows == calibration_.imageHeight,
                     "输入图像 " + std::to_string(image.cols) + "x" +
                         std::to_string(image.rows) + " 与 camera.yml 的 " +
                         std::to_string(calibration_.imageWidth) + "x" +
                         std::to_string(calibration_.imageHeight) +
                         " 不一致；请用当前分辨率重新标定，或关闭标定 (--no-calibration / [calibration] enabled=false)");
    const cv::Rect clipped = roi & cv::Rect(0, 0, image.cols, image.rows);
    requireCondition(!clipped.empty(), "去畸变 ROI 为空");
    cv::Mat output;
    // The full-frame maps contain absolute source coordinates, so slicing the maps produces
    // exactly the matching sub-rectangle of the full undistorted image at a fraction of cost.
    cv::remap(image, output, map1_(clipped), map2_(clipped), cv::INTER_LINEAR,
              cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));
    return output;
}

}  // namespace rmv
