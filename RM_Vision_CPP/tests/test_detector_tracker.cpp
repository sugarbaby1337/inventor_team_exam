#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <vector>

#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>

#include "rmv/config.hpp"
#include "rmv/detector.hpp"
#include "rmv/synthetic.hpp"
#include "rmv/tracker.hpp"
#include "test_framework.hpp"
#include "test_util.hpp"

using namespace rmv;

namespace {

constexpr int kWidth = 640;
constexpr int kHeight = 480;

cv::Scalar redBright() { return cv::Scalar(0, 0, 255); }

cv::Mat blank() { return cv::Mat(kHeight, kWidth, CV_8UC3, cv::Scalar(30, 33, 38)); }

cv::Mat scene(std::vector<ArmorSpec> armors, double noiseStd = 0.0, std::uint64_t seed = 0) {
    return renderScene(kWidth, kHeight, armors, cv::Scalar(30, 33, 38), noiseStd, seed);
}

ArmorSpec spec(double cx, double cy = 240.0, Color color = Color::Red) {
    ArmorSpec value;
    value.cx = cx;
    value.cy = cy;
    value.color = color;
    return value;
}

void drawBars(cv::Mat& image, const std::vector<int>& xs,
              cv::Scalar color = cv::Scalar(0, 0, 255), int cy = 240, int width = 11,
              int height = 47) {
    for (const int x : xs) {
        const cv::Point p1(x - width / 2, cy - height / 2);
        const cv::Point p2(p1.x + width - 1, p1.y + height - 1);
        cv::rectangle(image, p1, p2, color, cv::FILLED);
    }
}

ArmorDetection detection(double cx, double cy = 240.0, double width = 86.0,
                         double height = 46.0, double confidence = 0.9,
                         Color color = Color::Red) {
    ArmorDetection value;
    value.cx = cx;
    value.cy = cy;
    value.width = width;
    value.height = height;
    value.color = color;
    value.confidence = confidence;
    value.leftBar = LightBar{cx - width / 2 + 5, cy, 10, height, 0, 450, 1};
    value.rightBar = LightBar{cx + width / 2 - 5, cy, 10, height, 0, 450, 2};
    return value;
}

using DetList = std::vector<ArmorDetection>;
constexpr std::pair<int, int> kFrame{640, 480};

}  // namespace

TEST_CASE(detector_red_armor_center_and_geometry) {
    ArmorDetector detector(DetectorConfig{}, Color::Red);
    const DetectionResult result = detector.detect(scene({spec(320, 240, Color::Red)}));
    CHECK_EQ(result.bars.size(), std::size_t{2});
    CHECK_EQ(result.armors.size(), std::size_t{1});
    const ArmorDetection& armor = result.armors[0];
    CHECK(armor.color == Color::Red);
    CHECK_NEAR(armor.cx, 320.0, 1.0);
    CHECK_NEAR(armor.cy, 240.0, 1.0);
    CHECK_NEAR(armor.width, 86.0, 3.0);
    CHECK_NEAR(armor.height, 46.0, 2.0);
    CHECK(armor.confidence > 0.9);
    CHECK(armor.leftBar.cx < armor.rightBar.cx);
    CHECK(result.elapsedMs >= 0.0);
}

TEST_CASE(detector_blue_armor_when_blue_selected) {
    ArmorDetector detector(DetectorConfig{}, Color::Blue);
    const DetectionResult result = detector.detect(scene({spec(410, 190, Color::Blue)}));
    CHECK_EQ(result.armors.size(), std::size_t{1});
    CHECK(result.armors[0].color == Color::Blue);
    CHECK_NEAR(result.armors[0].cx, 410.0, 1.0);
    CHECK_NEAR(result.armors[0].cy, 190.0, 1.0);
}

TEST_CASE(detector_mixed_scene_extracts_only_selected_colour) {
    const cv::Mat image = scene({spec(180, 240, Color::Red), spec(470, 240, Color::Blue)});
    ArmorDetector red(DetectorConfig{}, Color::Red);
    const DetectionResult redResult = red.detect(image);
    CHECK_EQ(redResult.bars.size(), std::size_t{2});
    for (const auto& bar : redResult.bars) CHECK(bar.cx < 320.0);
    CHECK_EQ(redResult.armors.size(), std::size_t{1});
    CHECK(redResult.armors[0].color == Color::Red);
    CHECK_NEAR(redResult.armors[0].cx, 180.0, 1.0);

    ArmorDetector blue(DetectorConfig{}, Color::Blue);
    const DetectionResult blueResult = blue.detect(image);
    CHECK_EQ(blueResult.bars.size(), std::size_t{2});
    for (const auto& bar : blueResult.bars) CHECK(bar.cx > 320.0);
    CHECK_EQ(blueResult.armors.size(), std::size_t{1});
    CHECK(blueResult.armors[0].color == Color::Blue);
    CHECK_NEAR(blueResult.armors[0].cx, 470.0, 1.0);
}

TEST_CASE(detector_opposite_colour_has_no_candidates) {
    ArmorDetector detector(DetectorConfig{}, Color::Blue);
    const DetectionResult result = detector.detect(scene({spec(320, 240, Color::Red)}));
    CHECK(result.bars.empty());
    CHECK(result.armors.empty());
    detector.setColor(Color::Red);
    CHECK(detector.color() == Color::Red);
    CHECK_EQ(detector.detect(scene({spec(320, 240, Color::Red)})).armors.size(), std::size_t{1});
}

TEST_CASE(detector_negative_samples) {
    ArmorDetector detector;
    cv::Mat single = blank();
    drawBars(single, {320});
    auto result = detector.detect(single);
    CHECK_EQ(result.bars.size(), std::size_t{1});
    CHECK(result.armors.empty());

    cv::Mat horizontal = blank();
    for (const int cy : {210, 270}) {
        cv::rectangle(horizontal, cv::Point(270, cy - 5), cv::Point(370, cy + 5), redBright(),
                      cv::FILLED);
    }
    result = detector.detect(horizontal);
    CHECK(result.bars.empty());
    CHECK(result.armors.empty());

    cv::Mat unequal = blank();
    drawBars(unequal, {200}, redBright(), 240, 11, 46);
    drawBars(unequal, {280}, redBright(), 240, 11, 20);
    result = detector.detect(unequal);
    CHECK_EQ(result.bars.size(), std::size_t{2});
    CHECK(result.armors.empty());

    cv::Mat shifted = blank();
    drawBars(shifted, {200}, redBright(), 210, 11, 47);
    drawBars(shifted, {280}, redBright(), 270, 11, 47);
    result = detector.detect(shifted);
    CHECK_EQ(result.bars.size(), std::size_t{2});
    CHECK(result.armors.empty());

    cv::Mat tooClose = blank();
    drawBars(tooClose, {300, 318});
    CHECK(detector.detect(tooClose).armors.empty());
    cv::Mat tooFar = blank();
    drawBars(tooFar, {220, 460});
    CHECK(detector.detect(tooFar).armors.empty());

    cv::Mat dark = blank();
    drawBars(dark, {280, 360}, cv::Scalar(0, 0, 80));
    result = detector.detect(dark);
    CHECK(result.bars.empty());
    CHECK(result.armors.empty());

    result = detector.detect(scene({}, 3.0, 3));
    CHECK(result.bars.empty());
    CHECK(result.armors.empty());
}

TEST_CASE(detector_tilted_armor_within_and_beyond_limit) {
    ArmorDetector detector;
    for (const double tilt : {12.0, 18.0, 25.0, -18.0}) {
        ArmorSpec armor = spec(320, 240);
        armor.tiltDeg = tilt;
        const DetectionResult result = detector.detect(scene({armor}));
        CHECK_EQ(result.armors.size(), std::size_t{1});
        if (!result.armors.empty()) {
            CHECK_NEAR(result.armors[0].cx, 320.0, 1.5);
            CHECK_NEAR(result.armors[0].cy, 240.0, 1.5);
        }
    }
    ArmorSpec extreme = spec(320, 240);
    extreme.tiltDeg = 48.0;
    CHECK(detector.detect(scene({extreme})).armors.empty());
}

TEST_CASE(detector_accepts_wide_perspective_bar_pair) {
    ArmorDetector detector;
    cv::Mat wide = blank();
    // minAreaRect is 46 px tall after thresholding; distance 180 / 46 ~= 3.91.
    // Old 3.80 max_spacing_ratio rejected this real-perspective geometry.
    drawBars(wide, {250, 430});
    const DetectionResult result = detector.detect(wide);
    CHECK_EQ(result.bars.size(), std::size_t{2});
    CHECK_EQ(result.armors.size(), std::size_t{1});
    if (!result.armors.empty()) {
        CHECK_NEAR(result.armors[0].cx, 340.0, 1.5);
        CHECK(result.armors[0].confidence > 0.8);
    }
}

TEST_CASE(detector_small_large_and_wide_armors) {
    ArmorDetector detector;
    std::vector<ArmorSpec> cases;
    ArmorSpec small = spec(200, 240);
    small.barHeight = 26;
    small.barWidth = 7;
    cases.push_back(small);
    ArmorSpec large = spec(450, 240);
    large.barHeight = 70;
    large.barWidth = 14;
    cases.push_back(large);
    ArmorSpec wide = spec(320, 130);
    wide.spacingRatio = 2.8;
    cases.push_back(wide);
    for (const auto& armor : cases) {
        const DetectionResult result = detector.detect(scene({armor}));
        CHECK_EQ(result.armors.size(), std::size_t{1});
        if (!result.armors.empty()) {
            CHECK_NEAR(result.armors[0].cx, armor.cx, 1.5);
            CHECK_NEAR(result.armors[0].cy, armor.cy, 1.5);
        }
    }
}

TEST_CASE(detector_dedup_and_multiple_armors) {
    ArmorDetector detector;
    cv::Mat three = blank();
    drawBars(three, {180, 260, 340});
    DetectionResult result = detector.detect(three);
    CHECK_EQ(result.bars.size(), std::size_t{3});
    CHECK_EQ(result.armors.size(), std::size_t{1});

    result = detector.detect(scene({spec(160, 240), spec(480, 240)}));
    CHECK_EQ(result.armors.size(), std::size_t{2});
    if (result.armors.size() == 2) {
        const double a = result.armors[0].cx;
        const double b = result.armors[1].cx;
        CHECK((std::lround(std::min(a, b)) == 160 && std::lround(std::max(a, b)) == 480));
    }
}

TEST_CASE(detector_noise_and_config) {
    ArmorDetector detector;
    const DetectionResult result = detector.detect(scene({spec(320, 240)}, 4.0, 7));
    CHECK_EQ(result.armors.size(), std::size_t{1});
    if (!result.armors.empty()) CHECK_NEAR(result.armors[0].cx, 320.0, 2.0);

    DetectorConfig strict;
    strict.minValue = 254;
    ArmorDetector strictDetector(strict);
    CHECK_EQ(strictDetector.detect(scene({spec(320, 240)})).armors.size(), std::size_t{1});
    DetectorConfig impossible;
    impossible.minValue = 255;
    impossible.minSaturation = 255;
    impossible.minBarArea = 100000.0;
    ArmorDetector impossibleDetector(impossible);
    CHECK(impossibleDetector.detect(scene({spec(320, 240)})).armors.empty());
}

TEST_CASE(detector_rejects_outer_pair_when_a_third_bar_is_between) {
    ArmorDetector detector;
    cv::Mat three = blank();
    // Adjacent spacing is too tight for a legal armor pair (30 px), but the outer pair
    // (60 px, ratio 1.28) would pass the spacing/aspect rules by skipping the middle light.
    // The containment check borrowed from common RM detectors must reject that outer pair.
    drawBars(three, {280, 310, 340});
    const DetectionResult result = detector.detect(three);
    CHECK_EQ(result.bars.size(), std::size_t{3});
    CHECK(result.armors.empty());
}

TEST_CASE(detector_bright_white_distractors_fail_contour_color_check) {
    ArmorDetector detector;
    cv::Mat white = blank();
    drawBars(white, {220, 420}, cv::Scalar(255, 255, 255));
    const DetectionResult whiteResult = detector.detect(white);
    CHECK(whiteResult.bars.empty());
    CHECK(whiteResult.armors.empty());

    // A real target next to a bright white bar must keep working; the white bar itself
    // must not enter the bar list (previously the full-image HSV mask did this filtering).
    ArmorSpec armor = spec(300, 240);
    cv::Mat mixed = scene({armor});
    cv::rectangle(mixed, cv::Point(449, 216), cv::Point(459, 263), cv::Scalar(255, 255, 255),
                  cv::FILLED);
    const DetectionResult mixedResult = detector.detect(mixed);
    CHECK_EQ(mixedResult.bars.size(), std::size_t{2});
    CHECK_EQ(mixedResult.armors.size(), std::size_t{1});
}

TEST_CASE(detector_real_armor_sample_with_overexposed_red_cores) {
    const cv::Mat image = cv::imread(
        (rmvtest::sourceDir() / "tests" / "fixtures" / "rm_auto_aim_sample_red.png").string(),
        cv::IMREAD_COLOR);
    CHECK(!image.empty());
    if (image.empty()) return;
    ArmorDetector detector(DetectorConfig{}, Color::Red);
    const DetectionResult result = detector.detect(image);
    CHECK_EQ(result.bars.size(), std::size_t{2});
    CHECK_EQ(result.armors.size(), std::size_t{1});
    if (!result.armors.empty()) {
        CHECK_NEAR(result.armors[0].cx, 165.2, 3.0);
        CHECK_NEAR(result.armors[0].cy, 96.0, 3.0);
        CHECK_NEAR(result.armors[0].width, 244.0, 12.0);
        CHECK_NEAR(result.armors[0].height, 97.0, 8.0);
    }
}

TEST_CASE(detector_invalid_images_throw) {
    ArmorDetector detector;
    CHECK_THROWS_AS(detector.detect(cv::Mat()), std::invalid_argument);
    CHECK_THROWS_AS(detector.detect(cv::Mat(480, 640, CV_8UC1)), std::invalid_argument);
    CHECK_THROWS_AS(detector.detect(cv::Mat(480, 640, CV_8UC4)), std::invalid_argument);
}

TEST_CASE(tracker_signed_error_and_id) {
    TargetTracker tracker;
    const TrackResult right = tracker.update({detection(400, 300)}, 0.0, kFrame);
    CHECK(right.valid);
    CHECK(right.state == TrackingState::Tracking);
    CHECK_EQ(right.targetId, std::uint16_t{1});
    CHECK_NEAR(right.centerX, 400.0, 1e-12);
    CHECK_NEAR(right.centerY, 300.0, 1e-12);
    CHECK_NEAR(right.errorX, 0.25, 1e-12);
    CHECK_NEAR(right.errorY, 0.25, 1e-12);
    CHECK_NEAR(right.confidence, 0.9, 1e-12);
    CHECK(right.detection.has_value());
    CHECK_EQ(tracker.targetId(), std::uint16_t{1});

    TargetTracker second;
    const TrackResult leftUp = second.update({detection(240, 180)}, 0.0, kFrame);
    CHECK(leftUp.valid);
    CHECK_NEAR(leftUp.errorX, -0.25, 1e-12);
    CHECK_NEAR(leftUp.errorY, -0.25, 1e-12);
}

TEST_CASE(tracker_search_region_is_around_prediction_and_clipped) {
    TargetTracker tracker;
    tracker.update({detection(400, 300)}, 0.0, kFrame);
    const auto region = tracker.searchRegion(1.0 / 30.0, kFrame);
    CHECK(region.has_value());
    if (region.has_value()) {
        CHECK(region->x >= 0);
        CHECK(region->y >= 0);
        CHECK(region->x + region->width <= kFrame.first);
        CHECK(region->y + region->height <= kFrame.second);
        CHECK(region->width < kFrame.first);
        CHECK(region->height < kFrame.second);
        CHECK(region->x <= 400 - 100);
        CHECK(region->x + region->width >= 400 + 100);
        CHECK(region->y <= 300 - 60);
        CHECK(region->y + region->height >= 300 + 60);
    }
    // Beyond the reacquire window there is no valid predicted region.
    CHECK(!tracker.searchRegion(1.0, kFrame).has_value());
    TargetTracker fresh;
    CHECK(!fresh.searchRegion(0.0, kFrame).has_value());
}

TEST_CASE(tracker_loss_is_immediately_invalid_zero) {
    TargetTracker tracker;
    CHECK(tracker.update({detection(420, 300)}, 0.0, kFrame).valid);
    TrackResult lost = tracker.update({}, 1.0 / 30.0, kFrame);
    CHECK(!lost.valid);
    CHECK(lost.state == TrackingState::Lost);
    CHECK_EQ(lost.targetId, std::uint16_t{0});
    CHECK(!lost.detection.has_value());
    CHECK_EQ(lost.confidence, 0.0);
    CHECK_EQ(lost.centerX, 0.0);
    CHECK_EQ(lost.centerY, 0.0);
    CHECK_EQ(lost.width, 0.0);
    CHECK_EQ(lost.height, 0.0);
    CHECK_EQ(lost.errorX, 0.0);
    CHECK_EQ(lost.errorY, 0.0);
    for (int index = 2; index < 100; ++index) {
        lost = tracker.update({}, index / 30.0, kFrame);
        CHECK(!lost.valid);
        CHECK_EQ(lost.errorX, 0.0);
        CHECK_EQ(lost.errorY, 0.0);
        CHECK_EQ(lost.targetId, std::uint16_t{0});
    }
}

TEST_CASE(tracker_searching_before_first_target) {
    TargetTracker tracker;
    const TrackResult result = tracker.update({}, 0.0, kFrame);
    CHECK(!result.valid);
    CHECK(result.state == TrackingState::Searching);
    CHECK_EQ(result.errorX, 0.0);
    CHECK_EQ(result.errorY, 0.0);
    CHECK_EQ(result.targetId, std::uint16_t{0});
}

TEST_CASE(tracker_short_dropout_reacquires_same_id) {
    TargetTracker tracker;
    CHECK_EQ(tracker.update({detection(320)}, 0.0, kFrame).targetId, std::uint16_t{1});
    for (int index = 1; index < 5; ++index) {
        const TrackResult result = tracker.update({}, index / 30.0, kFrame);
        CHECK(!result.valid);
        CHECK(result.state == TrackingState::Lost);
    }
    const TrackResult again = tracker.update({detection(325)}, 5.0 / 30.0, kFrame);
    CHECK(again.valid);
    CHECK_EQ(again.targetId, std::uint16_t{1});
    CHECK(again.state == TrackingState::Tracking);
    CHECK(tracker.update({}, 6.0 / 30.0, kFrame).state == TrackingState::Lost);
}

TEST_CASE(tracker_long_miss_allocates_new_id) {
    TrackerConfig config;
    config.reacquireWindowS = 0.25;
    config.maxDtS = 0.12;
    TargetTracker tracker(config);
    CHECK_EQ(tracker.update({detection(320)}, 0.0, kFrame).targetId, std::uint16_t{1});
    CHECK(!tracker.update({}, 0.3, kFrame).valid);
    const TrackResult reacquired = tracker.update({detection(325)}, 0.31, kFrame);
    CHECK(reacquired.valid);
    CHECK_EQ(reacquired.targetId, std::uint16_t{2});
}

TEST_CASE(tracker_constant_velocity_follows_and_keeps_id) {
    TargetTracker tracker;
    double maxLag = 0.0;
    const double speedPxS = 220.0;
    for (int index = 0; index < 90; ++index) {
        const double now = index / 30.0;
        const double truthX = 180.0 + speedPxS * now;
        const double truthY = 240.0 + 30.0 * now;
        const TrackResult result = tracker.update({detection(truthX, truthY)}, now, kFrame);
        CHECK(result.valid);
        CHECK_EQ(result.targetId, std::uint16_t{1});
        CHECK(result.state == TrackingState::Tracking);
        if (index > 0) {
            const double expectedX = std::max(-1.0, std::min(1.0, (result.centerX - 320.0) / 320.0));
            const double expectedY = std::max(-1.0, std::min(1.0, (result.centerY - 240.0) / 240.0));
            CHECK_NEAR(result.errorX, expectedX, 1e-9);
            CHECK_NEAR(result.errorY, expectedY, 1e-9);
        }
        maxLag = std::max(maxLag, std::abs(result.centerX - truthX));
    }
    CHECK(maxLag < 12.0);
}

TEST_CASE(tracker_filter_reduces_small_jitter) {
    TargetTracker tracker;
    std::vector<double> raw, filtered;
    for (int index = 0; index < 120; ++index) {
        const double offset = index % 2 == 0 ? 2.0 : -2.0;
        const double now = index / 30.0;
        raw.push_back(offset);
        const TrackResult result = tracker.update({detection(320.0 + offset)}, now, kFrame);
        CHECK(result.valid);
        if (index >= 30) filtered.push_back(result.centerX - 320.0);
    }
    double rawAbs = 0.0;
    double filteredAbs = 0.0;
    for (int index = 30; index < 120; ++index) rawAbs += std::abs(raw[index]);
    for (const double value : filtered) filteredAbs += std::abs(value);
    rawAbs /= 90.0;
    filteredAbs /= static_cast<double>(filtered.size());
    CHECK(filteredAbs < rawAbs * 0.8);
}

TEST_CASE(tracker_association_and_reset) {
    TargetTracker tracker;
    CHECK_EQ(tracker.update({detection(320)}, 0.0, kFrame).targetId, std::uint16_t{1});
    const TrackResult nearest =
        tracker.update({detection(460), detection(332)}, 1.0 / 30.0, kFrame);
    CHECK(nearest.valid);
    CHECK_EQ(nearest.targetId, std::uint16_t{1});
    CHECK(std::abs(nearest.centerX - 332.0) < 12.0);
    CHECK(nearest.detection.has_value());
    if (nearest.detection.has_value()) CHECK_NEAR(nearest.detection->cx, 332.0, 1e-9);

    const TrackResult jumped = tracker.update({detection(520)}, 2.0 / 30.0, kFrame);
    CHECK(jumped.valid);
    CHECK_EQ(jumped.targetId, std::uint16_t{2});

    tracker.reset();
    CHECK_EQ(tracker.targetId(), std::uint16_t{0});
    CHECK(tracker.update({}, 0.1, kFrame).state == TrackingState::Searching);
    const TrackResult fresh = tracker.update({detection(320)}, 0.2, kFrame);
    CHECK(fresh.valid);
    CHECK_EQ(fresh.targetId, std::uint16_t{1});
}

TEST_CASE(tracker_backwards_time_and_invalid_arguments) {
    TargetTracker tracker;
    CHECK_EQ(tracker.update({detection(320)}, 1.0, kFrame).targetId, std::uint16_t{1});
    const TrackResult result = tracker.update({detection(330)}, 0.5, kFrame);
    CHECK(result.valid);
    CHECK_EQ(result.targetId, std::uint16_t{1});
    CHECK_NEAR(result.centerX, 330.0, 1e-9);
    CHECK_THROWS_AS(tracker.update({}, 0.0, {0, 480}), std::invalid_argument);
    CHECK_THROWS_AS(tracker.update({}, std::nan(""), kFrame), std::invalid_argument);
    CHECK_THROWS_AS(tracker.update({}, INFINITY, kFrame), std::invalid_argument);
}
