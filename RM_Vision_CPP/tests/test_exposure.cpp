#include <algorithm>
#include <string>
#include <vector>

#include "rmv/camera.hpp"
#include "rmv/config.hpp"
#include "rmv/exposure.hpp"
#include "test_framework.hpp"

using namespace rmv;

namespace {

bool hasFlagValue(const std::vector<std::string>& args, const std::string& flag,
                  const std::string& expected) {
    for (std::size_t i = 0; i + 1 < args.size(); ++i) {
        if (args[i] == flag && args[i + 1] == expected) return true;
    }
    return false;
}

class DummySource : public CameraSource {
public:
    std::optional<Frame> read() override { return std::nullopt; }
    double fps() const override { return 30.0; }
};

}  // namespace

TEST_CASE(exposure_config_builds_csi_ev_argument) {
    CameraConfig config;
    config.width = 640;
    config.height = 480;
    config.fps = 30;

    std::vector<std::string> args = buildCsiCommand("rpicam-vid", config);
    CHECK(hasFlagValue(args, "--ev", "0.0"));
    CHECK(hasFlagValue(args, "--codec", "mjpeg"));
    CHECK(hasFlagValue(args, "--width", "640"));
    CHECK(hasFlagValue(args, "--output", "-"));

    config.exposureEv = 2.5;
    args = buildCsiCommand("rpicam-vid", config);
    CHECK(hasFlagValue(args, "--ev", "2.5"));
    config.exposureEv = -3.0;
    args = buildCsiCommand("rpicam-vid", config);
    CHECK(hasFlagValue(args, "--ev", "-3.0"));
}

TEST_CASE(exposure_slider_mapping_and_clamping) {
    CHECK_EQ(exposureEvToSlider(0.0), 30);
    CHECK_EQ(exposureEvToSlider(-3.0), 0);
    CHECK_EQ(exposureEvToSlider(3.0), 60);
    CHECK_EQ(exposureEvToSlider(99.0), 60);
    CHECK_EQ(exposureEvToSlider(-99.0), 0);
    CHECK_NEAR(exposureSliderToEv(30), 0.0, 1e-12);
    CHECK_NEAR(exposureSliderToEv(42), 1.2, 1e-12);
    CHECK_NEAR(exposureSliderToEv(8), -2.2, 1e-12);
    CHECK_NEAR(exposureSliderToEv(999), 3.0, 1e-12);
    CHECK_NEAR(exposureSliderToEv(-999), -3.0, 1e-12);
    for (int position = 0; position <= 60; ++position) {
        CHECK_EQ(exposureEvToSlider(exposureSliderToEv(position)), position);
    }
    CHECK_NEAR(exposureSliderToEv(exposureEvToSlider(0.46)), 0.5, 1e-12);
}

TEST_CASE(exposure_ev_display_text_and_source_capability) {
    CHECK_EQ(formatExposureEv(0.0), std::string("+0.0 EV"));
    CHECK_EQ(formatExposureEv(1.2), std::string("+1.2 EV"));
    CHECK_EQ(formatExposureEv(-2.3), std::string("-2.3 EV"));

    DummySource dummySource;
    CHECK(!dummySource.supportsExposureEv());
    CHECK_THROWS_AS(dummySource.setExposureEv(1.0), CameraError);
}
