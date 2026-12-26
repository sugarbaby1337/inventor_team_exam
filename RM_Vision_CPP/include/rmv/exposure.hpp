#pragma once

#include <string>

namespace rmv {

constexpr int kExposureSliderMinPos = 0;
constexpr int kExposureSliderMaxPos = 60;   // -3.0 .. +3.0 EV in 0.1 EV steps
constexpr int kExposureSliderCenterPos = 30;

struct ExposureSliderBounds {
    int x0 = 0;
    int x1 = 0;
    int y = 0;
    int hitTop = 0;
    int hitBottom = 0;
};

int exposureEvToSlider(double ev);
double exposureSliderToEv(int position);
std::string formatExposureEv(double ev);
ExposureSliderBounds exposureSliderBounds(int imageWidth, int imageHeight);
int exposureSliderValueAtX(int x, int x0, int x1);

}  // namespace rmv
