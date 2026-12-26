#pragma once

#include <string>

namespace rmv {

constexpr int kExposureSliderMinPos = 0;
constexpr int kExposureSliderMaxPos = 60;   // -3.0 .. +3.0 EV in 0.1 EV steps
constexpr int kExposureSliderCenterPos = 30;

int exposureEvToSlider(double ev);
double exposureSliderToEv(int position);
std::string formatExposureEv(double ev);

}  // namespace rmv
