#include "rmv/exposure.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace rmv {

int exposureEvToSlider(double ev) {
    const double clamped = std::max(-3.0, std::min(3.0, ev));
    const long long position = std::llround(clamped * 10.0) + kExposureSliderCenterPos;
    return static_cast<int>(
        std::max<long long>(kExposureSliderMinPos, std::min<long long>(kExposureSliderMaxPos, position)));
}

double exposureSliderToEv(int position) {
    const int clamped =
        std::max(kExposureSliderMinPos, std::min(kExposureSliderMaxPos, position));
    return static_cast<double>(clamped - kExposureSliderCenterPos) / 10.0;
}

std::string formatExposureEv(double ev) {
    std::ostringstream out;
    out << std::showpos << std::fixed << std::setprecision(1) << ev << " EV";
    return out.str();
}

ExposureSliderBounds exposureSliderBounds(int imageWidth, int imageHeight) {
    ExposureSliderBounds bounds;
    const int margin = std::max(24, imageWidth / 4);
    bounds.x0 = margin;
    bounds.x1 = std::max(bounds.x0 + 1, imageWidth - margin);
    // Keep the slider band above the bottom runtime label (which sits at height-12).
    bounds.y = std::max(24, imageHeight - 68);
    bounds.hitTop = bounds.y - 18;
    bounds.hitBottom = bounds.y + 18;
    return bounds;
}

int exposureSliderValueAtX(int x, int x0, int x1) {
    if (x1 <= x0) return kExposureSliderCenterPos;
    const double ratio =
        static_cast<double>(std::max(x0, std::min(x1, x)) - x0) /
        static_cast<double>(x1 - x0);
    return std::max(kExposureSliderMinPos,
                    std::min(kExposureSliderMaxPos,
                             static_cast<int>(std::lround(ratio * kExposureSliderMaxPos))));
}

}  // namespace rmv
