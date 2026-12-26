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

}  // namespace rmv
