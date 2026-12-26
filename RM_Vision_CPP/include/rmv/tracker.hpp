#pragma once

#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "rmv/config.hpp"
#include "rmv/types.hpp"

namespace rmv {

struct SearchRegion {
    int x = 0;
    int y = 0;
    int width = 0;
    int height = 0;
};

class TargetTracker {
public:
    explicit TargetTracker(TrackerConfig config = {});

    void reset();
    TrackResult update(const std::vector<ArmorDetection>& detections, double nowS,
                       std::pair<int, int> frameSize);
    std::uint16_t targetId() const;
    std::optional<SearchRegion> searchRegion(double nowS,
                                             std::pair<int, int> frameSize) const;

private:
    struct Track {
        std::uint16_t targetId = 0;
        double x = 0.0;
        double y = 0.0;
        double vx = 0.0;
        double vy = 0.0;
        double width = 0.0;
        double height = 0.0;
        double lastSeenS = 0.0;
    };

    std::uint16_t allocateId();
    ArmorDetection selectNew(const std::vector<ArmorDetection>& detections,
                             std::pair<int, int> frameSize) const;
    static TrackResult invalidResult(TrackingState state);

    TrackerConfig config_;
    std::uint16_t nextId_ = 1;
    std::optional<Track> track_;
    std::optional<std::pair<double, double>> lastCenter_;
    bool hadTarget_ = false;
};

}  // namespace rmv
