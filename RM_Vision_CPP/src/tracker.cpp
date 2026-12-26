#include "rmv/tracker.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace rmv {
namespace {

double clipDouble(double value, double lower, double upper) {
    return std::max(lower, std::min(upper, value));
}

}  // namespace

TargetTracker::TargetTracker(TrackerConfig config) : config_(std::move(config)) {}

void TargetTracker::reset() {
    track_.reset();
    lastCenter_.reset();
    hadTarget_ = false;
    nextId_ = 1;
}

std::uint16_t TargetTracker::targetId() const {
    return track_.has_value() && hadTarget_ ? track_->targetId : 0;
}

std::optional<SearchRegion> TargetTracker::searchRegion(double nowS,
                                                        std::pair<int, int> frameSize) const {
    if (!track_.has_value() || frameSize.first <= 0 || frameSize.second <= 0) {
        return std::nullopt;
    }
    if (!std::isfinite(nowS) || nowS < track_->lastSeenS ||
        nowS - track_->lastSeenS > config_.reacquireWindowS) {
        return std::nullopt;
    }
    const double gap = std::max(0.0, nowS - track_->lastSeenS);
    const double dt = clipDouble(gap, 1e-3, config_.maxDtS);
    const double predictedX = track_->x + track_->vx * dt;
    const double predictedY = track_->y + track_->vy * dt;
    // Generous around the predicted armor box, plus a small velocity-uncertainty margin.
    // If the target jumps/reappears outside this area, an empty ROI result triggers a
    // full-frame fallback in the pipeline, so recall is not traded away for speed.
    const double halfWidth = std::max(1.35 * track_->width, 96.0) +
                             std::abs(track_->vx) * 0.05;
    const double halfHeight = std::max(1.55 * track_->height, 60.0) +
                              std::abs(track_->vy) * 0.05;
    const int x0 = std::max(0, static_cast<int>(std::floor(predictedX - halfWidth)));
    const int y0 = std::max(0, static_cast<int>(std::floor(predictedY - halfHeight)));
    const int x1 = std::min(frameSize.first,
                            static_cast<int>(std::ceil(predictedX + halfWidth)));
    const int y1 = std::min(frameSize.second,
                            static_cast<int>(std::ceil(predictedY + halfHeight)));
    if (x1 <= x0 || y1 <= y0) return std::nullopt;
    const double roiArea = static_cast<double>(x1 - x0) * static_cast<double>(y1 - y0);
    if (roiArea >= 0.85 * static_cast<double>(frameSize.first) *
                         static_cast<double>(frameSize.second)) {
        return std::nullopt;
    }
    SearchRegion region;
    region.x = x0;
    region.y = y0;
    region.width = x1 - x0;
    region.height = y1 - y0;
    return region;
}

std::uint16_t TargetTracker::allocateId() {
    const std::uint16_t allocated = nextId_;
    nextId_ = allocated >= 65535 ? 1 : static_cast<std::uint16_t>(allocated + 1);
    return allocated;
}

ArmorDetection TargetTracker::selectNew(const std::vector<ArmorDetection>& detections,
                                        std::pair<int, int> frameSize) const {
    const double width = static_cast<double>(frameSize.first);
    const double height = static_cast<double>(frameSize.second);
    const double frameDiagonal = std::max(std::hypot(width, height), 1.0);
    double refX = width / 2.0;
    double refY = height / 2.0;
    if (track_.has_value()) {
        refX = track_->x;
        refY = track_->y;
    } else if (lastCenter_.has_value()) {
        refX = lastCenter_->first;
        refY = lastCenter_->second;
    }
    const double weight = config_.reacquireCenterWeight;
    const ArmorDetection* best = &detections.front();
    double bestRank = -std::numeric_limits<double>::infinity();
    for (const auto& detection : detections) {
        const double proximity =
            1.0 - std::min(std::hypot(detection.cx - refX, detection.cy - refY) / frameDiagonal, 1.0);
        const double rank = (1.0 - weight) * detection.confidence + weight * proximity;
        if (rank > bestRank) {
            bestRank = rank;
            best = &detection;
        }
    }
    return *best;
}

TrackResult TargetTracker::invalidResult(TrackingState state) {
    TrackResult result;
    result.valid = false;
    result.state = state;
    return result;
}

TrackResult TargetTracker::update(const std::vector<ArmorDetection>& detections, double nowS,
                                  std::pair<int, int> frameSize) {
    const double width = static_cast<double>(frameSize.first);
    const double height = static_cast<double>(frameSize.second);
    if (frameSize.first <= 0 || frameSize.second <= 0) {
        throw std::invalid_argument("frame_size 必须为正数");
    }
    if (!std::isfinite(nowS)) {
        throw std::invalid_argument("now_s 必须是有限秒数");
    }

    std::optional<Track> track = track_;
    if (track.has_value() && nowS < track->lastSeenS) {
        reset();
        track.reset();
    }
    if (track.has_value() && nowS - track->lastSeenS > config_.reacquireWindowS) {
        track.reset();
        track_.reset();
    }

    std::optional<ArmorDetection> matched;
    if (track.has_value() && !detections.empty()) {
        const double gap = std::max(0.0, nowS - track->lastSeenS);
        const double dt = clipDouble(gap, 1e-3, config_.maxDtS);
        const double predictedX = track->x + track->vx * dt;
        const double predictedY = track->y + track->vy * dt;
        const double gate =
            std::max(config_.assocGateRatio * std::hypot(track->width, track->height),
                     config_.assocGateMinPx);
        double bestDistance = std::numeric_limits<double>::infinity();
        for (const auto& detection : detections) {
            const double distance = std::hypot(detection.cx - predictedX, detection.cy - predictedY);
            if (distance <= gate && distance < bestDistance) {
                matched = detection;
                bestDistance = distance;
            }
        }
    }

    if (track.has_value() && matched.has_value()) {
        const double gap = std::max(0.0, nowS - track->lastSeenS);
        const double dt = clipDouble(gap, 1e-3, config_.maxDtS);
        const double predictedX = track->x + track->vx * dt;
        const double predictedY = track->y + track->vy * dt;
        const double residualX = matched->cx - predictedX;
        const double residualY = matched->cy - predictedY;
        track->x = predictedX + config_.alpha * residualX;
        track->y = predictedY + config_.alpha * residualY;
        track->vx += config_.beta * residualX / dt;
        track->vy += config_.beta * residualY / dt;
        track->width += config_.alpha * (matched->width - track->width);
        track->height += config_.alpha * (matched->height - track->height);
        track->lastSeenS = nowS;
        track_ = track;
        lastCenter_ = std::make_pair(track->x, track->y);
    } else if (!detections.empty()) {
        const ArmorDetection selected = selectNew(detections, frameSize);
        Track fresh;
        fresh.targetId = allocateId();
        fresh.x = selected.cx;
        fresh.y = selected.cy;
        fresh.width = selected.width;
        fresh.height = selected.height;
        fresh.lastSeenS = nowS;
        track_ = fresh;
        track = fresh;
        lastCenter_ = std::make_pair(fresh.x, fresh.y);
        hadTarget_ = true;
        matched = selected;
    } else {
        if (track.has_value() && nowS - track->lastSeenS > config_.reacquireWindowS) {
            track_.reset();
        }
        return invalidResult(hadTarget_ ? TrackingState::Lost : TrackingState::Searching);
    }

    if (!track.has_value() || !matched.has_value()) {
        return invalidResult(hadTarget_ ? TrackingState::Lost : TrackingState::Searching);
    }

    TrackResult result;
    result.valid = true;
    result.state = TrackingState::Tracking;
    result.targetId = track->targetId;
    result.centerX = track->x;
    result.centerY = track->y;
    result.width = std::max(track->width, 1e-6);
    result.height = std::max(track->height, 1e-6);
    result.errorX = clipDouble((track->x - width / 2.0) / (width / 2.0), -1.0, 1.0);
    result.errorY = clipDouble((track->y - height / 2.0) / (height / 2.0), -1.0, 1.0);
    result.confidence = clipDouble(matched->confidence, 0.0, 1.0);
    result.detection = matched;
    return result;
}

}  // namespace rmv
