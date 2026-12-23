/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#include "DualCctFuser.h"

#include <cmath>
#include <limits>

namespace android {
namespace hardware {
namespace sensors {
namespace V2_1 {
namespace subhal {
namespace implementation {
namespace fusionlight {

void DualCctFuser::reset() {
    std::lock_guard lock(mutex_);
    front_samples_.clear();
    rear_samples_.clear();
    active_source_ = CctSource::kNone;
    last_emitted_ts_ns_ = 0;
}

bool DualCctFuser::isValidCct(float cct) {
    return std::isfinite(cct) && cct >= kMinValidCct && cct <= kMaxValidCct;
}

void DualCctFuser::pruneStale(std::deque<Sample>& queue, int64_t now_ns) {
    while (!queue.empty()) {
        const int64_t ts = queue.front().timestamp_ns;
        if (now_ns > ts && now_ns - ts > kStaleTimeoutNs) {
            queue.pop_front();
        } else {
            break;
        }
    }
}

float DualCctFuser::computeAverageLux(const std::deque<Sample>& queue) {
    if (queue.empty()) {
        return 0.0f;
    }
    double sum = 0.0;
    for (const auto& sample : queue) {
        sum += sample.lux;
    }
    return static_cast<float>(sum / static_cast<double>(queue.size()));
}

std::optional<float> DualCctFuser::latestValidCct(const std::deque<Sample>& queue) {
    for (auto it = queue.rbegin(); it != queue.rend(); ++it) {
        if (it->cct_valid) {
            return it->cct;
        }
    }
    return std::nullopt;
}

std::optional<DualCctFuser::FusedCctOutput> DualCctFuser::onFrontSample(int64_t ts_ns, float lux,
                                                                        float cct, bool cct_valid) {
    if (ts_ns <= 0 || !std::isfinite(lux) || lux < 0.0f) {
        return std::nullopt;
    }
    const bool valid = cct_valid && isValidCct(cct);

    std::lock_guard lock(mutex_);
    if (!front_samples_.empty() && ts_ns < front_samples_.back().timestamp_ns) {
        // Ignore out-of-order front sample to keep stale pruning monotonic.
        return std::nullopt;
    }
    front_samples_.push_back(Sample{ts_ns, lux, valid ? cct : -1.0f, valid});
    while (front_samples_.size() > kWindowSize) {
        front_samples_.pop_front();
    }
    pruneStale(front_samples_, ts_ns);
    pruneStale(rear_samples_, ts_ns);
    return fuseLocked(ts_ns);
}

std::optional<DualCctFuser::FusedCctOutput> DualCctFuser::onRearSample(int64_t ts_ns, float lux,
                                                                       float cct) {
    if (ts_ns <= 0 || !std::isfinite(lux) || lux < 0.0f) {
        return std::nullopt;
    }
    const bool valid = isValidCct(cct);

    std::lock_guard lock(mutex_);
    if (!rear_samples_.empty() && ts_ns < rear_samples_.back().timestamp_ns) {
        // Ignore out-of-order rear sample to keep stale pruning monotonic.
        return std::nullopt;
    }
    rear_samples_.push_back(Sample{ts_ns, lux, valid ? cct : -1.0f, valid});
    while (rear_samples_.size() > kWindowSize) {
        rear_samples_.pop_front();
    }
    pruneStale(rear_samples_, ts_ns);
    pruneStale(front_samples_, ts_ns);
    return fuseLocked(ts_ns);
}

std::optional<DualCctFuser::FusedCctOutput> DualCctFuser::fuseLocked(int64_t event_ts_ns) {
    const auto front_cct = latestValidCct(front_samples_);
    const auto rear_cct = latestValidCct(rear_samples_);
    const float front_avg_lux = computeAverageLux(front_samples_);
    const float rear_avg_lux = computeAverageLux(rear_samples_);

    CctSource chosen = CctSource::kNone;
    float fused_cct = -1.0f;

    if (front_cct.has_value() && rear_cct.has_value()) {
        if (active_source_ == CctSource::kFront) {
            chosen = (rear_avg_lux > front_avg_lux * kHysteresisRatio) ? CctSource::kRear
                                                                       : CctSource::kFront;
        } else if (active_source_ == CctSource::kRear) {
            chosen = (front_avg_lux > rear_avg_lux * kHysteresisRatio) ? CctSource::kFront
                                                                       : CctSource::kRear;
        } else {
            chosen = (front_avg_lux >= rear_avg_lux) ? CctSource::kFront : CctSource::kRear;
        }
        fused_cct = (chosen == CctSource::kFront) ? *front_cct : *rear_cct;
    } else if (front_cct.has_value()) {
        chosen = CctSource::kFront;
        fused_cct = *front_cct;
    } else if (rear_cct.has_value()) {
        chosen = CctSource::kRear;
        fused_cct = *rear_cct;
    } else {
        active_source_ = CctSource::kNone;
        return std::nullopt;
    }

    active_source_ = chosen;

    int64_t out_ts_ns = event_ts_ns;
    if (last_emitted_ts_ns_ > 0 && out_ts_ns <= last_emitted_ts_ns_) {
        out_ts_ns = (last_emitted_ts_ns_ < std::numeric_limits<int64_t>::max())
                            ? last_emitted_ts_ns_ + 1
                            : last_emitted_ts_ns_;
    }
    last_emitted_ts_ns_ = out_ts_ns;

    return FusedCctOutput{
            .timestamp_ns = out_ts_ns,
            .fused_cct = fused_cct,
            .front_cct = front_cct.value_or(-1.0f),
            .rear_cct = rear_cct.value_or(-1.0f),
            .source = chosen,
            .front_avg_lux = front_avg_lux,
            .rear_avg_lux = rear_avg_lux,
    };
}

}  // namespace fusionlight
}  // namespace implementation
}  // namespace subhal
}  // namespace V2_1
}  // namespace sensors
}  // namespace hardware
}  // namespace android
