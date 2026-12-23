/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <optional>

namespace android {
namespace hardware {
namespace sensors {
namespace V2_1 {
namespace subhal {
namespace implementation {
namespace fusionlight {

// Dual-sensor CCT fusion modeled after stock PJE110_16.0.5.1301(CN01)
// AiCurveManager::decisionDataUsage(): keep a rolling window of front and rear
// lux/CCT readings and select the unblocked side (higher average lux) with
// hysteresis to prevent rapid oscillation.
class DualCctFuser final {
  public:
    static constexpr size_t kWindowSize = 10;
    static constexpr int64_t kStaleTimeoutNs = 3'000'000'000LL;
    static constexpr float kHysteresisRatio = 1.15f;
    static constexpr float kMinValidCct = 1000.0f;
    static constexpr float kMaxValidCct = 20000.0f;

    enum class CctSource : int32_t {
        kNone = 0,
        kFront = 1,
        kRear = 2,
    };

    struct FusedCctOutput {
        int64_t timestamp_ns = 0;
        float fused_cct = 0.0f;
        float front_cct = -1.0f;
        float rear_cct = -1.0f;
        CctSource source = CctSource::kNone;
        float front_avg_lux = 0.0f;
        float rear_avg_lux = 0.0f;
    };

    void reset();

    std::optional<FusedCctOutput> onFrontSample(int64_t ts_ns, float lux, float cct,
                                                bool cct_valid);
    std::optional<FusedCctOutput> onRearSample(int64_t ts_ns, float lux, float cct);

  private:
    struct Sample {
        int64_t timestamp_ns = 0;
        float lux = 0.0f;
        float cct = -1.0f;
        bool cct_valid = false;
    };

    static bool isValidCct(float cct);
    static void pruneStale(std::deque<Sample>& queue, int64_t now_ns);
    static float computeAverageLux(const std::deque<Sample>& queue);
    static std::optional<float> latestValidCct(const std::deque<Sample>& queue);

    std::optional<FusedCctOutput> fuseLocked(int64_t event_ts_ns);

    std::mutex mutex_;
    std::deque<Sample> front_samples_;
    std::deque<Sample> rear_samples_;
    CctSource active_source_ = CctSource::kNone;
    int64_t last_emitted_ts_ns_ = 0;
};

}  // namespace fusionlight
}  // namespace implementation
}  // namespace subhal
}  // namespace V2_1
}  // namespace sensors
}  // namespace hardware
}  // namespace android
