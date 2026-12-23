/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <atomic>
#include <deque>
#include <mutex>

#include <V2_1/SubHal.h>

#include "DualCctFuser.h"
#include "FusionLightProcessor.h"

namespace android {
namespace hardware {
namespace sensors {
namespace V2_1 {
namespace subhal {
namespace implementation {
namespace fusionlight {

using ::android::hardware::sensors::V1_0::OperationMode;
using ::android::hardware::sensors::V1_0::RateLevel;
using ::android::hardware::sensors::V1_0::Result;
using ::android::hardware::sensors::V1_0::SharedMemInfo;
using ::android::hardware::sensors::V2_1::Event;
using ::android::hardware::sensors::V2_1::implementation::IHalProxyCallback;
using ::android::hardware::sensors::V2_1::implementation::ISensorsSubHal;

class SensorsSubHal : public ISensorsSubHal, public IHalProxyCallback {
  public:
    SensorsSubHal();

    // ISensors
    Return<Result> setOperationMode(OperationMode mode) override;
    Return<Result> activate(int32_t sensor_handle, bool enabled) override;
    Return<Result> batch(int32_t sensor_handle, int64_t sampling_period_ns,
                         int64_t max_report_latency_ns) override;
    Return<Result> flush(int32_t sensor_handle) override;
    Return<void> registerDirectChannel(const SharedMemInfo& mem,
                                       ISensors::registerDirectChannel_cb callback) override;
    Return<Result> unregisterDirectChannel(int32_t channel_handle) override;
    Return<void> configDirectReport(int32_t sensor_handle, int32_t channel_handle, RateLevel rate,
                                    ISensors::configDirectReport_cb callback) override;
    Return<void> getSensorsList_2_1(ISensors::getSensorsList_2_1_cb callback) override;
    Return<Result> injectSensorData_2_1(const Event& event) override;

    // ISensorsSubHal
    Return<void> debug(const hidl_handle& fd, const hidl_vec<hidl_string>& args) override;
    const std::string getName() override;
    Return<Result> initialize(const sp<IHalProxyCallback>& hal_proxy_callback) override;

    // ISensorsCallback
    Return<void> onDynamicSensorsConnected(const hidl_vec<V1_0::SensorInfo>& sensor_infos) override;
    Return<void> onDynamicSensorsDisconnected(const hidl_vec<int32_t>& sensor_handles) override;
    Return<void> onDynamicSensorsConnected_2_1(
            const hidl_vec<V2_1::SensorInfo>& sensor_infos) override;

    // IHalProxyCallback
    void postEvents(const std::vector<Event>& events, ScopedWakelock wakelock) override;
    ScopedWakelock createScopedWakelock(bool lock) override;

  private:
    enum class FlushTarget {
        kRaw,
        kFusionLight,
        kFusionCct,
    };

    struct BatchParams {
        bool configured = false;
        int64_t sampling_period_ns = 0;
        int64_t max_report_latency_ns = 0;
    };

    void emitFusionEvent(Event event);
    void emitFrontCctSample(const FusionLightProcessor::FrontCctSample& sample);
    void emitFusionCctEvent(const DualCctFuser::FusedCctOutput& fused);
    Event makeFusionCctEvent(int32_t handle, const DualCctFuser::FusedCctOutput& fused) const;
    Return<Result> applyHighPwmBatchLocked();
    Return<Result> applyRearBatchLocked();
    int32_t allocateUniqueHandle(const hidl_vec<SensorInfo>& existing, int32_t candidate);

    std::unique_ptr<void, std::function<void(void*)>> lib_handle_;
    V2_1::implementation::ISensorsSubHal* impl_;
    sp<IHalProxyCallback> hal_proxy_callback_;

    // Declared before fusion_light_ so fusion_light_ is destroyed first, ensuring
    // no in-flight CWB callback can touch cct_fuser_ during teardown.
    DualCctFuser cct_fuser_;
    FusionLightProcessor fusion_light_;
    std::mutex control_mutex_;
    std::mutex processor_control_mutex_;
    std::mutex flush_call_mutex_;
    std::mutex flush_mutex_;
    std::deque<FlushTarget> pending_flushes_;
    std::deque<FlushTarget> rear_pending_flushes_;
    std::atomic<int32_t> high_pwm_handle_ = -1;
    std::atomic<int32_t> fusion_light_handle_ = -1;
    std::atomic<int32_t> rear_rgb_handle_ = -1;
    std::atomic<int32_t> fusion_cct_handle_ = -1;
    bool raw_enabled_ = false;
    bool raw_rear_enabled_ = false;
    std::atomic_bool fusion_light_enabled_ = false;
    std::atomic_bool fusion_cct_enabled_ = false;
    std::atomic_bool front_cct_supported_ = false;

    BatchParams raw_high_pwm_batch_;
    BatchParams fusion_light_batch_;
    BatchParams fusion_cct_high_pwm_batch_;
    BatchParams raw_rear_batch_;
    BatchParams fusion_cct_rear_batch_;
};

}  // namespace fusionlight
}  // namespace implementation
}  // namespace subhal
}  // namespace V2_1
}  // namespace sensors
}  // namespace hardware
}  // namespace android
