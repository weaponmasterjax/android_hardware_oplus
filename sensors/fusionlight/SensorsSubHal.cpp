/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#include "SensorsSubHal.h"

#include <dlfcn.h>

#include <algorithm>
#include <limits>
#include <utility>

#include <android-base/logging.h>
#include <hardware/sensors.h>

using ::android::hardware::sensors::V1_0::MetaDataEventType;
using ::android::hardware::sensors::V1_0::SensorFlagBits;
using ::android::hardware::sensors::V2_0::implementation::ScopedWakelock;
using ::android::hardware::sensors::V2_1::implementation::ISensorsSubHal;

namespace android {
namespace hardware {
namespace sensors {
namespace V2_1 {
namespace subhal {
namespace implementation {
namespace fusionlight {
namespace {

#ifdef BACKEND_SUBHAL_LIB_NAME
constexpr auto kLibName = BACKEND_SUBHAL_LIB_NAME;
#else
constexpr auto kLibName = "sensors.qsh.so";
#endif

constexpr auto kTypeUnderScreenRgbSensor = static_cast<SensorType>(33171070);
constexpr auto kTypeRearRgbSensor = static_cast<SensorType>(33171052);
constexpr auto kTypeMainFusionConfigSensor = static_cast<SensorType>(33171042);
constexpr auto kTypeFusionCctSensor = static_cast<SensorType>(33171001);
constexpr auto kTypeStringFusionCct = "qti.sensor.rgb";
constexpr int32_t kVirtualSensorHandleBase = 0x10000;
constexpr int32_t kVirtualCctHandleOffset = 0x20000;

bool IsVirtualHandle(int32_t sensor_handle) {
    return sensor_handle >= kVirtualSensorHandleBase;
}

int32_t ToVirtualHandle(int32_t sensor_handle) {
    return IsVirtualHandle(sensor_handle) ? sensor_handle
                                          : sensor_handle + kVirtualSensorHandleBase;
}

bool HasHandle(const hidl_vec<SensorInfo>& sensors, int32_t handle) {
    return std::any_of(sensors.begin(), sensors.end(),
                       [handle](const auto& sensor) { return sensor.sensorHandle == handle; });
}

};  // anonymous namespace

SensorsSubHal::SensorsSubHal()
    : lib_handle_(dlopen(kLibName, RTLD_NOW),
                  [](void* handle) {
                      if (handle != nullptr) {
                          dlclose(handle);
                      }
                  }),
      fusion_light_([this](Event event) { emitFusionEvent(std::move(event)); }) {
    if (!lib_handle_) {
        LOG(FATAL) << "dlopen " << kLibName << " failed: " << dlerror();
    }

    const auto get_sub_hal = reinterpret_cast<ISensorsSubHal* (*)(uint32_t*)>(
            dlsym(lib_handle_.get(), "sensorsHalGetSubHal_2_1"));
    if (get_sub_hal == nullptr) {
        LOG(FATAL) << "sensorsHalGetSubHal_2_1 is missing from " << kLibName;
    }
    uint32_t version;
    impl_ = get_sub_hal(&version);
    if (impl_ == nullptr) {
        LOG(FATAL) << "sensorsHalGetSubHal_2_1 returned null";
    }
    fusion_light_.setCctCallback(
            [this](const FusionLightProcessor::FrontCctSample& sample) {
                emitFrontCctSample(sample);
            });
}

Return<Result> SensorsSubHal::setOperationMode(OperationMode mode) {
    return impl_->setOperationMode(mode);
}

Return<Result> SensorsSubHal::activate(int32_t sensor_handle, bool enabled) {
    const int32_t fusion_light_handle = fusion_light_handle_.load();
    const int32_t physical_handle = high_pwm_handle_.load();
    const int32_t rear_handle = rear_rgb_handle_.load();
    const int32_t fusion_cct_handle = fusion_cct_handle_.load();

    const bool is_raw_high_pwm = physical_handle >= 0 && sensor_handle == physical_handle;
    const bool is_fusion_light = fusion_light_handle >= 0 && sensor_handle == fusion_light_handle;
    const bool is_raw_rear = rear_handle >= 0 && sensor_handle == rear_handle;
    const bool is_fusion_cct = fusion_cct_handle >= 0 && sensor_handle == fusion_cct_handle;

    if (!is_raw_high_pwm && !is_fusion_light && !is_raw_rear && !is_fusion_cct) {
        return impl_->activate(sensor_handle, enabled);
    }

    bool sync_processor = false;
    {
        std::lock_guard lock(control_mutex_);

        const bool prev_raw = raw_enabled_;
        const bool prev_light = fusion_light_enabled_.load();
        const bool prev_raw_rear = raw_rear_enabled_;
        const bool prev_cct = fusion_cct_enabled_.load();
        const bool use_front_for_cct = front_cct_supported_.load();

        bool next_raw = prev_raw;
        bool next_light = prev_light;
        bool next_raw_rear = prev_raw_rear;
        bool next_cct = prev_cct;

        if (is_raw_high_pwm) {
            if (prev_raw == enabled) return Result::OK;
            next_raw = enabled;
        } else if (is_fusion_light) {
            if (prev_light == enabled) return Result::OK;
            next_light = enabled;
        } else if (is_raw_rear) {
            if (prev_raw_rear == enabled) return Result::OK;
            next_raw_rear = enabled;
        } else if (is_fusion_cct) {
            if (prev_cct == enabled) return Result::OK;
            next_cct = enabled;
        }

        const bool was_high_pwm_active = prev_raw || prev_light || (prev_cct && use_front_for_cct);
        const bool should_high_pwm_active =
                next_raw || next_light || (next_cct && use_front_for_cct);
        const bool was_rear_active = rear_handle >= 0 && (prev_raw_rear || prev_cct);
        const bool should_rear_active = rear_handle >= 0 && (next_raw_rear || next_cct);
        const bool was_processor_active = prev_light || (prev_cct && use_front_for_cct);
        const bool should_processor_active = next_light || (next_cct && use_front_for_cct);

        bool high_pwm_changed = false;
        if (was_high_pwm_active != should_high_pwm_active) {
            auto result = impl_->activate(physical_handle, should_high_pwm_active);
            if (result != Result::OK) {
                return result;
            }
            high_pwm_changed = true;
        }

        if (was_rear_active != should_rear_active) {
            auto result = impl_->activate(rear_handle, should_rear_active);
            if (result != Result::OK) {
                if (high_pwm_changed) {
                    const Result rb = impl_->activate(physical_handle, was_high_pwm_active);
                    if (rb != Result::OK) {
                        LOG(ERROR) << "Failed to roll back high_pwm activate("
                                   << was_high_pwm_active << "): " << static_cast<int>(rb);
                    }
                }
                return result;
            }
        }

        raw_enabled_ = next_raw;
        raw_rear_enabled_ = next_raw_rear;
        fusion_light_enabled_.store(next_light);
        fusion_cct_enabled_.store(next_cct);

        // Purge pending flushes for disabled physical sensors or clients so stale
        // flush-complete events cannot misroute after re-enable.
        {
            std::lock_guard flush_lock(flush_mutex_);
            if (!should_high_pwm_active) {
                pending_flushes_.clear();
            } else {
                const auto purge = [&](FlushTarget target) {
                    pending_flushes_.erase(
                            std::remove(pending_flushes_.begin(), pending_flushes_.end(), target),
                            pending_flushes_.end());
                };
                if (!next_raw && prev_raw) purge(FlushTarget::kRaw);
                if (!next_light && prev_light) purge(FlushTarget::kFusionLight);
                if (!next_cct && prev_cct) purge(FlushTarget::kFusionCct);
            }
            if (!should_rear_active) {
                rear_pending_flushes_.clear();
            } else {
                const auto purge = [&](FlushTarget target) {
                    rear_pending_flushes_.erase(
                            std::remove(rear_pending_flushes_.begin(), rear_pending_flushes_.end(),
                                        target),
                            rear_pending_flushes_.end());
                };
                if (!next_raw_rear && prev_raw_rear) purge(FlushTarget::kRaw);
                if (!next_cct && prev_cct) purge(FlushTarget::kFusionCct);
            }
        }

        if (is_fusion_cct) {
            cct_fuser_.reset();
        }
        sync_processor = (was_processor_active != should_processor_active);
        if (should_high_pwm_active && (is_raw_high_pwm || is_fusion_light || is_fusion_cct)) {
            const Result br = applyHighPwmBatchLocked();
            if (br != Result::OK) {
                LOG(WARNING) << "applyHighPwmBatchLocked failed: " << static_cast<int>(br);
            }
        }
        if (should_rear_active && (is_raw_rear || is_fusion_cct)) {
            const Result br = applyRearBatchLocked();
            if (br != Result::OK) {
                LOG(WARNING) << "applyRearBatchLocked failed: " << static_cast<int>(br);
            }
        }
    }

    // Call fusion_light_.setEnabled() outside control_mutex_ so thread_.join() and
    // lazy profile/binder initialization cannot block or deadlock activate()/batch().
    if (sync_processor) {
        std::lock_guard proc_lock(processor_control_mutex_);
        const bool desired = fusion_light_enabled_.load() ||
                             (fusion_cct_enabled_.load() && front_cct_supported_.load());
        fusion_light_.setEnabled(desired);
        if (desired) {
            front_cct_supported_.store(fusion_light_.hasCctSupport());
        }
    }
    return Result::OK;
}

Return<Result> SensorsSubHal::applyHighPwmBatchLocked() {
    const int32_t physical_handle = high_pwm_handle_.load();
    if (physical_handle < 0) {
        return Result::OK;
    }
    bool found = false;
    int64_t min_period = 0;
    int64_t min_latency = 0;
    const auto consider = [&](bool active, const BatchParams& params) {
        if (!active || !params.configured) {
            return;
        }
        if (!found) {
            min_period = params.sampling_period_ns;
            min_latency = params.max_report_latency_ns;
            found = true;
        } else {
            min_period = std::min(min_period, params.sampling_period_ns);
            min_latency = std::min(min_latency, params.max_report_latency_ns);
        }
    };
    consider(raw_enabled_, raw_high_pwm_batch_);
    consider(fusion_light_enabled_.load(), fusion_light_batch_);
    consider(fusion_cct_enabled_.load() && front_cct_supported_.load(), fusion_cct_high_pwm_batch_);
    if (!found) {
        return Result::OK;
    }
    return impl_->batch(physical_handle, min_period, min_latency);
}

Return<Result> SensorsSubHal::applyRearBatchLocked() {
    const int32_t rear_handle = rear_rgb_handle_.load();
    if (rear_handle < 0) {
        return Result::OK;
    }
    bool found = false;
    int64_t min_period = 0;
    int64_t min_latency = 0;
    const auto consider = [&](bool active, const BatchParams& params) {
        if (!active || !params.configured) {
            return;
        }
        if (!found) {
            min_period = params.sampling_period_ns;
            min_latency = params.max_report_latency_ns;
            found = true;
        } else {
            min_period = std::min(min_period, params.sampling_period_ns);
            min_latency = std::min(min_latency, params.max_report_latency_ns);
        }
    };
    consider(raw_rear_enabled_, raw_rear_batch_);
    consider(fusion_cct_enabled_.load(), fusion_cct_rear_batch_);
    if (!found) {
        return Result::OK;
    }
    return impl_->batch(rear_handle, min_period, min_latency);
}

Return<Result> SensorsSubHal::batch(int32_t sensor_handle, int64_t sampling_period_ns,
                                    int64_t max_report_latency_ns) {
    const int32_t fusion_light_handle = fusion_light_handle_.load();
    const int32_t physical_handle = high_pwm_handle_.load();
    const int32_t rear_handle = rear_rgb_handle_.load();
    const int32_t fusion_cct_handle = fusion_cct_handle_.load();

    const bool is_raw_high_pwm = physical_handle >= 0 && sensor_handle == physical_handle;
    const bool is_fusion_light = fusion_light_handle >= 0 && sensor_handle == fusion_light_handle;
    const bool is_raw_rear = rear_handle >= 0 && sensor_handle == rear_handle;
    const bool is_fusion_cct = fusion_cct_handle >= 0 && sensor_handle == fusion_cct_handle;

    if (!is_raw_high_pwm && !is_fusion_light && !is_raw_rear && !is_fusion_cct) {
        return impl_->batch(sensor_handle, sampling_period_ns, max_report_latency_ns);
    }
    if (sampling_period_ns <= 0 || max_report_latency_ns < 0) {
        return Result::BAD_VALUE;
    }

    std::lock_guard lock(control_mutex_);
    if (is_raw_high_pwm) {
        const BatchParams prev = raw_high_pwm_batch_;
        raw_high_pwm_batch_ = {true, sampling_period_ns, max_report_latency_ns};
        auto result = applyHighPwmBatchLocked();
        if (result != Result::OK) {
            raw_high_pwm_batch_ = prev;
        }
        return result;
    }
    if (is_fusion_light) {
        const BatchParams prev = fusion_light_batch_;
        fusion_light_batch_ = {true, sampling_period_ns, max_report_latency_ns};
        auto result = applyHighPwmBatchLocked();
        if (result != Result::OK) {
            fusion_light_batch_ = prev;
        }
        return result;
    }
    if (is_raw_rear) {
        const BatchParams prev = raw_rear_batch_;
        raw_rear_batch_ = {true, sampling_period_ns, max_report_latency_ns};
        auto result = applyRearBatchLocked();
        if (result != Result::OK) {
            raw_rear_batch_ = prev;
        }
        return result;
    }

    // is_fusion_cct
    const BatchParams prev_rear = fusion_cct_rear_batch_;
    const BatchParams prev_front = fusion_cct_high_pwm_batch_;
    fusion_cct_rear_batch_ = {true, sampling_period_ns, max_report_latency_ns};
    fusion_cct_high_pwm_batch_ = {true, sampling_period_ns, max_report_latency_ns};
    Result rear_result = Result::OK;
    if (rear_handle >= 0) {
        rear_result = applyRearBatchLocked();
        if (rear_result != Result::OK) {
            fusion_cct_rear_batch_ = prev_rear;
            fusion_cct_high_pwm_batch_ = prev_front;
            return rear_result;
        }
    }
    if (front_cct_supported_.load() && physical_handle >= 0) {
        const Result front_result = applyHighPwmBatchLocked();
        if (front_result != Result::OK) {
            fusion_cct_high_pwm_batch_ = prev_front;
            if (rear_handle < 0) {
                fusion_cct_rear_batch_ = prev_rear;
                return front_result;
            }
            LOG(WARNING) << "applyHighPwmBatchLocked failed for fusion_cct: "
                         << static_cast<int>(front_result);
        }
    }
    return Result::OK;
}

Return<Result> SensorsSubHal::flush(int32_t sensor_handle) {
    const int32_t fusion_light_handle = fusion_light_handle_.load();
    const int32_t high_pwm_handle = high_pwm_handle_.load();
    const int32_t rear_handle = rear_rgb_handle_.load();
    const int32_t fusion_cct_handle = fusion_cct_handle_.load();

    const bool is_raw_high_pwm = high_pwm_handle >= 0 && sensor_handle == high_pwm_handle;
    const bool is_fusion_light = fusion_light_handle >= 0 && sensor_handle == fusion_light_handle;
    const bool is_raw_rear = rear_handle >= 0 && sensor_handle == rear_handle;
    const bool is_fusion_cct = fusion_cct_handle >= 0 && sensor_handle == fusion_cct_handle;

    if (!is_raw_high_pwm && !is_fusion_light && !is_raw_rear && !is_fusion_cct) {
        return impl_->flush(sensor_handle);
    }

    // Lock ordering: flush_call_mutex_ -> control_mutex_ -> flush_mutex_.
    // Keeping control_mutex_ across queue push + impl_->flush prevents TOCTOU
    // races with concurrent activate(..., false) clearing the flush queue.
    std::lock_guard flush_call_lock(flush_call_mutex_);
    std::lock_guard control_lock(control_mutex_);

    bool enabled = false;
    if (is_raw_high_pwm) enabled = raw_enabled_;
    else if (is_fusion_light) enabled = fusion_light_enabled_.load();
    else if (is_raw_rear) enabled = raw_rear_enabled_;
    else if (is_fusion_cct) enabled = fusion_cct_enabled_.load();
    if (!enabled) {
        return Result::BAD_VALUE;
    }

    int32_t target_physical = -1;
    std::deque<FlushTarget>* queue = nullptr;
    FlushTarget target = FlushTarget::kRaw;
    if (is_raw_high_pwm) {
        target_physical = high_pwm_handle;
        queue = &pending_flushes_;
        target = FlushTarget::kRaw;
    } else if (is_fusion_light) {
        target_physical = high_pwm_handle;
        queue = &pending_flushes_;
        target = FlushTarget::kFusionLight;
    } else if (is_raw_rear) {
        target_physical = rear_handle;
        queue = &rear_pending_flushes_;
        target = FlushTarget::kRaw;
    } else {
        // is_fusion_cct: prefer rear sensor queue if available, else front high_pwm.
        if (rear_handle >= 0) {
            target_physical = rear_handle;
            queue = &rear_pending_flushes_;
        } else {
            target_physical = high_pwm_handle;
            queue = &pending_flushes_;
        }
        target = FlushTarget::kFusionCct;
    }

    {
        std::lock_guard lock(flush_mutex_);
        queue->push_back(target);
    }

    auto result = impl_->flush(target_physical);
    if (result != Result::OK) {
        std::lock_guard lock(flush_mutex_);
        for (auto it = queue->rbegin(); it != queue->rend(); ++it) {
            if (*it == target) {
                queue->erase(std::next(it).base());
                break;
            }
        }
    }
    return result;
}

Return<void> SensorsSubHal::registerDirectChannel(const SharedMemInfo& mem,
                                                  ISensors::registerDirectChannel_cb callback) {
    return impl_->registerDirectChannel(mem, callback);
}

Return<Result> SensorsSubHal::unregisterDirectChannel(int32_t channel_handle) {
    return impl_->unregisterDirectChannel(channel_handle);
}

Return<void> SensorsSubHal::configDirectReport(int32_t sensor_handle, int32_t channel_handle,
                                               RateLevel rate,
                                               ISensors::configDirectReport_cb callback) {
    if (sensor_handle == fusion_light_handle_.load() ||
        sensor_handle == fusion_cct_handle_.load()) {
        callback(Result::BAD_VALUE, 0);
        return Void();
    }
    return impl_->configDirectReport(sensor_handle, channel_handle, rate, callback);
}

int32_t SensorsSubHal::allocateUniqueHandle(const hidl_vec<SensorInfo>& existing,
                                            int32_t candidate) {
    if (candidate < 0) {
        candidate = kVirtualCctHandleOffset;
    }
    int64_t next = candidate;
    while (next <= std::numeric_limits<int32_t>::max() &&
           (HasHandle(existing, static_cast<int32_t>(next)) ||
            static_cast<int32_t>(next) == fusion_light_handle_.load())) {
        next += kVirtualSensorHandleBase;
    }
    return (next <= std::numeric_limits<int32_t>::max()) ? static_cast<int32_t>(next) : -1;
}

Return<void> SensorsSubHal::getSensorsList_2_1(ISensors::getSensorsList_2_1_cb callback) {
    return impl_->getSensorsList_2_1([&](const auto& source) {
        const auto high_pwm = std::find_if(source.begin(), source.end(), [](const auto& sensor) {
            return sensor.type == kTypeUnderScreenRgbSensor;
        });

        if (high_pwm == source.end()) {
            callback(source);
            return;
        }

        const auto rear_rgb = std::find_if(source.begin(), source.end(), [](const auto& sensor) {
            return sensor.type == kTypeRearRgbSensor;
        });
        const bool has_existing_fusion_cct =
                std::any_of(source.begin(), source.end(), [](const auto& sensor) {
                    return sensor.typeAsString == kTypeStringFusionCct &&
                           sensor.name == "Oplus FusionCCT Sensor";
                });

        const int32_t high_pwm_handle = high_pwm->sensorHandle;
        const int32_t fusion_light_handle = ToVirtualHandle(high_pwm_handle);
        const int32_t rear_handle = (rear_rgb != source.end()) ? rear_rgb->sensorHandle : -1;

        bool initialize_fusion_light = false;
        bool front_cct_ok = false;
        int32_t fusion_cct_handle = -1;
        {
            std::lock_guard lock(control_mutex_);
            if (high_pwm_handle_.load() < 0 && fusion_light_handle_.load() < 0) {
                high_pwm_handle_.store(high_pwm_handle);
                fusion_light_handle_.store(fusion_light_handle);
                rear_rgb_handle_.store(rear_handle);
                initialize_fusion_light = true;
            } else if (high_pwm_handle_.load() != high_pwm_handle ||
                       fusion_light_handle_.load() != fusion_light_handle) {
                LOG(ERROR) << "FusionLight sensor handles changed after initial enumeration: "
                           << high_pwm_handle_.load() << "/" << fusion_light_handle_.load()
                           << " -> " << high_pwm_handle << "/" << fusion_light_handle;
            }
            if (initialize_fusion_light) {
                const auto main_profile_sensor = std::find_if(
                        source.begin(), source.end(), [](const auto& sensor) {
                            return sensor.type == kTypeMainFusionConfigSensor;
                        });
                const auto profile_sensor =
                        main_profile_sensor == source.end() ? high_pwm : main_profile_sensor;
                fusion_light_.initialize(profile_sensor->name.c_str());
                front_cct_supported_.store(fusion_light_.hasCctSupport());
                LOG(INFO) << "Added FusionLight sensor " << fusion_light_handle
                          << " backed by high-PWM RGB sensor " << high_pwm_handle
                          << " (front_cct_supported=" << front_cct_supported_.load()
                          << ", rear_rgb_handle=" << rear_handle << ")";
            }
            front_cct_ok = front_cct_supported_.load();

            const bool expose_fusion_cct =
                    !has_existing_fusion_cct && (front_cct_ok || rear_handle >= 0);
            if (expose_fusion_cct) {
                fusion_cct_handle = fusion_cct_handle_.load();
                if (fusion_cct_handle < 0) {
                    const int64_t base_candidate =
                            static_cast<int64_t>(high_pwm_handle) + kVirtualCctHandleOffset;
                    const int32_t clamped =
                            (base_candidate <= std::numeric_limits<int32_t>::max())
                                    ? static_cast<int32_t>(base_candidate)
                                    : kVirtualCctHandleOffset;
                    fusion_cct_handle = allocateUniqueHandle(source, clamped);
                    if (fusion_cct_handle >= 0) {
                        fusion_cct_handle_.store(fusion_cct_handle);
                    }
                }
            }
        }

        const size_t extra = 1 + (fusion_cct_handle >= 0 ? 1 : 0);
        auto sensors = hidl_vec<SensorInfo>(source.size() + extra);
        std::copy(source.begin(), source.end(), sensors.begin());

        SensorInfo fusion_light_info = *high_pwm;
        fusion_light_info.sensorHandle = fusion_light_handle;
        fusion_light_info.name = "Oplus FusionLight Sensor";
        fusion_light_info.type = SensorType::LIGHT;
        fusion_light_info.typeAsString = "";
        sensors[source.size()] = std::move(fusion_light_info);

        if (fusion_cct_handle >= 0) {
            SensorInfo cct_info = (rear_rgb != source.end()) ? *rear_rgb : *high_pwm;
            cct_info.sensorHandle = fusion_cct_handle;
            cct_info.name = "Oplus FusionCCT Sensor";
            cct_info.vendor = "oplus";
            cct_info.version = 1;
            cct_info.type = kTypeFusionCctSensor;
            cct_info.typeAsString = kTypeStringFusionCct;
            cct_info.requiredPermission = "";
            cct_info.maxRange = 65535.0f;
            cct_info.resolution = 1.0f;
            cct_info.flags &= ~(static_cast<uint32_t>(SensorFlagBits::WAKE_UP) |
                                static_cast<uint32_t>(SensorFlagBits::DATA_INJECTION) |
                                static_cast<uint32_t>(SensorFlagBits::ADDITIONAL_INFO) |
                                static_cast<uint32_t>(SensorFlagBits::DIRECT_CHANNEL_ASHMEM) |
                                static_cast<uint32_t>(SensorFlagBits::DIRECT_CHANNEL_GRALLOC) |
                                static_cast<uint32_t>(SensorFlagBits::MASK_DIRECT_REPORT));
            sensors[source.size() + 1] = std::move(cct_info);
            LOG(INFO) << "Added FusionCCT sensor " << fusion_cct_handle
                      << " (type=" << static_cast<int32_t>(kTypeFusionCctSensor)
                      << ", stringType=" << kTypeStringFusionCct
                      << ", front_cct=" << front_cct_ok << ", rear_handle=" << rear_handle << ")";
        }

        callback(sensors);
    });
}

Return<Result> SensorsSubHal::injectSensorData_2_1(const Event& event) {
    if (event.sensorHandle == fusion_light_handle_.load() ||
        event.sensorHandle == fusion_cct_handle_.load()) {
        return Result::BAD_VALUE;
    }
    return impl_->injectSensorData_2_1(event);
}

Return<void> SensorsSubHal::debug(const hidl_handle& fd, const hidl_vec<hidl_string>& args) {
    return impl_->debug(fd, args);
}

const std::string SensorsSubHal::getName() {
    return impl_->getName();
}

Return<Result> SensorsSubHal::initialize(const sp<IHalProxyCallback>& hal_proxy_callback) {
    hal_proxy_callback_ = hal_proxy_callback;
    return impl_->initialize(this);
}

Return<void> SensorsSubHal::onDynamicSensorsConnected(
        const hidl_vec<V1_0::SensorInfo>& sensor_infos) {
    return hal_proxy_callback_->onDynamicSensorsConnected(sensor_infos);
}

Return<void> SensorsSubHal::onDynamicSensorsDisconnected(const hidl_vec<int32_t>& sensor_handles) {
    return hal_proxy_callback_->onDynamicSensorsDisconnected(sensor_handles);
}

Return<void> SensorsSubHal::onDynamicSensorsConnected_2_1(
        const hidl_vec<V2_1::SensorInfo>& sensor_infos) {
    return hal_proxy_callback_->onDynamicSensorsConnected_2_1(sensor_infos);
}

void SensorsSubHal::postEvents(const std::vector<Event>& events, ScopedWakelock wakelock) {
    std::vector<Event> output;
    output.reserve(events.size());
    const int32_t physical_handle = high_pwm_handle_.load();
    const int32_t fusion_light_handle = fusion_light_handle_.load();
    const int32_t rear_handle = rear_rgb_handle_.load();
    const int32_t fusion_cct_handle = fusion_cct_handle_.load();
    const bool light_active = fusion_light_enabled_.load();
    const bool cct_active = fusion_cct_enabled_.load();
    const bool need_processor = light_active || (cct_active && front_cct_supported_.load());

    for (const auto& event : events) {
        if (event.sensorType == SensorType::META_DATA &&
            event.u.meta.what == MetaDataEventType::META_DATA_FLUSH_COMPLETE &&
            (event.sensorHandle == physical_handle ||
             (rear_handle >= 0 && event.sensorHandle == rear_handle))) {
            const bool is_rear_flush = rear_handle >= 0 && event.sensorHandle == rear_handle;
            auto& queue = is_rear_flush ? rear_pending_flushes_ : pending_flushes_;
            FlushTarget flush_target = FlushTarget::kRaw;
            bool requested = false;
            {
                std::lock_guard lock(flush_mutex_);
                if (!queue.empty()) {
                    flush_target = queue.front();
                    queue.pop_front();
                    requested = true;
                }
            }
            Event flush_event = event;
            if (requested && flush_target == FlushTarget::kFusionLight) {
                flush_event.sensorHandle = fusion_light_handle;
                fusion_light_.completeFlush(std::move(flush_event));
                continue;
            }
            if (requested && flush_target == FlushTarget::kFusionCct && fusion_cct_handle >= 0) {
                flush_event.sensorHandle = fusion_cct_handle;
                output.push_back(std::move(flush_event));
                continue;
            }
            output.push_back(std::move(flush_event));
            continue;
        }

        // Forward every non-flush event unchanged.
        output.push_back(event);
        if (event.sensorType == kTypeUnderScreenRgbSensor) {
            if (need_processor && fusion_light_handle >= 0) {
                fusion_light_.process(event, fusion_light_handle);
            }
        } else if (event.sensorType == kTypeRearRgbSensor) {
            if (cct_active && fusion_cct_handle >= 0) {
                const auto fused = cct_fuser_.onRearSample(event.timestamp, event.u.data[9],
                                                           event.u.data[0]);
                if (fused.has_value()) {
                    // Append into output so ordering relative to flush_complete is
                    // preserved and the incoming wakelock covers the fused event.
                    output.push_back(makeFusionCctEvent(fusion_cct_handle, *fused));
                }
            }
        }
    }

    if (!output.empty()) {
        hal_proxy_callback_->postEvents(output, std::move(wakelock));
    }
}

void SensorsSubHal::emitFusionEvent(Event event) {
    if (!fusion_light_enabled_.load() || hal_proxy_callback_ == nullptr) {
        return;
    }
    std::vector<Event> events;
    events.push_back(std::move(event));
    hal_proxy_callback_->postEvents(events, hal_proxy_callback_->createScopedWakelock(false));
}

void SensorsSubHal::emitFrontCctSample(const FusionLightProcessor::FrontCctSample& sample) {
    if (!fusion_cct_enabled_.load() || fusion_cct_handle_.load() < 0) {
        return;
    }
    const auto fused =
            cct_fuser_.onFrontSample(sample.timestamp_ns, sample.lux, sample.cct, sample.cct_valid);
    if (fused.has_value()) {
        emitFusionCctEvent(*fused);
    }
}

Event SensorsSubHal::makeFusionCctEvent(int32_t handle,
                                        const DualCctFuser::FusedCctOutput& fused) const {
    Event event{};
    event.timestamp = fused.timestamp_ns;
    event.sensorHandle = handle;
    event.sensorType = kTypeFusionCctSensor;
    event.u.data[0] = fused.fused_cct;
    event.u.data[1] = fused.front_cct;
    event.u.data[2] = fused.rear_cct;
    event.u.data[3] = static_cast<float>(fused.source);
    event.u.data[4] = fused.front_avg_lux;
    event.u.data[5] = fused.rear_avg_lux;
    return event;
}

void SensorsSubHal::emitFusionCctEvent(const DualCctFuser::FusedCctOutput& fused) {
    const int32_t handle = fusion_cct_handle_.load();
    if (!fusion_cct_enabled_.load() || handle < 0 || hal_proxy_callback_ == nullptr) {
        return;
    }
    std::vector<Event> events;
    events.push_back(makeFusionCctEvent(handle, fused));
    hal_proxy_callback_->postEvents(events, hal_proxy_callback_->createScopedWakelock(false));
}

ScopedWakelock SensorsSubHal::createScopedWakelock(bool lock) {
    return hal_proxy_callback_->createScopedWakelock(lock);
}

}  // namespace fusionlight
}  // namespace implementation
}  // namespace subhal
}  // namespace V2_1
}  // namespace sensors
}  // namespace hardware
}  // namespace android

ISensorsSubHal* sensorsHalGetSubHal_2_1(uint32_t* version) {
    static ::android::hardware::sensors::V2_1::subhal::implementation::fusionlight::SensorsSubHal
            sub_hal;
    *version = SUB_HAL_2_1_VERSION;
    return &sub_hal;
}
