/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#include "FusionLightProcessor.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include <android-base/logging.h>
#include <android-base/properties.h>

namespace android {
namespace hardware {
namespace sensors {
namespace V2_1 {
namespace subhal {
namespace implementation {
namespace fusionlight {

using namespace std::chrono_literals;

namespace {

constexpr size_t kMaxScreenSamples = 5;
constexpr int64_t kSampleGracePeriods = 2;
constexpr int64_t kCaptureStallPeriods = 8;

struct PendingEvent {
    Event event;
    Channels raw_channels = Channels::Zero();
    int32_t brightness = 0;
    bool dc_mode = false;
    std::optional<FusionLightProcessor::FrontCctSample> cct_sample;
};

struct LuxCctResult {
    double lux = 0.0;
    std::optional<double> cct;
};

struct DeliveryItem {
    Event event;
    std::optional<FusionLightProcessor::FrontCctSample> cct_sample;
};

int FindRange(const std::vector<ValueRange>& ranges, double value) {
    for (int level = 0; level < ranges.size(); ++level) {
        if (value >= ranges[level].min && value < ranges[level].max) {
            return level;
        }
    }
    // Some profile tables use adjacent inclusive integer ranges (for example,
    // 1..419 followed by 420..728). Recover their upper endpoint only when no
    // half-open range matched.
    for (int level = 0; level < ranges.size(); ++level) {
        if (value >= ranges[level].min && value <= ranges[level].max) {
            return level;
        }
    }
    return -1;
}

// The view model matches brightness above each lower bound, except for the
// first IR brightness range. Unmatched brightness falls back to the first range.
int FindViewRange(const std::vector<ValueRange>& ranges, double value, bool include_first_min) {
    for (int level = 0; level < ranges.size(); ++level) {
        const bool above_min = value > ranges[level].min ||
                               (include_first_min && level == 0 && value == ranges[level].min);
        if (above_min && value <= ranges[level].max) {
            return level;
        }
    }
    return 0;
}

// FusionLightBrightnesses lists the upper brightness of the default, medium and
// low brightness segments.
int FindViewSegment(const FusionConfig& config, int32_t brightness) {
    if (config.segments.size() != kIrBandCount) {
        return 0;
    }
    if (brightness <= config.segment_brightness[2]) {
        return 2;
    }
    return brightness <= config.segment_brightness[1] ? 1 : 0;
}

// V2.1 selects the first IR brightness range whose upper bound covers the
// brightness, ignoring lower bounds. Unmatched brightness falls back to the
// first range.
int FindUpperRange(const std::vector<ValueRange>& ranges, double value) {
    for (int level = 0; level < ranges.size(); ++level) {
        if (value <= ranges[level].max) {
            return level;
        }
    }
    return 0;
}

// Stock compares IR ratios and lux in fixed point with 1e-7 resolution.
int64_t ToFixedPoint(double value) {
    constexpr double kLimit = 9.2e18;
    return static_cast<int64_t>(std::clamp(value * 1e7, -kLimit, kLimit));
}

// The LIR band has no lower bound and the super HIR band no upper bound. Ratios
// outside every band fall back to LIR.
int FindIrBand(const std::vector<ValueRange>& thresholds, double ratio) {
    const int64_t value = ToFixedPoint(ratio);
    if (value <= ToFixedPoint(thresholds[0].max)) {
        return 0;
    }
    if (value > ToFixedPoint(thresholds[1].min) && value <= ToFixedPoint(thresholds[1].max)) {
        return 1;
    }
    return value > ToFixedPoint(thresholds[2].min) ? 2 : 0;
}

int FindChannelPolicy(const FusionConfig& config, const Channels& channels) {
    if (!config.channel_count_policy_supported) {
        return -1;
    }
    for (int level = 0; level < config.channel_thresholds.size(); ++level) {
        bool matches = true;
        for (int channel = 0; channel < kChannelCount; ++channel) {
            const int max = config.channel_thresholds[level][channel];
            matches &= max == -1 || channels[channel] < max;
        }
        if (matches) {
            return level;
        }
    }
    return -1;
}

int FindCZeroLevel(const FusionConfig& config, double clear) {
    int level = 0;
    for (int candidate = 0; candidate < config.c_zero_thresholds.size(); ++candidate) {
        if (clear >= config.c_zero_thresholds[candidate]) {
            level = candidate;
        }
    }
    return level;
}

bool HasAbsoluteIrRatio(int32_t sensor_module_id) {
    constexpr int32_t kModules[] = {4, 5, 6, 8, 11};
    return std::find(std::begin(kModules), std::end(kModules), sensor_module_id) !=
           std::end(kModules);
}

double IrRatio(const FusionConfig& config, const Channels& channels) {
    const bool has_clear = ToFixedPoint(channels[3]) > 0;
    if (config.ir_ratio_formula == 2) {
        if (!has_clear) {
            return 1.0;
        }
        return std::max(1.0 - (channels[0] * 0.4379 + channels[1] * 0.243 + channels[2] * 0.2435) /
                                        channels[3],
                        0.0);
    }
    if (!has_clear) {
        return 0.0;
    }
    double ratio = (channels[0] + channels[1] + channels[2] - channels[3]) / channels[3] * 0.5;
    // Stock folds negative ratios back for these sensor modules.
    if (HasAbsoluteIrRatio(config.sensor_module_id)) {
        ratio = std::abs(ratio);
    }
    return std::max(ratio, 0.0);
}

// Black-frame profiles, and V2.1 profiles without a leakage model, report lux
// from the raw channels without screen captures.
bool UsesScreenCapture(const FusionConfig& config) {
    return !config.black_frame_supported &&
           (!config.screenshot_v2_1_supported || !config.leakage.empty());
}

double EvaluatePolynomial(const Polynomial& polynomial, double x) {
    return ((polynomial[0] * x + polynomial[1]) * x + polynomial[2]) * x + polynomial[3];
}

std::optional<double> CalculateLux(const FusionConfig& config, const Channels& channels,
                                   int32_t brightness, bool screen_off) {
    const int band = FindIrBand(config.ir_thresholds, IrRatio(config, channels));

    const std::vector<Channels>* table;
    int level;
    if (screen_off) {
        if (!config.screen_off_lux_supported) {
            return std::nullopt;
        }
        table = &config.screen_off_coefficients[band];
        level = FindCZeroLevel(config, channels[3]);
    } else {
        level = FindChannelPolicy(config, channels);
        if (level >= 0) {
            table = &config.channel_count_coefficients[band];
        } else if (config.screenshot_v2_1_supported) {
            table = &config.lux_coefficients[band];
            level = FindUpperRange(config.ir_brightness, brightness);
        } else {
            const auto& segment = config.segments[FindViewSegment(config, brightness)];
            table = &segment.lux_coefficients[band];
            level = FindViewRange(segment.ir_brightness, brightness, true);
        }
    }

    if (level < 0 || level >= table->size()) {
        return std::nullopt;
    }
    double lux = channels.dot((*table)[level]);
    if (!std::isfinite(lux)) {
        return std::nullopt;
    }
    if (ToFixedPoint(lux) < ToFixedPoint(config.low_light_accuracy)) {
        lux = 0.0;
    }
    return std::max(lux, 0.0);
}

// Ported from stock PJE110_16.0.5.1301(CN01) libsensorserviceextimpl.so:
// OplusFusionLightNextGen::calculate_cct / calculate_cct_V2_1 (McCamy formula).
std::optional<double> CalculateCct(const FusionConfig& config, const Channels& compensated,
                                   double ir_ratio, int32_t brightness, int coeff_level,
                                   int segment_index) {
    if (!config.cct_supported || config.ir_thresholds.size() < 2) {
        return std::nullopt;
    }

    const std::vector<CctMatrix>* table = nullptr;
    if (config.screenshot_v2_1_supported) {
        if (ToFixedPoint(ir_ratio) < ToFixedPoint(config.ir_thresholds[0].max)) {
            table = &config.cct_coefficients_v2_1[0];
        } else if (ToFixedPoint(ir_ratio) >= ToFixedPoint(config.ir_thresholds[1].max) &&
                   !config.cct_coefficients_v2_1[2].empty()) {
            table = &config.cct_coefficients_v2_1[2];
        } else {
            table = &config.cct_coefficients_v2_1[1];
        }
    } else {
        if (segment_index < 0 || segment_index >= static_cast<int>(config.segments.size())) {
            return std::nullopt;
        }
        const auto& segment = config.segments[segment_index];
        int band = 0;
        if (brightness == 0 && config.ir_thresholds[0].min >= 0.0) {
            band = 0;
        } else if (ToFixedPoint(ir_ratio) <= ToFixedPoint(config.ir_thresholds[0].max)) {
            band = 0;
        } else if (ToFixedPoint(ir_ratio) > ToFixedPoint(config.ir_thresholds[1].min)) {
            band = 1;
        }
        table = &segment.cct_coefficients[band];
    }

    if (table == nullptr || table->empty()) {
        return std::nullopt;
    }
    const int level =
            (coeff_level >= 0 && coeff_level < static_cast<int>(table->size())) ? coeff_level : 0;
    const Eigen::Vector3d xyz = (*table)[level] * compensated;
    const double sum = xyz[0] + xyz[1] + xyz[2];
    if (!std::isfinite(sum) || ToFixedPoint(sum) <= 0) {
        return std::nullopt;
    }
    const double x = xyz[0] / sum;
    const double y = xyz[1] / sum;
    const double denom = y - 0.1858;
    if (!std::isfinite(x) || !std::isfinite(y) || ToFixedPoint(denom) == 0) {
        return std::nullopt;
    }
    const double n = (x - 0.3320) / denom;
    if (!std::isfinite(n)) {
        return std::nullopt;
    }
    const double cct = -449.0 * n * n * n + 3525.0 * n * n - 6823.3 * n + 5520.33;
    if (!std::isfinite(cct) || cct < 1000.0 || cct > 20000.0) {
        return std::nullopt;
    }
    return cct;
}

// Ported from stock PJE110_16.0.5.1301(CN01) libsensorserviceextimpl.so:
// OplusFusionLightNextGen::checkWhetherPureColor (returns true when CCT update is reliable).
bool CheckPureColorReliability(const FusionConfig& config, double lux, double max_leak_ratio,
                               double leak_ratio, int32_t r, int32_t g, int32_t b) {
    if (!std::isfinite(lux) || !std::isfinite(max_leak_ratio) || !std::isfinite(leak_ratio)) {
        return false;
    }

    int seg_index = -1;
    double max_leak_threshold = config.cct_max_leak_ratio_threshold;
    double leak_threshold = config.cct_leak_ratio_threshold;
    if (!config.cct_segment_ranges.empty()) {
        seg_index = 0;
        const int64_t lux_fp = ToFixedPoint(lux);
        for (int i = 0; i < static_cast<int>(config.cct_segment_ranges.size()); ++i) {
            const auto& range = config.cct_segment_ranges[i];
            if (lux_fp >= ToFixedPoint(range.lux_min) && lux_fp <= ToFixedPoint(range.lux_max)) {
                seg_index = i;
            }
        }
        max_leak_threshold = config.cct_segment_ranges[seg_index].max_leak_ratio_threshold;
        leak_threshold = config.cct_segment_ranges[seg_index].leak_ratio_threshold;
    }

    if (ToFixedPoint(max_leak_ratio) < ToFixedPoint(max_leak_threshold) ||
        ToFixedPoint(leak_ratio) <= ToFixedPoint(leak_threshold)) {
        return true;
    }

    const std::vector<CctPureColorRule>* rules = nullptr;
    if (seg_index >= 0 &&
        seg_index < static_cast<int>(config.cct_segment_pure_color_rules.size()) &&
        !config.cct_segment_pure_color_rules[seg_index].empty()) {
        rules = &config.cct_segment_pure_color_rules[seg_index];
    } else if (!config.cct_pure_color_rules.empty()) {
        rules = &config.cct_pure_color_rules;
    }
    if (rules == nullptr) {
        return false;
    }

    const auto valid_rule = [&](size_t id) -> const CctPureColorRule* {
        if (id >= rules->size() || (*rules)[id].id < 0) {
            return nullptr;
        }
        return &(*rules)[id];
    };
    const auto in_range = [](double value, double lo, double hi) {
        return value > lo && value < hi;
    };

    const int32_t diff_rg = std::abs(r - g);
    const int32_t diff_rb = std::abs(r - b);
    const int32_t diff_gb = std::abs(g - b);

    // 0: GREY_SCREEN
    if (const auto* rule = valid_rule(0)) {
        if (rule->grey_scale_delta_threshold > diff_rg &&
            rule->grey_scale_delta_threshold > diff_rb &&
            rule->grey_scale_delta_threshold > diff_gb &&
            in_range(leak_ratio, rule->leak_ratio_min, rule->leak_ratio_max)) {
            return true;
        }
    }
    // 1: RED_SCREEN
    if (const auto* rule = valid_rule(1)) {
        const int32_t denom = std::min(g, b);
        if (denom > 0 && rule->color_scale_max > r && rule->grey_scale_delta_threshold > diff_gb &&
            in_range(static_cast<double>(r) / denom, rule->color_scale_ratio_min,
                     rule->color_scale_ratio_max) &&
            in_range(leak_ratio, rule->leak_ratio_min, rule->leak_ratio_max)) {
            return true;
        }
    }
    // 2: GREEN_SCREEN
    if (const auto* rule = valid_rule(2)) {
        const int32_t denom = std::min(r, b);
        if (denom > 0 && rule->color_scale_max > g && rule->grey_scale_delta_threshold > diff_rb &&
            in_range(static_cast<double>(g) / denom, rule->color_scale_ratio_min,
                     rule->color_scale_ratio_max) &&
            in_range(leak_ratio, rule->leak_ratio_min, rule->leak_ratio_max)) {
            return true;
        }
    }
    // 3: BLUE_SCREEN
    if (const auto* rule = valid_rule(3)) {
        const int32_t denom = std::min(r, g);
        if (denom > 0 && rule->color_scale_max > b && rule->grey_scale_delta_threshold > diff_rg &&
            in_range(static_cast<double>(b) / denom, rule->color_scale_ratio_min,
                     rule->color_scale_ratio_max) &&
            in_range(leak_ratio, rule->leak_ratio_min, rule->leak_ratio_max)) {
            return true;
        }
    }
    // 4: YELLOW_SCREEN
    if (const auto* rule = valid_rule(4)) {
        if (b > 0 && rule->grey_scale_delta_threshold > diff_rg &&
            in_range(static_cast<double>(std::min(r, g)) / b, rule->color_scale_ratio_min,
                     rule->color_scale_ratio_max) &&
            in_range(leak_ratio, rule->leak_ratio_min, rule->leak_ratio_max)) {
            return true;
        }
    }
    // 5: PURPLE_SCREEN
    if (const auto* rule = valid_rule(5)) {
        if (g > 0 && rule->grey_scale_delta_threshold > diff_rb &&
            in_range(static_cast<double>(std::min(r, b)) / g, rule->color_scale_ratio_min,
                     rule->color_scale_ratio_max) &&
            in_range(leak_ratio, rule->leak_ratio_min, rule->leak_ratio_max)) {
            return true;
        }
    }
    // 6: CYAN_SCREEN
    if (const auto* rule = valid_rule(6)) {
        if (r > 0 && rule->grey_scale_delta_threshold > diff_gb &&
            in_range(static_cast<double>(std::max(g, b)) / r, rule->color_scale_ratio_min,
                     rule->color_scale_ratio_max) &&
            in_range(leak_ratio, rule->leak_ratio_min, rule->leak_ratio_max)) {
            return true;
        }
    }
    // 8: LOW_COLOR_SCALE (thresholds stored in color_scale_max / grey_scale_delta / ratio_min)
    if (const auto* rule = valid_rule(8)) {
        if (rule->color_scale_max > r && rule->grey_scale_delta_threshold > g &&
            rule->color_scale_ratio_min > b &&
            in_range(leak_ratio, rule->leak_ratio_min, rule->leak_ratio_max)) {
            return true;
        }
    }
    return false;
}

std::optional<double> EvaluateFrontCct(const FusionConfig& config, const Channels& compensated,
                                       const Channels& raw_channels,
                                       const Channels& max_white_channels, double lux,
                                       int32_t brightness, int coeff_level, int segment_index,
                                       const CwbSample& sample) {
    if (!config.cct_supported || !std::isfinite(lux) || lux < config.cct_low_lux_limit) {
        return std::nullopt;
    }
    const double ir_ratio = IrRatio(config, compensated);
    if (lux > config.cct_high_lux_limit) {
        return CalculateCct(config, compensated, ir_ratio, brightness, coeff_level, segment_index);
    }
    if (lux <= 0.0) {
        return std::nullopt;
    }
    const auto raw_lux = CalculateLux(config, raw_channels, brightness, false);
    const auto max_comp_lux = CalculateLux(config, max_white_channels, brightness, false);
    if (!raw_lux.has_value() || !max_comp_lux.has_value()) {
        return std::nullopt;
    }
    const double leak_ratio = (*raw_lux - lux) / lux;
    const double max_leak_ratio = *max_comp_lux / lux;
    if (!CheckPureColorReliability(config, lux, max_leak_ratio, leak_ratio, sample.r, sample.g,
                                   sample.b)) {
        return std::nullopt;
    }
    return CalculateCct(config, compensated, ir_ratio, brightness, coeff_level, segment_index);
}

LeakageModel LeakageTerms(double linearity, double r, double g, double b) {
    const double l2 = linearity * linearity;
    const double r2 = r * r;
    const double g2 = g * g;
    const double b2 = b * b;
    LeakageModel terms;
    terms << 1.0, linearity, r, g, b, l2, linearity * r, linearity * g, linearity * b, r2, r * g,
            r * b, g2, g * b, b2, l2 * linearity, l2 * r, l2 * g, l2 * b, linearity * r2,
            linearity * r * g, linearity * r * b, linearity * g2, linearity * g * b, linearity * b2,
            r2 * r, r2 * g, r2 * b, r * g2, r * g * b, r * b2, g2 * g, g2 * b, g * b2, b2 * b;
    return terms;
}

RatioModel RatioTerms(double r, double g, double b) {
    const double r2 = r * r;
    const double g2 = g * g;
    const double b2 = b * b;
    RatioModel terms;
    terms << 1.0, r, g, b, r2, r * g, r * b, g2, g * b, b2, r2 * r, r2 * g, r2 * b, r * g2,
            r * g * b, r * b2, g2 * g, g2 * b, g * b2, b2 * b;
    return terms;
}

std::optional<LuxCctResult> CalculateCorrectedLux(const FusionConfig& config,
                                                 const std::vector<Channels>& calibration,
                                                 const PendingEvent& pending_event,
                                                 const CwbSample& sample) {
    const Channels& raw_channels = pending_event.raw_channels;
    const int32_t brightness = pending_event.brightness;
    const int level = FindRange(config.linearity_brightness, brightness);
    if (level < 0 || level >= calibration.size()) {
        LOG(WARNING) << "FusionLight calibration invalid level ts_ns="
                     << pending_event.event.timestamp << " brightness=" << brightness
                     << " level=" << level;
        return std::nullopt;
    }

    const auto ratio_basis = RatioTerms(sample.r, sample.g, sample.b);
    Channels compensated;
    for (int channel = 0; channel < kChannelCount; ++channel) {
        const auto& polynomial = config.linearity[level][channel];
        const double x = brightness;
        const double linearity = EvaluatePolynomial(polynomial, x);
        const auto leakage_basis = LeakageTerms(linearity, sample.r, sample.g, sample.b);
        const double parameter = config.leakage[level][channel].dot(leakage_basis);
        const double ratio = config.leakage_ratio[level][channel].dot(ratio_basis);
        const double leakage = std::max(parameter * ratio * calibration[level][channel], 0.0);
        compensated[channel] = std::max(raw_channels[channel] - leakage, 0.0);
    }
    const auto lux = CalculateLux(config, compensated, brightness, false);
    if (!lux.has_value()) {
        return std::nullopt;
    }
    Channels max_white = Channels::Zero();
    if (level < static_cast<int>(config.leakage_golden.size())) {
        max_white = config.leakage_golden[level].cwiseProduct(calibration[level]);
    }
    const int coeff_level = FindUpperRange(config.ir_brightness, brightness);
    const auto cct = EvaluateFrontCct(config, compensated, raw_channels, max_white, *lux,
                                      brightness, coeff_level, coeff_level, sample);
    return LuxCctResult{*lux, cct};
}

Channels CalculateViewLinearity(const FusionConfig& config, int32_t brightness, bool dc_mode) {
    if (brightness == 0) {
        return Channels::Zero();
    }
    if (dc_mode && !config.fod_linearity_segment_supported) {
        return config.fod_linearity_constant;
    }
    const auto& functions = dc_mode ? config.fod_linearity : config.linearity;
    int level = FindViewRange(config.linearity_brightness, brightness, false);
    if (level >= functions.size()) {
        level = 0;
    }
    Channels linearity;
    for (int channel = 0; channel < kChannelCount; ++channel) {
        linearity[channel] = EvaluatePolynomial(functions[level][channel], brightness);
    }
    return linearity;
}

std::optional<LuxCctResult> CalculateViewLux(const FusionConfig& config,
                                            const std::vector<ViewCalibration>& calibration,
                                            const PendingEvent& pending_event,
                                            const CwbSample& sample) {
    const int32_t brightness = pending_event.brightness;
    const int segment_index = FindViewSegment(config, brightness);
    if (segment_index >= calibration.size()) {
        return std::nullopt;
    }
    const auto& segment = config.segments[segment_index];
    const Eigen::Vector3d screen(sample.r, sample.g, sample.b);
    const Channels linearity = CalculateViewLinearity(config, brightness, pending_event.dc_mode);

    Channels compensated;
    Channels max_white;
    for (int channel = 0; channel < kChannelCount; ++channel) {
        // R, G and B views add their leakage; the white view, driven by the
        // channel's grey level, removes the overlap between them.
        double leakage = 0.0;
        for (int view = 0; view < kChannelCount; ++view) {
            const bool white = view == kChannelCount - 1;
            const double x = white ? segment.grey_scale[channel].dot(screen) : screen[view];
            const double term = EvaluatePolynomial(segment.leakage[channel][view], x) *
                                calibration[segment_index](channel, view);
            leakage += white ? -term : term;
        }
        leakage = std::max(leakage * linearity[channel], 0.0);
        compensated[channel] = std::max(pending_event.raw_channels[channel] - leakage, 0.0);
        max_white[channel] =
                std::max(segment.golden[channel][kChannelCount - 1] * linearity[channel], 0.0);
    }
    const auto lux = CalculateLux(config, compensated, brightness, false);
    if (!lux.has_value()) {
        return std::nullopt;
    }
    const int coeff_level = FindViewRange(segment.ir_brightness, brightness, true);
    const auto cct = EvaluateFrontCct(config, compensated, pending_event.raw_channels, max_white,
                                      *lux, brightness, coeff_level, segment_index, sample);
    return LuxCctResult{*lux, cct};
}

std::optional<CwbSample> SelectScreenSample(std::chrono::nanoseconds event_time,
                                            const std::deque<CwbSample>& samples) {
    for (auto sample = samples.rbegin(); sample != samples.rend(); ++sample) {
        if (sample->frame_end <= event_time) {
            return *sample;
        }
    }
    return std::nullopt;
}

Event MakeFusionLightEvent(const Event& event, int32_t fusion_light_handle, float lux) {
    Event result = event;
    result.sensorHandle = fusion_light_handle;
    result.sensorType = SensorType::LIGHT;
    result.u.scalar = lux;
    return result;
}

}  // namespace

struct FusionLightProcessor::SharedState {
    explicit SharedState(EmitCallback callback) : emit(std::move(callback)) {}

    bool startDispatchLocked() {
        if (dispatching || delivery.empty()) {
            return false;
        }
        dispatching = true;
        return true;
    }

    void enqueueDeliveryLocked(Event event,
                               std::optional<FrontCctSample> cct_sample = std::nullopt) {
        delivery.push_back(DeliveryItem{std::move(event), std::move(cct_sample)});
    }

    void finishWaitingLocked() {
        if (!waiting_for_sample.has_value()) {
            return;
        }
        if (cwb_failed) {
            enqueueDeliveryLocked(std::move(waiting_for_sample->event),
                                  std::move(waiting_for_sample->cct_sample));
        }
        waiting_for_sample.reset();
    }

    void checkCwbStallLocked(std::chrono::nanoseconds event_time) {
        const auto last_capture =
                screen_samples.empty() ? minimum_frame_start : screen_samples.back().frame_end;
        if (!cwb_failed && last_capture > 0ns && event_time > last_capture &&
            event_time - last_capture > config.cwb.screenshot_period * kCaptureStallPeriods) {
            LOG(WARNING) << "FusionLight CWB stalled since_ns=" << last_capture.count()
                         << " event_ns=" << event_time.count();
            cwb_failed = true;
            finishWaitingLocked();
        }
    }

    void calibrateWithSampleLocked(PendingEvent& pending_event, const CwbSample& sample) {
        const auto result =
                config.screenshot_v2_1_supported
                        ? CalculateCorrectedLux(config, calibration, pending_event, sample)
                        : CalculateViewLux(config, view_calibration, pending_event, sample);
        if (result.has_value()) {
            pending_event.event.u.scalar = result->lux;
            pending_event.cct_sample = FrontCctSample{
                    .timestamp_ns = pending_event.event.timestamp,
                    .lux = static_cast<float>(result->lux),
                    .cct = result->cct.has_value() ? static_cast<float>(*result->cct) : -1.0f,
                    .cct_valid = result->cct.has_value(),
            };
        } else {
            LOG(WARNING) << "FusionLight RAW ts_ns=" << pending_event.event.timestamp
                         << " brightness=" << pending_event.brightness
                         << " reason=invalid_calibration lux=" << pending_event.event.u.scalar;
            pending_event.cct_sample.reset();
        }
    }

    bool updateCalibrationLocked(PendingEvent& pending_event) {
        const auto event_time = std::chrono::nanoseconds(pending_event.event.timestamp);
        const auto sample = SelectScreenSample(event_time, screen_samples);
        if (!sample.has_value()) {
            return false;
        }
        const auto age = event_time - sample->frame_end;
        if (cwb_failed && age > config.cwb.screenshot_period * kSampleGracePeriods) {
            return false;
        }
        calibrateWithSampleLocked(pending_event, *sample);
        return true;
    }

    void finishWaitingWithSampleLocked() {
        if (!waiting_for_sample.has_value() || screen_samples.empty()) {
            return;
        }
        if (updateCalibrationLocked(*waiting_for_sample)) {
            enqueueDeliveryLocked(std::move(waiting_for_sample->event),
                                  std::move(waiting_for_sample->cct_sample));
            waiting_for_sample.reset();
            return;
        }
        const auto& sample = screen_samples.back();
        const auto event_time = std::chrono::nanoseconds(waiting_for_sample->event.timestamp);
        // A pending event may use a later capture only within two sample periods.
        if (sample.frame_end >= event_time &&
            sample.frame_end - event_time <= config.cwb.screenshot_period * kSampleGracePeriods) {
            calibrateWithSampleLocked(*waiting_for_sample, sample);
            enqueueDeliveryLocked(std::move(waiting_for_sample->event),
                                  std::move(waiting_for_sample->cct_sample));
            waiting_for_sample.reset();
            return;
        }
        finishWaitingLocked();
    }

    void dispatch() {
        for (;;) {
            DeliveryItem item;
            EmitCallback callback;
            CctCallback cct_cb;
            {
                std::lock_guard lock(mutex);
                if (delivery.empty()) {
                    dispatching = false;
                    return;
                }
                item = std::move(delivery.front());
                delivery.pop_front();
                callback = emit;
                cct_cb = cct_callback;
            }
            if (callback) {
                callback(std::move(item.event));
            }
            if (cct_cb && item.cct_sample.has_value()) {
                cct_cb(*item.cct_sample);
            }
        }
    }

    std::mutex mutex;
    EmitCallback emit;
    CctCallback cct_callback;
    FusionConfig config;
    std::vector<Channels> calibration;
    std::vector<ViewCalibration> view_calibration;
    std::optional<PendingEvent> waiting_for_sample;
    std::deque<DeliveryItem> delivery;
    std::deque<CwbSample> screen_samples;
    std::chrono::nanoseconds minimum_frame_start{0};
    int32_t brightness = -1;
    bool active = false;
    bool available = false;
    bool cwb_failed = false;
    bool dispatching = false;
};

bool FusionLightProcessor::initialize(const std::string& sensor_name) {
    std::lock_guard lifecycle_lock(lifecycle_mutex_);
    profile_sensor_name_ = sensor_name;
    return initializeLocked();
}

bool FusionLightProcessor::initializeLocked() {
    if (state_->available) {
        return true;
    }

    if (!android::base::GetBoolProperty("ro.vendor.oplus.sensor.high_pwm_rgb", false)) {
        LOG(INFO) << "High-PWM RGB property is disabled; FusionLight will pass raw lux";
        return false;
    }

    auto config = profile_sensor_name_.empty() ? std::optional<FusionConfig>{}
                                               : LoadConfig(profile_sensor_name_);
    if (!config.has_value() || !config->cwb_supported || !config->fusion_rgb_supported) {
        LOG(WARNING) << "FusionLight is disabled or unavailable; passing raw lux";
        return false;
    }

    std::vector<Channels> calibration;
    std::vector<ViewCalibration> view_calibration;
    if (!UsesScreenCapture(*config)) {
        LOG(INFO) << "FusionLight profile does not use screen captures";
    } else if (config->screenshot_v2_1_supported) {
        calibration = LoadCalibration(*config);
    } else {
        view_calibration = LoadViewCalibration(*config);
    }
    sampler_.setConfig(config->cwb);
    {
        std::lock_guard lock(state_->mutex);
        state_->config = std::move(*config);
        state_->calibration = std::move(calibration);
        state_->view_calibration = std::move(view_calibration);
        state_->available = true;
    }
    return true;
}

void FusionLightProcessor::setEnabled(bool enabled) {
    std::lock_guard lifecycle_lock(lifecycle_mutex_);
    if (enabled) {
        initializeLocked();
        {
            std::lock_guard lock(state_->mutex);
            state_->active = true;
            state_->screen_samples.clear();
            state_->waiting_for_sample.reset();
            state_->delivery.clear();
            state_->minimum_frame_start = 0ns;
            state_->brightness = -1;
            state_->cwb_failed = false;
        }
        return;
    }

    {
        std::lock_guard lock(state_->mutex);
        state_->active = false;
    }
    sampler_.stop();
    {
        std::lock_guard lock(state_->mutex);
        state_->screen_samples.clear();
        state_->waiting_for_sample.reset();
        state_->delivery.clear();
        state_->minimum_frame_start = 0ns;
        state_->brightness = -1;
        state_->cwb_failed = false;
    }
}

void FusionLightProcessor::setCctCallback(CctCallback cct_callback) {
    std::lock_guard lock(state_->mutex);
    state_->cct_callback = std::move(cct_callback);
}

bool FusionLightProcessor::hasCctSupport() const {
    std::lock_guard lock(state_->mutex);
    return state_->available && state_->config.cct_supported;
}

void FusionLightProcessor::enqueueReady(Event event, std::optional<FrontCctSample> cct_sample) {
    bool should_dispatch = false;
    {
        std::lock_guard lock(state_->mutex);
        if (!state_->active) {
            return;
        }
        state_->finishWaitingLocked();
        state_->enqueueDeliveryLocked(std::move(event), std::move(cct_sample));
        should_dispatch = state_->startDispatchLocked();
    }
    if (should_dispatch) {
        state_->dispatch();
    }
}

void FusionLightProcessor::processScreenOff(Event event, const Channels& raw_channels,
                                            int32_t brightness) {
    bool should_dispatch = false;
    {
        std::lock_guard lifecycle_lock(lifecycle_mutex_);
        sampler_.stop();
        {
            std::lock_guard lock(state_->mutex);
            if (!state_->active) {
                return;
            }
            const auto lux = CalculateLux(state_->config, raw_channels, brightness, true);
            if (lux.has_value()) {
                event.u.scalar = *lux;
            }
            std::optional<FrontCctSample> cct_sample;
            if (state_->config.cct_supported && lux.has_value() &&
                *lux >= state_->config.cct_low_lux_limit) {
                const double ir_ratio = IrRatio(state_->config, raw_channels);
                const auto cct =
                        CalculateCct(state_->config, raw_channels, ir_ratio, brightness, 0, 0);
                cct_sample = FrontCctSample{
                        .timestamp_ns = event.timestamp,
                        .lux = static_cast<float>(*lux),
                        .cct = cct.has_value() ? static_cast<float>(*cct) : -1.0f,
                        .cct_valid = cct.has_value(),
                };
            }
            state_->waiting_for_sample.reset();
            state_->enqueueDeliveryLocked(std::move(event), std::move(cct_sample));
            should_dispatch = state_->startDispatchLocked();
            state_->screen_samples.clear();
            state_->minimum_frame_start = 0ns;
            state_->brightness = brightness;
            state_->cwb_failed = false;
        }
    }
    if (should_dispatch) {
        state_->dispatch();
    }
}

void FusionLightProcessor::process(const Event& event, int32_t fusion_light_handle) {
    const auto event_time = std::chrono::nanoseconds(event.timestamp);
    Event fusion_light_event = MakeFusionLightEvent(event, fusion_light_handle, event.u.data[0]);

    Channels raw_channels;
    for (int channel = 0; channel < kChannelCount; ++channel) {
        raw_channels[channel] = event.u.data[channel + 4];
        if (!std::isfinite(raw_channels[channel])) {
            enqueueReady(std::move(fusion_light_event));
            return;
        }
    }
    const double raw_brightness = event.u.data[3];
    if (!std::isfinite(raw_brightness)) {
        enqueueReady(std::move(fusion_light_event));
        return;
    }
    int32_t brightness = static_cast<int32_t>(
            std::clamp(raw_brightness, 0.0,
                       static_cast<double>(std::numeric_limits<int32_t>::max())));
    // Stock treats brightness below 2 as screen off.
    if (brightness < 2) {
        brightness = 0;
    }
    // Bit 1 of the event flags reports DC dimming.
    const double raw_flags = event.u.data[2];
    const bool dc_mode =
            std::isfinite(raw_flags) &&
            (static_cast<uint32_t>(std::clamp(raw_flags, 0.0, 65535.0)) & 0x2u) != 0u;

    bool available;
    bool screen_capture = false;
    {
        std::lock_guard lock(state_->mutex);
        if (!state_->active) {
            return;
        }
        available = state_->available;
        if (available && brightness > 0) {
            screen_capture = UsesScreenCapture(state_->config);
            const auto lux =
                    screen_capture ? std::nullopt
                                   : CalculateLux(state_->config, raw_channels, brightness, false);
            if (lux.has_value()) {
                fusion_light_event.u.scalar = *lux;
            }
        }
    }
    if (!available || (brightness > 0 && !screen_capture)) {
        enqueueReady(std::move(fusion_light_event));
        return;
    }
    if (brightness <= 0) {
        processScreenOff(std::move(fusion_light_event), raw_channels, brightness);
        return;
    }

    bool brightness_changed;
    bool start_sampler;
    {
        std::lock_guard lifecycle_lock(lifecycle_mutex_);
        {
            std::lock_guard lock(state_->mutex);
            if (!state_->active) {
                return;
            }
            brightness_changed = brightness != state_->brightness;
            start_sampler = state_->brightness <= 0;
            if (start_sampler) {
                state_->minimum_frame_start = event_time;
                state_->cwb_failed = false;
            }
            state_->checkCwbStallLocked(event_time);
            if (brightness_changed) {
                state_->finishWaitingLocked();
                state_->brightness = brightness;
            }
        }
        if (start_sampler) {
            sampler_.start();
        }
        if (brightness_changed) {
            sampler_.requestSample();
        }
    }

    bool should_dispatch = false;
    {
        std::lock_guard lock(state_->mutex);
        if (!state_->active) {
            return;
        }
        state_->finishWaitingLocked();
        PendingEvent pending_event{std::move(fusion_light_event), raw_channels, brightness,
                                   dc_mode, std::nullopt};
        if (state_->updateCalibrationLocked(pending_event)) {
            state_->enqueueDeliveryLocked(std::move(pending_event.event),
                                          std::move(pending_event.cct_sample));
        } else if (state_->cwb_failed) {
            state_->enqueueDeliveryLocked(std::move(pending_event.event),
                                          std::move(pending_event.cct_sample));
        } else {
            state_->waiting_for_sample = std::move(pending_event);
        }
        should_dispatch = state_->startDispatchLocked();
    }
    if (should_dispatch) {
        state_->dispatch();
    }
}

void FusionLightProcessor::completeFlush(Event event) {
    bool should_dispatch = false;
    {
        std::lock_guard lock(state_->mutex);
        state_->finishWaitingLocked();
        state_->enqueueDeliveryLocked(std::move(event));
        should_dispatch = state_->startDispatchLocked();
    }
    if (should_dispatch) {
        state_->dispatch();
    }
}

FusionLightProcessor::FusionLightProcessor(EmitCallback emit_callback)
    : state_(std::make_shared<SharedState>(std::move(emit_callback))),
      sampler_([state = std::weak_ptr<SharedState>(state_)](std::optional<CwbSample> sample) {
          const auto shared_state = state.lock();
          if (shared_state == nullptr) {
              return;
          }

          bool should_dispatch = false;
          {
              std::lock_guard lock(shared_state->mutex);
              if (!shared_state->active) {
                  return;
              }
              if (!sample.has_value() || sample->frame_start <= 0ns ||
                  sample->frame_end <= sample->frame_start) {
                  shared_state->cwb_failed = true;
                  shared_state->finishWaitingLocked();
              } else if (sample->frame_start >= shared_state->minimum_frame_start) {
                  shared_state->cwb_failed = false;
                  shared_state->screen_samples.push_back(*sample);
                  while (shared_state->screen_samples.size() > kMaxScreenSamples) {
                      shared_state->screen_samples.pop_front();
                  }
                  shared_state->finishWaitingWithSampleLocked();
              }
              should_dispatch = shared_state->startDispatchLocked();
          }
          if (should_dispatch) {
              shared_state->dispatch();
          }
      }) {}

FusionLightProcessor::~FusionLightProcessor() {
    setEnabled(false);
    std::lock_guard lock(state_->mutex);
    state_->emit = nullptr;
    state_->cct_callback = nullptr;
}

}  // namespace fusionlight
}  // namespace implementation
}  // namespace subhal
}  // namespace V2_1
}  // namespace sensors
}  // namespace hardware
}  // namespace android
