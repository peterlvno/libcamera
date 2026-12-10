/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024, Red Hat Inc.
 *
 * Exposure and gain
 */

#include "agc.h"

#include <algorithm>
#include <cmath>
#include <stdint.h>

#include <linux/v4l2-controls.h>

#include <libcamera/base/log.h>

#include "libipa/camera_sensor_helper.h"

#include "control_ids.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(IPASoftExposure)

using namespace std::literals::chrono_literals;

namespace ipa::soft::algorithms {

/*
 * The number of bins to use for the optimal exposure calculations.
 */
static constexpr unsigned int kExposureBinsCount = 5;

/*
 * The exposure is optimal when the mean sample value of the histogram is
 * in the middle of the range.
 */
static constexpr float kExposureOptimal = kExposureBinsCount / 2.0;

/*
 * This implements the hysteresis for the exposure adjustment.
 * It is small enough to have the exposure close to the optimal, and is big
 * enough to prevent the exposure from wobbling around the optimal value.
 */
static constexpr float kExposureSatisfactory = 0.2;

/*
 * Proportional gain for exposure/gain adjustment. Maps the MSV error to a
 * multiplicative correction factor:
 *
 *   factor = 1.0 + kExpProportionalGain * error
 *
 * With kExpProportionalGain = 0.04:
 *   - max error ~2.5 -> factor 1.10 (~10% step, same as before)
 *   - error 1.0      -> factor 1.04 (~4% step)
 *   - error 0.3      -> factor 1.012 (~1.2% step)
 *
 * This replaces the fixed 10% bang-bang step with a proportional correction
 * that converges smoothly and avoids overshooting near the target.
 */
static constexpr float kExpProportionalGain = 0.12;

/*
 * Maximum multiplicative step per frame, to bound the correction when the
 * scene changes dramatically.
 */
static constexpr float kExpMaxStep = 0.35;

Agc::Agc()
{
}

int Agc::init(IPAContext &context, const ValueNode &tuningData)
{
	maxExposureTime_ = tuningData["max-exposure-time"].get<uint32_t>(0);

	auto &cmap = context.ctrlMap;
	cmap[&controls::AeEnable] = ControlInfo(false, true, true);
	cmap[&controls::ExposureTimeMode] =
		ControlInfo({ { ControlValue(controls::ExposureTimeModeAuto),
				ControlValue(controls::ExposureTimeModeManual) } },
			    ControlValue(controls::ExposureTimeModeAuto));
	cmap[&controls::AnalogueGainMode] =
		ControlInfo({ { ControlValue(controls::AnalogueGainModeAuto),
				ControlValue(controls::AnalogueGainModeManual) } },
			    ControlValue(controls::AnalogueGainModeAuto));

	/*
	 * Size ExposureTime and AnalogueGain from the sensor's default mode.
	 * Values are clamped to the configured mode's limits when applied.
	 */
	const ControlInfoMap *sensor = context.sensorControls;
	if (!sensor)
		return 0;

	const auto &timing = context.sensorInfo;
	const auto exposure = sensor->find(V4L2_CID_EXPOSURE);
	if (exposure != sensor->end() && timing.pixelRate && timing.minLineLength) {
		const double lineUs = timing.minLineLength * 1e6 / timing.pixelRate;
		const ControlInfo &info = exposure->second;
		const int32_t minUs = std::max<int32_t>(1, std::lround(std::max(info.min().get<int32_t>(), 1) * lineUs));
		const int32_t hwMaxUs = std::lround(info.max().get<int32_t>() * lineUs);
		const int32_t maxUs = std::max<int32_t>(minUs, std::max<int32_t>(hwMaxUs, maxExposureTime_));
		const int32_t defUs = std::clamp<int32_t>(std::lround(info.def().get<int32_t>() * lineUs),
							  minUs, maxUs);
		cmap[&controls::ExposureTime] = ControlInfo(minUs, maxUs, defUs);
	}

	const auto gain = sensor->find(V4L2_CID_ANALOGUE_GAIN);
	if (gain != sensor->end()) {
		const ControlInfo &info = gain->second;
		const CameraSensorHelper *helper = context.camHelper;
		const int32_t minCode = info.min().get<int32_t>();
		const int32_t maxCode = info.max().get<int32_t>();
		const float minGain = helper ? helper->gain(minCode) : minCode;
		const float maxGain = helper ? helper->gain(maxCode) : maxCode;
		if (maxGain > minGain)
			cmap[&controls::AnalogueGain] =
				ControlInfo(minGain, maxGain, std::clamp(1.0f, minGain, maxGain));
	}

	return 0;
}

int Agc::configure(IPAContext &context, const IPAConfigInfo &configInfo)
{
	auto &agc = context.configuration.agc;
	agc.longExposureMax = agc.exposureMax;

	const auto &timing = configInfo.sensorInfo;
	const auto vblank = configInfo.sensorControls.find(V4L2_CID_VBLANK);
	if (!maxExposureTime_ || vblank == configInfo.sensorControls.end() ||
	    !timing.outputSize.height || !timing.pixelRate || !timing.minLineLength)
		return 0;

	/*
	 * This tuning option requires a driver whose exposure limit tracks
	 * vertical blanking. Derive its exposure margin at the default mode
	 * timing and bound the shutter by both tuning and the hardware limit.
	 */
	const ControlInfo &info = vblank->second;
	const int32_t defaultVblank = info.def().get<int32_t>();
	const int32_t frameHeight = timing.outputSize.height;
	const int32_t margin = frameHeight + defaultVblank - agc.exposureMax;
	if (margin < 0)
		return 0;

	const int32_t hardwareMax = frameHeight + info.max().get<int32_t>() - margin;
	const utils::Duration lineDuration = timing.minLineLength * 1.0s / timing.pixelRate;
	const double tuningMax = maxExposureTime_ / lineDuration.get<std::micro>();
	const int32_t limit = std::min<double>(hardwareMax, tuningMax);
	if (limit > agc.exposureMax) {
		agc.longExposureMax = limit;
		agc.lineDuration = lineDuration;
		agc.defaultVblank = defaultVblank;
		agc.frameHeight = frameHeight;
		agc.exposureMargin = margin;
	}
	return 0;
}

void Agc::queueRequest(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		       [[maybe_unused]] IPAFrameContext &frameContext,
		       const ControlList &controls)
{
	auto &c = context.agcControls;
	const auto &state = context.activeState.agc;
	const auto &agc = context.configuration.agc;

	/* What the sensor runs at now, to hold it when AE stops. */
	std::optional<double> currentUs, currentGain;
	if (state.valid && agc.lineDuration > utils::Duration::zero()) {
		currentUs = state.exposure * agc.lineDuration.get<std::micro>();
		currentGain = state.again;
	}
	auto hold = [](std::optional<double> &value, const std::optional<double> &current) {
		if (current)
			value = current;
	};

	if (const auto ae = controls.get(controls::AeEnable)) {
		if (!*ae) {
			if (c.autoExposure)
				hold(c.exposureTimeUs, currentUs);
			if (c.autoGain)
				hold(c.gain, currentGain);
		}
		c.autoExposure = c.autoGain = *ae;
	}

	if (const auto mode = controls.get(controls::ExposureTimeMode)) {
		const bool automatic = *mode == controls::ExposureTimeModeAuto;
		if (!automatic && c.autoExposure)
			hold(c.exposureTimeUs, currentUs);
		c.autoExposure = automatic;
	}

	if (const auto mode = controls.get(controls::AnalogueGainMode)) {
		const bool automatic = *mode == controls::AnalogueGainModeAuto;
		if (!automatic && c.autoGain)
			hold(c.gain, currentGain);
		c.autoGain = automatic;
	}

	/* Values only take effect in manual mode. */
	if (const auto time = controls.get(controls::ExposureTime))
		c.exposureTimeUs = *time;
	if (const auto gain = controls.get(controls::AnalogueGain))
		c.gain = *gain;
}

/*
 * Pin the manual parts of the exposure. When only one of exposure time and
 * gain is manual, the other one carries the brightness that AE asked for.
 */
void Agc::applyManual(IPAContext &context, IPAFrameContext &frameContext)
{
	const auto &c = context.agcControls;
	if (c.autoExposure && c.autoGain)
		return;

	const auto &agc = context.configuration.agc;
	int32_t &exposure = frameContext.sensor.exposure;
	double &gain = frameContext.sensor.gain;
	const double total = std::max(exposure, 1) * gain;

	if (!c.autoExposure && c.exposureTimeUs && agc.lineDuration > utils::Duration::zero())
		exposure = std::lround(*c.exposureTimeUs / agc.lineDuration.get<std::micro>());
	if (!c.autoGain && c.gain)
		gain = *c.gain;

	exposure = std::clamp(exposure, agc.exposureMin, agc.longExposureMax);
	gain = std::clamp(gain, agc.againMin, agc.againMax);

	if (!c.autoExposure && c.autoGain)
		gain = std::clamp(total / exposure, agc.againMin, agc.againMax);
	else if (c.autoExposure && !c.autoGain)
		exposure = std::clamp<int32_t>(std::lround(total / gain),
					       agc.exposureMin, agc.longExposureMax);

	context.activeState.agc.exposure = exposure;
	context.activeState.agc.again = gain;
	context.activeState.agc.valid = true;
}

bool Agc::updateExposure(IPAContext &context, IPAFrameContext &frameContext, double exposureMSV)
{
	const auto &agc = context.configuration.agc;
	int32_t &exposure = frameContext.sensor.exposure;
	double &again = frameContext.sensor.gain;

	double error = kExposureOptimal - exposureMSV;

	if (std::abs(error) <= kExposureSatisfactory)
		return true;

	/*
	 * Compute a proportional correction factor. The sign of the error
	 * determines the direction: positive error means too dark (increase),
	 * negative means too bright (decrease).
	 */
	float step = std::clamp(static_cast<float>(error) * kExpProportionalGain,
				-kExpMaxStep, kExpMaxStep);
	float factor = 1.0f + step;

	if (factor > 1.0f) {
		/* Keep the normal cadence until both exposure and gain run out. */
		const int32_t limit = again >= agc.againMax ? agc.longExposureMax
							   : agc.exposureMax;
		if (exposure < limit) {
			int32_t next = static_cast<int32_t>(exposure * factor);
			exposure = std::min(std::max(next, exposure + 1), limit);
		} else {
			double next = again * factor;
			if (next - again < context.configuration.agc.againMinStep)
				again += context.configuration.agc.againMinStep;
			else
				again = next;
		}
	} else {
		/* Recover the normal cadence before reducing gain. */
		if (exposure > agc.exposureMax) {
			int32_t next = static_cast<int32_t>(exposure * factor);
			exposure = std::max(std::min(next, exposure - 1), agc.exposureMax);
		} else if (again > agc.again10) {
			double next = again * factor;
			if (again - next < context.configuration.agc.againMinStep)
				again -= context.configuration.agc.againMinStep;
			else
				again = next;
		} else {
			int32_t next = static_cast<int32_t>(exposure * factor);
			exposure = std::min(next, exposure - 1);
		}
	}

	exposure = std::clamp(exposure, agc.exposureMin, agc.longExposureMax);
	again = std::clamp(again, context.configuration.agc.againMin,
			   context.configuration.agc.againMax);

	context.activeState.agc.exposure = exposure;
	context.activeState.agc.again = again;

	LOG(IPASoftExposure, Debug)
		<< "exposureMSV " << exposureMSV
		<< " error " << error << " factor " << factor
		<< " exp " << exposure << " again " << again;
	return false;
}

void Agc::process(IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  const SwIspStats *stats,
		  ControlList &metadata)
{
	utils::Duration exposureTime =
		context.configuration.agc.lineDuration * frameContext.sensor.exposure;
	metadata.set(controls::ExposureTime, exposureTime.get<std::micro>());
	metadata.set(controls::AnalogueGain, frameContext.sensor.gain);

	const auto &c = context.agcControls;
	const bool manual = !c.autoExposure && !c.autoGain;
	const bool converged = !manual && processAuto(context, frameContext, stats);
	applyManual(context, frameContext);

	metadata.set(controls::AeState, manual ? controls::AeStateIdle
				       : converged ? controls::AeStateConverged
						   : controls::AeStateSearching);
}

/* Returns true when the exposure is within the target band. */
bool Agc::processAuto(IPAContext &context, IPAFrameContext &frameContext,
		      const SwIspStats *stats)
{
	if (!context.activeState.agc.valid) {
		/*
		 * Init active-state from sensor values in case updateExposure()
		 * does not run for the first frame.
		 */
		context.activeState.agc.exposure = frameContext.sensor.exposure;
		context.activeState.agc.again = frameContext.sensor.gain;
		context.activeState.agc.valid = true;
	}

	if (!stats->valid) {
		/*
		 * Use the new exposure and gain values calculated the last time
		 * there were valid stats.
		 */
		frameContext.sensor.exposure = context.activeState.agc.exposure;
		frameContext.sensor.gain = context.activeState.agc.again;
		return false;
	}

	/*
	 * Calculate Mean Sample Value (MSV) according to formula from:
	 * https://www.araa.asn.au/acra/acra2007/papers/paper84final.pdf
	 */
	const auto &histogram = stats->yHistogram;
	const unsigned int blackLevelHistIdx =
		context.activeState.blc.level / (256 / SwIspStats::kYHistogramSize);
	const unsigned int histogramSize =
		SwIspStats::kYHistogramSize - blackLevelHistIdx;
	const unsigned int yHistValsPerBin = histogramSize / kExposureBinsCount;
	const unsigned int yHistValsPerBinMod =
		histogramSize / (histogramSize % kExposureBinsCount + 1);
	int exposureBins[kExposureBinsCount] = {};
	unsigned int denom = 0;
	unsigned int num = 0;

	if (yHistValsPerBin == 0) {
		LOG(IPASoftExposure, Debug)
			<< "Not adjusting exposure due to insufficient histogram data";
		return false;
	}

	for (unsigned int i = 0; i < histogramSize; i++) {
		unsigned int idx = (i - (i / yHistValsPerBinMod)) / yHistValsPerBin;
		exposureBins[idx] += histogram[blackLevelHistIdx + i];
	}

	for (unsigned int i = 0; i < kExposureBinsCount; i++) {
		LOG(IPASoftExposure, Debug) << i << ": " << exposureBins[i];
		denom += exposureBins[i];
		num += exposureBins[i] * (i + 1);
	}

	float exposureMSV = (denom == 0 ? 0 : static_cast<float>(num) / denom);
	return updateExposure(context, frameContext, exposureMSV);
}

REGISTER_IPA_ALGORITHM(Agc, "Agc")

} /* namespace ipa::soft::algorithms */

} /* namespace libcamera */
