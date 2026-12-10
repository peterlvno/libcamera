/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024-2026 Red Hat Inc.
 *
 * Auto white balance
 */

#include "awb.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <vector>
#include <stdint.h>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

#include "libipa/colours.h"
#include "simple/ipa_context.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(IPASoftAwb)

namespace ipa::soft::algorithms {

namespace {

constexpr float kMinGain = 0.25f;
constexpr float kMaxGain = 4.0f;

/* Nominal colour temperatures of the AwbMode presets. */
std::optional<float> presetTemperature(controls::AwbModeEnum mode)
{
	switch (mode) {
	case controls::AwbIncandescent:
		return 2700.0f;
	case controls::AwbTungsten:
		return 3200.0f;
	case controls::AwbIndoor:
		return 4000.0f;
	case controls::AwbFluorescent:
		return 4200.0f;
	case controls::AwbDaylight:
		return 5500.0f;
	case controls::AwbCloudy:
		return 7000.0f;
	default:
		return std::nullopt;
	}
}

} /* namespace */

int Awb::init(IPAContext &context, const ValueNode &tuningData)
{
	auto &cmap = context.ctrlMap;
	cmap[&controls::AwbEnable] = ControlInfo(false, true, true);
	cmap[&controls::ColourGains] = ControlInfo(kMinGain, kMaxGain, 1.0f);

	/*
	 * An optional neutral locus, as [kelvin, R/G, B/G] points in ascending
	 * temperature, enables ColourTemperature and the AwbMode presets.
	 */
	for (const auto &point : tuningData["locus"].asList()) {
		const LocusPoint p{ point[0].get<float>(0.0f), point[1].get<float>(0.0f),
				    point[2].get<float>(0.0f) };
		if (p.kelvin < 1000.0f || p.rg <= 0.0f || p.bg <= 0.0f ||
		    (!locus_.empty() && p.kelvin <= locus_.back().kelvin)) {
			LOG(IPASoftAwb, Warning) << "Invalid AWB locus, ignoring it";
			locus_.clear();
			break;
		}
		locus_.push_back(p);
	}
	const auto &tiled = tuningData["tiled"];
	if (!tiled.isDictionary()) {
		advertiseLocus(cmap);
		return 0;
	}

	const auto &daylight = tiled["daylight"];
	const auto &tungsten = tiled["tungsten"];
	std::array<float, 4> range{ daylight[0].get<float>(0.0f),
				   daylight[1].get<float>(0.0f),
				   tungsten[0].get<float>(0.0f),
				   tungsten[1].get<float>(0.0f) };
	if (std::any_of(range.begin(), range.end(), [](float value) {
		    return !(value >= 0.25f && value <= 4.0f);
	    }) || (range[0] == range[2] && range[1] == range[3])) {
		LOG(IPASoftAwb, Warning) << "Invalid tiled AWB neutral range";
		advertiseLocus(cmap);
		return 0;
	}

	neutralRange_ = range;

	/*
	 * Without an explicit locus, take the tiled neutral range as 5500 K
	 * and 2850 K points, extended in mired to 2500 K and 7500 K.
	 */
	if (locus_.empty()) {
		const auto at = [&](float kelvin) {
			const float t = (1.0f / kelvin - 1.0f / 5500.0f) /
					(1.0f / 2850.0f - 1.0f / 5500.0f);
			return LocusPoint{ kelvin, std::max(std::lerp(range[0], range[2], t), 0.05f),
					   std::max(std::lerp(range[1], range[3], t), 0.05f) };
		};
		locus_ = { at(2500.0f), at(2850.0f), at(5500.0f), at(7500.0f) };
	}

	advertiseLocus(cmap);
	return 0;
}

void Awb::advertiseLocus(ControlInfoMap::Map &cmap)
{
	if (locus_.size() < 2) {
		locus_.clear();
		return;
	}

	cmap[&controls::ColourTemperature] =
		ControlInfo(static_cast<int32_t>(locus_.front().kelvin),
			    static_cast<int32_t>(locus_.back().kelvin), 5500);
	std::vector<ControlValue> modes;
	for (const auto &value : controls::AwbModeValues) {
		const auto mode = static_cast<controls::AwbModeEnum>(value.get<int32_t>());
		if (mode == controls::AwbAuto || presetTemperature(mode))
			modes.push_back(value);
	}
	cmap[&controls::AwbMode] =
		ControlInfo(modes, ControlValue(static_cast<int32_t>(controls::AwbAuto)));
}

int Awb::configure(IPAContext &context,
		   [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	auto &gains = context.activeState.awb.gains;
	gains = { { 1.0, 1.0, 1.0 } };
	remainingTileHold_ = 0;
	gainsValid_ = false;

	return 0;
}

RGB<float> Awb::gainsForTemperature(float kelvin) const
{
	/* Interpolate linearly in mired, which tracks the locus closely. */
	const LocusPoint *a = &locus_.front();
	const LocusPoint *b = &locus_.back();
	kelvin = std::clamp(kelvin, a->kelvin, b->kelvin);
	for (std::size_t i = 1; i < locus_.size(); ++i) {
		if (kelvin <= locus_[i].kelvin) {
			a = &locus_[i - 1];
			b = &locus_[i];
			break;
		}
	}
	const float t = (1.0f / kelvin - 1.0f / a->kelvin) /
			(1.0f / b->kelvin - 1.0f / a->kelvin);
	const float rg = std::lerp(a->rg, b->rg, t);
	const float bg = std::lerp(a->bg, b->bg, t);
	return RGB<float>{ { std::clamp(1.0f / rg, kMinGain, kMaxGain), 1.0f,
			     std::clamp(1.0f / bg, kMinGain, kMaxGain) } };
}

unsigned int Awb::temperatureForGains(const RGB<float> &gains) const
{
	if (locus_.empty()) {
		RGB<double> rgb{ { 1 / gains.r(), 1 / gains.g(), 1 / gains.b() } };
		return estimateCCT(rgb);
	}

	/* Project the neutral onto the nearest segment of the locus. */
	const float rg = gains.g() / gains.r();
	const float bg = gains.g() / gains.b();
	float best = std::numeric_limits<float>::max();
	float kelvin = locus_.front().kelvin;
	for (std::size_t i = 1; i < locus_.size(); ++i) {
		const auto &a = locus_[i - 1];
		const auto &b = locus_[i];
		const float dr = b.rg - a.rg;
		const float db = b.bg - a.bg;
		const float t = std::clamp(((rg - a.rg) * dr + (bg - a.bg) * db) /
						   (dr * dr + db * db),
					   0.0f, 1.0f);
		const float er = rg - (a.rg + t * dr);
		const float eb = bg - (a.bg + t * db);
		if (er * er + eb * eb < best) {
			best = er * er + eb * eb;
			kelvin = 1.0f / std::lerp(1.0f / a.kelvin, 1.0f / b.kelvin, t);
		}
	}
	return static_cast<unsigned int>(std::lround(kelvin));
}

void Awb::queueRequest(IPAContext &context,
		       [[maybe_unused]] const uint32_t frame,
		       [[maybe_unused]] IPAFrameContext &frameContext,
		       const ControlList &controls)
{
	auto preset = [&]() -> std::optional<RGB<float>> {
		if (locus_.empty())
			return std::nullopt;
		if (auto kelvin = presetTemperature(mode_))
			return gainsForTemperature(*kelvin);
		return std::nullopt;
	};

	if (const auto mode = controls.get(controls::AwbMode); mode && !locus_.empty())
		mode_ = static_cast<controls::AwbModeEnum>(*mode);

	if (const auto enable = controls.get(controls::AwbEnable))
		autoEnabled_ = *enable;

	if (autoEnabled_) {
		fixedGains_ = preset();
		return;
	}

	/* AWB off: hold the gains in use unless the request sets new ones. */
	if (!fixedGains_)
		fixedGains_ = gainsValid_ ? context.activeState.awb.gains
					  : preset().value_or(RGB<float>{ { 1.0f, 1.0f, 1.0f } });

	if (const auto kelvin = controls.get(controls::ColourTemperature);
	    kelvin && !locus_.empty())
		fixedGains_ = gainsForTemperature(static_cast<float>(*kelvin));

	if (const auto gains = controls.get(controls::ColourGains))
		fixedGains_ = RGB<float>{ { std::clamp((*gains)[0], kMinGain, kMaxGain), 1.0f,
					    std::clamp((*gains)[1], kMinGain, kMaxGain) } };
}

void Awb::prepare(IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  DebayerParams *params)
{
	auto &gains = context.activeState.awb.gains;
	if (fixedGains_) {
		gains = *fixedGains_;
		gainsValid_ = true;
	}

	frameContext.gains = gains;
	params->gains = gains;
	params->tiledAwb = neutralRange_.has_value();
}

static std::optional<RGB<float>> tiledGains(const SwIspStats &stats, uint8_t blackLevel,
					   const std::array<float, 4> &neutralRange)
{
	const auto &[daylightRed, daylightBlue, tungstenRed, tungstenBlue] = neutralRange;
	const float redRange = tungstenRed - daylightRed;
	const float blueRange = tungstenBlue - daylightBlue;
	const float rangeSquared = redRange * redRange + blueRange * blueRange;
	constexpr float tolerance = 0.075f;

	std::vector<float> redGains, blueGains;
	for (unsigned int i = 0; i < stats.awbTileCount; ++i) {
		const auto &tile = stats.awbTiles[i];
		const float black = static_cast<float>(blackLevel) * tile.count;
		const float red = tile.red - black;
		const float green = tile.green - black;
		const float blue = tile.blue - black;
		if (!tile.count || std::min({ red, green, blue }) < 2.0f * tile.count)
			continue;

		const float rg = red / green - daylightRed;
		const float bg = blue / green - daylightBlue;
		const float fraction = std::clamp((rg * redRange + bg * blueRange) /
						  rangeSquared,
						  0.0f, 1.0f);
		const float dr = rg - fraction * redRange;
		const float db = bg - fraction * blueRange;
		if (dr * dr + db * db <= tolerance * tolerance) {
			redGains.push_back(green / red);
			blueGains.push_back(green / blue);
		}
	}

	if (redGains.size() < std::max(8u, stats.awbTileCount / 20))
		return std::nullopt;

	auto median = [](std::vector<float> &values) {
		auto mid = values.begin() + values.size() / 2;
		std::nth_element(values.begin(), mid, values.end());
		return *mid;
	};
	LOG(IPASoftAwb, Debug) << "Using " << redGains.size() << " neutral tiles";
	return RGB<float>{ { median(redGains), 1.0f, median(blueGains) } };
}

void Awb::process(IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  const SwIspStats *stats,
		  ControlList &metadata)
{
	const SwIspStats::Histogram &histogram = stats->yHistogram;
	const uint8_t blackLevel = context.activeState.blc.level;

	metadata.set(controls::ColourGains, { frameContext.gains.r(),
					      frameContext.gains.b() });

	if (fixedGains_ || !stats->valid) {
		context.activeState.awb.temperatureK = temperatureForGains(frameContext.gains);
		metadata.set(controls::ColourTemperature, context.activeState.awb.temperatureK);
		return;
	}

	/*
	 * Black level must be subtracted to get the correct AWB ratios, they
	 * would be off if they were computed from the whole brightness range
	 * rather than from the sensor range.
	 */
	const uint64_t nPixels = std::accumulate(
		histogram.begin(), histogram.end(), uint64_t(0));
	const uint64_t offset = blackLevel * nPixels;
	const uint64_t minValid = 1;
	/*
	 * Make sure the sums are at least minValid, while preventing unsigned
	 * integer underflow.
	 */
	const RGB<uint64_t> sum = stats->sum_.max(offset + minValid) - offset;

	/*
	 * Calculate red and blue gains for AWB.
	 * Clamp max gain at 4.0, this also avoids 0 division.
	 */
	RGB<float> target{ {
		sum.r() <= sum.g() / 4 ? 4.0f : static_cast<float>(sum.g()) / sum.r(),
		1.0,
		sum.b() <= sum.g() / 4 ? 4.0f : static_cast<float>(sum.g()) / sum.b(),
	} };
	auto &gains = context.activeState.awb.gains;
	if (!neutralRange_) {
		gains = target;
	} else {
		/*
		 * Neutral tiles can briefly leave the frame while panning. Keep
		 * the last gains for three valid statistics updates, then ease
		 * toward the whole-frame estimate if the loss persists.
		 */
		constexpr unsigned int kTileHoldUpdates = 3;
		constexpr float kUpdateWeight = 0.35f;
		if (auto candidate = tiledGains(*stats, blackLevel, *neutralRange_)) {
			target = *candidate;
			remainingTileHold_ = kTileHoldUpdates;
		} else if (remainingTileHold_) {
			--remainingTileHold_;
			target = gains;
		}

		if (gainsValid_) {
			gains.r() = std::lerp(gains.r(), target.r(), kUpdateWeight);
			gains.b() = std::lerp(gains.b(), target.b(), kUpdateWeight);
		} else {
			gains = target;
			gainsValid_ = true;
		}
	}

	context.activeState.awb.temperatureK = temperatureForGains(gains);
	metadata.set(controls::ColourTemperature, context.activeState.awb.temperatureK);

	LOG(IPASoftAwb, Debug)
		<< "gain R/B: " << gains << "; temperature: "
		<< context.activeState.awb.temperatureK;
}

REGISTER_IPA_ALGORITHM(Awb, "Awb")

} /* namespace ipa::soft::algorithms */

} /* namespace libcamera */
