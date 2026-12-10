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

int Awb::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
{
	const auto &tiled = tuningData["tiled"];
	if (!tiled.isDictionary())
		return 0;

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
		return 0;
	}

	neutralRange_ = range;
	return 0;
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

void Awb::prepare(IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  DebayerParams *params)
{
	auto &gains = context.activeState.awb.gains;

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

	if (!stats->valid)
		return;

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

	RGB<double> rgbGains{ { 1 / gains.r(), 1 / gains.g(), 1 / gains.b() } };
	context.activeState.awb.temperatureK = estimateCCT(rgbGains);
	metadata.set(controls::ColourTemperature, context.activeState.awb.temperatureK);

	LOG(IPASoftAwb, Debug)
		<< "gain R/B: " << gains << "; temperature: "
		<< context.activeState.awb.temperatureK;
}

REGISTER_IPA_ALGORITHM(Awb, "Awb")

} /* namespace ipa::soft::algorithms */

} /* namespace libcamera */
