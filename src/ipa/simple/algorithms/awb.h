/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024-2025 Red Hat Inc.
 *
 * Auto white balance
 */

#pragma once

#include <array>
#include <optional>
#include <vector>

#include <libcamera/control_ids.h>

#include "libcamera/internal/vector.h"

#include "algorithm.h"

namespace libcamera {

namespace ipa::soft::algorithms {

class Awb : public Algorithm
{
public:
	Awb() = default;
	~Awb() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context, const IPAConfigInfo &configInfo) override;
	void queueRequest(IPAContext &context, const uint32_t frame,
			  IPAFrameContext &frameContext,
			  const ControlList &controls) override;
	void prepare(IPAContext &context,
		     const uint32_t frame,
		     IPAFrameContext &frameContext,
		     DebayerParams *params) override;
	void process(IPAContext &context,
		     const uint32_t frame,
		     IPAFrameContext &frameContext,
		     const SwIspStats *stats,
		     ControlList &metadata) override;

private:
	/* A point of the sensor's neutral locus: colour temperature, R/G, B/G. */
	struct LocusPoint {
		float kelvin;
		float rg;
		float bg;
	};

	RGB<float> gainsForTemperature(float kelvin) const;
	unsigned int temperatureForGains(const RGB<float> &gains) const;
	void advertiseLocus(ControlInfoMap::Map &cmap);

	std::optional<std::array<float, 4>> neutralRange_;
	std::vector<LocusPoint> locus_;
	/* Application settings; they outlive configure(). */
	bool autoEnabled_ = true;
	controls::AwbModeEnum mode_ = controls::AwbAuto;
	std::optional<RGB<float>> fixedGains_;
	unsigned int remainingTileHold_ = 0;
	bool gainsValid_ = false;
};

} /* namespace ipa::soft::algorithms */

} /* namespace libcamera */
