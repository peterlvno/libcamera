/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Denoise strength
 */

#pragma once

#include <vector>

#include "algorithm.h"

namespace libcamera {

namespace ipa::soft::algorithms {

class Denoise : public Algorithm
{
public:
	Denoise() = default;
	~Denoise() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	void prepare(IPAContext &context,
		     const uint32_t frame,
		     IPAFrameContext &frameContext,
		     DebayerParams *params) override;

private:
	static float lookup(const std::vector<float> &gains,
			    const std::vector<float> &values, float gain);

	std::vector<float> gains_;
	std::vector<float> luma_;
	std::vector<float> chroma_;
};

} /* namespace ipa::soft::algorithms */

} /* namespace libcamera */
