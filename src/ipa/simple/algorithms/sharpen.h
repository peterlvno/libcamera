/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Sharpening strength
 */

#pragma once

#include <vector>

#include "algorithm.h"

namespace libcamera {

namespace ipa::soft::algorithms {

class Sharpen : public Algorithm
{
public:
	Sharpen() = default;
	~Sharpen() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	void prepare(IPAContext &context,
		     const uint32_t frame,
		     IPAFrameContext &frameContext,
		     DebayerParams *params) override;

private:
	std::vector<float> gains_;
	std::vector<float> amounts_;
	float threshold_ = 0.0f;
};

} /* namespace ipa::soft::algorithms */

} /* namespace libcamera */
