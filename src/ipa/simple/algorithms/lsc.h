/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Lens shading correction
 */

#pragma once

#include <array>
#include <vector>

#include "algorithm.h"

namespace libcamera {

namespace ipa::soft::algorithms {

class Lsc : public Algorithm
{
public:
	Lsc() = default;
	~Lsc() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	void prepare(IPAContext &context,
		     const uint32_t frame,
		     IPAFrameContext &frameContext,
		     DebayerParams *params) override;

private:
	static constexpr unsigned int kNodes =
		DebayerParams::kLscWidth * DebayerParams::kLscHeight;

	struct Mesh {
		unsigned int ct;
		std::array<std::array<float, kNodes>, 3> gains; /* R, G, B */
	};

	void encode(unsigned int ct, DebayerParams *params);

	std::vector<Mesh> meshes_;
	unsigned int lastCt_ = 0;
	uint32_t revision_ = 0;
};

} /* namespace ipa::soft::algorithms */

} /* namespace libcamera */
