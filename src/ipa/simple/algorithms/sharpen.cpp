/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Sharpening strength
 *
 * Tuning (per sensor), amount piecewise linear in analogue gain:
 *
 *   - Sharpen:
 *       gain:      [ 1.0, 4.0, 16.0 ]
 *       amount:    [ 0.7, 0.4, 0.1 ]
 *       threshold: 0.008
 *
 * amount is the unsharp mask gain on luma, threshold the detail (gamma-
 * encoded units) below which nothing is sharpened (see denoise.frag). Less
 * at high gain, where most of the detail left is noise.
 */

#include "sharpen.h"

#include <algorithm>

#include <libcamera/base/log.h>

namespace libcamera {

namespace ipa::soft::algorithms {

LOG_DEFINE_CATEGORY(IPASoftSharpen)

int Sharpen::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
{
	for (const auto &[node, out] : { std::pair{ &tuningData["gain"], &gains_ },
					 std::pair{ &tuningData["amount"], &amounts_ } }) {
		if (!node->isList())
			break;
		for (const auto &value : node->asList()) {
			const auto v = value.get<float>();
			if (!v)
				break;
			out->push_back(*v);
		}
	}
	threshold_ = tuningData["threshold"].get<float>(0.0f);

	if (gains_.empty() || gains_.size() != amounts_.size() ||
	    !std::is_sorted(gains_.begin(), gains_.end()) || threshold_ < 0.0f) {
		LOG(IPASoftSharpen, Error)
			<< "Sharpen needs 'gain' and 'amount' lists of the same length,"
			<< " gain ascending, and a non-negative 'threshold'";
		return -EINVAL;
	}
	return 0;
}

void Sharpen::prepare(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		      [[maybe_unused]] IPAFrameContext &frameContext,
		      DebayerParams *params)
{
	const float gain = context.activeState.agc.again;
	float amount;

	if (gain <= gains_.front()) {
		amount = amounts_.front();
	} else if (gain >= gains_.back()) {
		amount = amounts_.back();
	} else {
		const size_t i = std::upper_bound(gains_.begin(), gains_.end(), gain) - gains_.begin();
		const float t = (gain - gains_[i - 1]) / (gains_[i] - gains_[i - 1]);
		amount = amounts_[i - 1] + t * (amounts_[i] - amounts_[i - 1]);
	}

	params->sharpenAmount = std::max(0.0f, amount);
	params->sharpenThreshold = threshold_;
}

REGISTER_IPA_ALGORITHM(Sharpen, "Sharpen")

} /* namespace ipa::soft::algorithms */

} /* namespace libcamera */
