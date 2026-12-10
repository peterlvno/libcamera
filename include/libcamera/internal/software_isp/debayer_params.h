/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2023-2026 Red Hat Inc.
 *
 * Authors:
 * Hans de Goede <hdegoede@redhat.com>
 *
 * DebayerParams header
 */

#pragma once

#include <array>
#include <stdint.h>

#include "libcamera/internal/matrix.h"
#include "libcamera/internal/vector.h"

namespace libcamera {

struct DebayerParams {
	Matrix<float, 3, 3> combinedMatrix = { { 1.0, 0.0, 0.0,
						 0.0, 1.0, 0.0,
						 0.0, 0.0, 1.0 } };
	RGB<float> blackLevel = RGB<float>({ 0.0, 0.0, 0.0 });
	bool measureFocus = false;
	/* Contrast AF region as x, y, width, height fractions of the frame. */
	std::array<float, 4> focusWindow = { 1.0f / 6, 1.0f / 6, 2.0f / 3, 2.0f / 3 };
	bool tiledAwb = false;
	float gamma = 1.0;
	float contrastExp = 1.0;
	RGB<float> gains = RGB<float>({ 1.0, 1.0, 1.0 });

	/*
	 * Lens shading correction: a kLscWidth x kLscHeight mesh of R/G/B gains
	 * spanning the image edge to edge, as RGBA8 texels. gain = 1 + v / 255 *
	 * lscRange; lscRange 0 means off. The GPU interpolates between nodes.
	 * lscRevision changes whenever the mesh does, so it's uploaded only then.
	 */
	static constexpr unsigned int kLscWidth = 17;
	static constexpr unsigned int kLscHeight = 13;
	std::array<uint8_t, kLscWidth * kLscHeight * 4> lscMesh = {};
	float lscRange = 0.0;
	uint32_t lscRevision = 0;

	/*
	 * Denoise (second GPU pass): range tolerances in gamma-encoded units
	 * for luma and chroma. Both 0 skips the pass.
	 */
	float denoiseLuma = 0.0;
	float denoiseChroma = 0.0;

	/*
	 * Sharpening in the same pass: unsharp mask amount on luma, and the
	 * detail (gamma-encoded units) below which nothing is sharpened.
	 * Amount 0 is off; any of denoise or sharpen on runs the pass.
	 */
	float sharpenAmount = 0.0;
	float sharpenThreshold = 0.0;
};

} /* namespace libcamera */
