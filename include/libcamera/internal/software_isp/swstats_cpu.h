/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2023, Linaro Ltd
 * Copyright (C) 2023, Red Hat Inc.
 *
 * Authors:
 * Hans de Goede <hdegoede@redhat.com>
 *
 * CPU based software statistics implementation
 */

#pragma once

#include <array>
#include <stdint.h>
#include <vector>

#include <libcamera/base/signal.h>

#include <libcamera/framebuffer.h>
#include <libcamera/geometry.h>

#include "libcamera/internal/bayer_format.h"
#include "libcamera/internal/shared_mem_object.h"
#include "libcamera/internal/software_isp/swisp_stats.h"
#include "libcamera/internal/software_isp/debayer_params.h"

#include "benchmark.h"

namespace libcamera {

class CameraManager;
class MappedFrameBuffer;
class PixelFormat;
struct StreamConfiguration;

class SwStatsCpu
{
public:
	SwStatsCpu(const CameraManager &cm);
	~SwStatsCpu() = default;

	/*
	 * The combination of pipeline + sensor delays means that
	 * exposure changes can take up to 3 frames to get applied,
	 * Run stats once every 4 frames to ensure any previous
	 * exposure changes have been applied.
	 */
	static constexpr uint32_t kStatPerNumFrames = 4;

	bool isValid() const { return sharedStats_.fd().isValid(); }

	const SharedFD &getStatsFD() { return sharedStats_.fd(); }

	const Size &patternSize() { return patternSize_; }

	int configure(const StreamConfiguration &inputCfg, unsigned int statsBufferCount = 1);
	void setWindow(const Rectangle &window);
	void setLsc(const DebayerParams &params, const Size &frameSize);
	void startFrame(uint32_t frame);
	void finishFrame(uint32_t frame, uint32_t bufferId);
	void processFrame(uint32_t frame, uint32_t bufferId, MappedFrameBuffer &input,
			  Size inputSize, bool tiledAwb, bool measureFocus,
			  const std::array<float, 4> &focusWindow);

	void processLine0(uint32_t frame, unsigned int y, const uint8_t *src[], unsigned int statsBufferIndex = 0)
	{
		if (frame % kStatPerNumFrames)
			return;

		if ((y & ySkipMask_) || y < static_cast<unsigned int>(window_.y) ||
		    y >= (window_.y + window_.height))
			return;

		(this->*stats0_)(src, stats_[statsBufferIndex]);
	}

	void processLine2(uint32_t frame, unsigned int y, const uint8_t *src[], unsigned int statsBufferIndex = 0)
	{
		if (frame % kStatPerNumFrames)
			return;

		if ((y & ySkipMask_) || y < static_cast<unsigned int>(window_.y) ||
		    y >= (window_.y + window_.height))
			return;

		(this->*stats2_)(src, stats_[statsBufferIndex]);
	}

	Signal<uint32_t, uint32_t> statsReady;

private:
	using statsProcessFn = void (SwStatsCpu::*)(const uint8_t *src[], SwIspStats &stats);
	using processFrameFn = void (SwStatsCpu::*)(MappedFrameBuffer &in);

	int setupStandardBayerOrder(BayerFormat::Order order);
	/* Bayer 8 bpp unpacked */
	void statsBGGR8Line0(const uint8_t *src[], SwIspStats &stats);
	/* Bayer 10 bpp unpacked */
	void statsBGGR10Line0(const uint8_t *src[], SwIspStats &stats);
	/* Bayer 12 bpp unpacked */
	void statsBGGR12Line0(const uint8_t *src[], SwIspStats &stats);
	/* Bayer 10 bpp packed */
	void statsBGGR10PLine0(const uint8_t *src[], SwIspStats &stats);
	void statsGBRG10PLine0(const uint8_t *src[], SwIspStats &stats);
	/* Bayer 12 bpp packed */
	void statsBGGR12PLine0(const uint8_t *src[], SwIspStats &stats);
	void statsGBRG12PLine0(const uint8_t *src[], SwIspStats &stats);

	void processBayerFrame2(MappedFrameBuffer &in);
	void processAwbTiles(const MappedFrameBuffer &in, Size size);
	int32_t measureFocus(const MappedFrameBuffer &in, Size size,
			     const std::array<float, 4> &window) const;

	processFrameFn processFrame_;

	/* Variables set by configure(), used every line */
	statsProcessFn stats0_;
	statsProcessFn stats2_;
	bool swapLines_;

	unsigned int ySkipMask_;

	Rectangle window_;

	Size patternSize_;

	unsigned int xShift_;
	unsigned int stride_;
	/* Byte of the packed RAW10 group holding the even rows' green pixel */
	unsigned int focusGreenByte_ = 1;
	unsigned int sumShift_;

	/*
	 * Lens shading applied to the statistics, so AGC and AWB judge the frame
	 * the shader will output rather than the vignetted raw one. Only for the
	 * 10-bit packed Bayer line functions; gains per sample of the current line
	 * in 8.8 fixed point.
	 */
	void prepareLscLine(unsigned int y);
	float lscGainAt(unsigned int channel, float u, float v) const;
	bool lscActive_ = false;
	/* Black level per channel in 8-bit sample units: gains apply above it. */
	std::array<unsigned int, 3> lscBlack_ = {};
	uint32_t lscRevision_ = 0;
	Size lscFrameSize_;
	std::array<std::array<float, DebayerParams::kLscWidth * DebayerParams::kLscHeight>, 3> lscGains_;
	std::vector<uint16_t> lscLineR_;
	std::vector<uint16_t> lscLineG_;
	std::vector<uint16_t> lscLineB_;
	const uint16_t *lscR_ = nullptr;
	const uint16_t *lscG_ = nullptr;
	const uint16_t *lscB_ = nullptr;

	std::vector<SwIspStats> stats_;
	SharedMemObject<SwIspStats> sharedStats_;
	Benchmark bench_;
};

} /* namespace libcamera */
