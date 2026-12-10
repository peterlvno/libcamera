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

#include "libcamera/internal/software_isp/swstats_cpu.h"

#include <algorithm>
#include <cmath>

#include <libcamera/base/log.h>

#include <libcamera/stream.h>

#include "libcamera/internal/bayer_format.h"
#include "libcamera/internal/mapped_framebuffer.h"

namespace libcamera {

/**
 * \class SwStatsCpu
 * \brief Class for gathering statistics on the CPU
 *
 * CPU based software ISP statistics implementation.
 *
 * This class offers a configure function + functions to gather statistics on a
 * line by line basis. This allows CPU based software debayering to interleave
 * debayering and statistics gathering on a line by line basis while the input
 * data is still hot in the cache.
 *
 * It is also possible to specify a window over which to gather statistics
 * instead of processing the whole frame.
 */

/**
 * \fn SwStatsCpu::SwStatsCpu(const CameraManager &cm)
 * \brief Construct a SwStatsCpu object
 * \param[in] cm The camera manager
 *
 * Creates a SwStatsCpu object and initialises shared memory for statistics
 * exchange.
 */

/**
 * \fn bool SwStatsCpu::isValid() const
 * \brief Gets whether the statistics object is valid
 *
 * \return True if it's valid, false otherwise
 */

/**
 * \fn const SharedFD &SwStatsCpu::getStatsFD()
 * \brief Get the file descriptor for the statistics
 *
 * \return The file descriptor
 */

/**
 * \fn const Size &SwStatsCpu::patternSize()
 * \brief Get the pattern size
 *
 * For some input-formats, e.g. Bayer data, processing is done multiple lines
 * and/or columns at a time. Get width and height at which the (bayer) pattern
 * repeats. Window values are rounded down to a multiple of this and the height
 * also indicates if processLine2() should be called or not.
 * This may only be called after a successful configure() call.
 *
 * Valid sizes are: 1x1, 2x2, 4x2 or 4x4.
 *
 * \return The pattern size
 */

/**
 * \fn void SwStatsCpu::processLine0(uint32_t frame, unsigned int y, const uint8_t *src[], unsigned int statsBufferIndex = 0)
 * \brief Process line 0
 * \param[in] frame The frame number
 * \param[in] y The y coordinate
 * \param[in] src The input data
 * \param[in] statsBufferIndex Index of stats buffer to use for multi-threading
 *
 * This function processes line 0 for input formats with
 * patternSize height == 1.
 * It'll process line 0 and 1 for input formats with patternSize height >= 2.
 * This function may only be called after a successful setWindow() call.
 *
 * This function takes an array of src pointers each pointing to a line in
 * the source image.
 *
 * Bayer input data requires (patternSize_.height + 1) src pointers, with
 * the middle element of the array pointing to the actual line being processed.
 * Earlier element(s) will point to the previous line(s) and later element(s)
 * to the next line(s). See the DebayerCpu::debayerFn documentation for details.
 *
 * Planar input data requires a src pointer for each plane, with src[0] pointing
 * to the line in plane 0, etc.
 *
 * For non Bayer single plane input data only a single src pointer is required.
 *
 * The statsBufferIndex value must be less than the statsBufferCount value passed
 * to configure().
 */

/**
 * \fn void SwStatsCpu::processLine2(uint32_t frame, unsigned int y, const uint8_t *src[], unsigned int statsBufferIndex = 0)
 * \brief Process line 2 and 3
 * \param[in] frame The frame number
 * \param[in] y The y coordinate
 * \param[in] src The input data
 * \param[in] statsBufferIndex Index of stats buffer to use for multi-threading
 *
 * This function processes line 2 and 3 for input formats with
 * patternSize height == 4.
 * This function may only be called after a successful setWindow() call.
 */

/**
 * \var Signal<> SwStatsCpu::statsReady
 * \brief Signals that the statistics are ready
 */

/**
 * \var SwStatsCpu::kStatPerNumFrames
 * \brief Run stats once every kStatPerNumFrames frames
 */

/**
 * \typedef SwStatsCpu::statsProcessFn
 * \brief Called when there is data to get statistics from
 * \param[in] src The input data
 *
 * These functions take an array of (patternSize_.height + 1) src
 * pointers each pointing to a line in the source image. The middle
 * element of the array will point to the actual line being processed.
 * Earlier element(s) will point to the previous line(s) and later
 * element(s) to the next line(s).
 *
 * See the documentation of DebayerCpu::debayerFn for more details.
 */

/**
 * \var unsigned int SwStatsCpu::ySkipMask_
 * \brief Skip lines where this bitmask is set in y
 */

/**
 * \var Rectangle SwStatsCpu::window_
 * \brief Statistics window, set by setWindow(), used every line
 */

/**
 * \var unsigned int SwStatsCpu::xShift_
 * \brief The offset of x, applied to window_.x for bayer variants
 *
 * This can either be 0 or 1.
 */

LOG_DEFINE_CATEGORY(SwStatsCpu)

SwStatsCpu::SwStatsCpu(const CameraManager &cm)
	: sharedStats_("softIsp_stats"), bench_(cm, "CPU stats")
{
	if (!sharedStats_)
		LOG(SwStatsCpu, Error)
			<< "Failed to create shared memory for statistics";
}

static constexpr unsigned int kRedYMul = 77; /* 0.299 * 256 */
static constexpr unsigned int kGreenYMul = 150; /* 0.587 * 256 */
static constexpr unsigned int kBlueYMul = 29; /* 0.114 * 256 */

#define SWSTATS_START_LINE_STATS(pixel_t) \
	pixel_t r, g, g2, b;              \
	uint64_t yVal;                    \
                                          \
	uint64_t sumR = 0;                \
	uint64_t sumG = 0;                \
	uint64_t sumB = 0;                \
	unsigned int lscIndex = 0;

/*
 * With lens shading active (10-bit packed only), scale each sample's signal
 * above black by its mesh gain and clip at the sensor maximum, as the shader
 * does (it subtracts black before applying the mesh). Scaling the black
 * pedestal too would add a near-constant offset to every channel in dark
 * scenes, pulling AWB ratios towards 1 and fooling AGC.
 */
static inline unsigned int lscScale(unsigned int value, unsigned int black,
				    unsigned int gain, unsigned int maxValue)
{
	if (value <= black)
		return value;
	return std::min(black + (((value - black) * gain) >> 8), maxValue);
}

#define SWSTATS_APPLY_LSC(div)                                                         \
	if (lscR_) {                                                                   \
		const unsigned int maxValue = 256 * (div) - 1;                         \
		r = lscScale(r, lscBlack_[0] * (div), lscR_[lscIndex], maxValue);      \
		g = lscScale(g, lscBlack_[1] * (div), lscG_[lscIndex], maxValue);      \
		b = lscScale(b, lscBlack_[2] * (div), lscB_[lscIndex], maxValue);      \
		lscIndex++;                                                            \
	}

#define SWSTATS_ACCUMULATE_LINE_STATS(div) \
	SWSTATS_APPLY_LSC(div)             \
	sumR += r;                         \
	sumG += g;                         \
	sumB += b;                         \
                                           \
	yVal = r * kRedYMul;               \
	yVal += g * kGreenYMul;            \
	yVal += b * kBlueYMul;             \
	stats.yHistogram[yVal * SwIspStats::kYHistogramSize / (256 * 256 * (div))]++;

#define SWSTATS_FINISH_LINE_STATS() \
	stats.sum_.r() += sumR;     \
	stats.sum_.g() += sumG;     \
	stats.sum_.b() += sumB;

void SwStatsCpu::statsBGGR8Line0(const uint8_t *src[], SwIspStats &stats)
{
	const uint8_t *src0 = src[1] + window_.x;
	const uint8_t *src1 = src[2] + window_.x;

	SWSTATS_START_LINE_STATS(uint8_t)

	if (swapLines_)
		std::swap(src0, src1);

	/* x += 4 sample every other 2x2 block */
	for (unsigned int x = 0; x < window_.width; x += 4) {
		b = src0[x];
		g = src0[x + 1];
		g2 = src1[x];
		r = src1[x + 1];

		g = (g + g2) / 2;

		SWSTATS_ACCUMULATE_LINE_STATS(1)
	}

	SWSTATS_FINISH_LINE_STATS()
}

void SwStatsCpu::statsBGGR10Line0(const uint8_t *src[], SwIspStats &stats)
{
	const uint16_t *src0 = (const uint16_t *)src[1] + window_.x;
	const uint16_t *src1 = (const uint16_t *)src[2] + window_.x;

	SWSTATS_START_LINE_STATS(uint16_t)

	if (swapLines_)
		std::swap(src0, src1);

	/* x += 4 sample every other 2x2 block */
	for (unsigned int x = 0; x < window_.width; x += 4) {
		b = src0[x];
		g = src0[x + 1];
		g2 = src1[x];
		r = src1[x + 1];

		g = (g + g2) / 2;

		/* divide Y by 4 for 10 -> 8 bpp value */
		SWSTATS_ACCUMULATE_LINE_STATS(4)
	}

	SWSTATS_FINISH_LINE_STATS()
}

void SwStatsCpu::statsBGGR12Line0(const uint8_t *src[], SwIspStats &stats)
{
	const uint16_t *src0 = (const uint16_t *)src[1] + window_.x;
	const uint16_t *src1 = (const uint16_t *)src[2] + window_.x;

	SWSTATS_START_LINE_STATS(uint16_t)

	if (swapLines_)
		std::swap(src0, src1);

	/* x += 4 sample every other 2x2 block */
	for (unsigned int x = 0; x < window_.width; x += 4) {
		b = src0[x];
		g = src0[x + 1];
		g2 = src1[x];
		r = src1[x + 1];

		g = (g + g2) / 2;

		/* divide Y by 16 for 12 -> 8 bpp value */
		SWSTATS_ACCUMULATE_LINE_STATS(16)
	}

	SWSTATS_FINISH_LINE_STATS()
}

void SwStatsCpu::statsBGGR10PLine0(const uint8_t *src[], SwIspStats &stats)
{
	const uint8_t *src0 = src[1] + window_.x * 5 / 4;
	const uint8_t *src1 = src[2] + window_.x * 5 / 4;
	const unsigned int widthInBytes = window_.width * 5 / 4;

	if (swapLines_)
		std::swap(src0, src1);

	SWSTATS_START_LINE_STATS(uint8_t)

	/* x += 5 sample every other 2x2 block */
	for (unsigned int x = 0; x < widthInBytes; x += 5) {
		/* BGGR */
		b = src0[x];
		g = src0[x + 1];
		g2 = src1[x];
		r = src1[x + 1];
		g = (g + g2) / 2;
		/* Data is already 8 bits, divide by 1 */
		SWSTATS_ACCUMULATE_LINE_STATS(1)
	}

	SWSTATS_FINISH_LINE_STATS()
}

void SwStatsCpu::statsGBRG10PLine0(const uint8_t *src[], SwIspStats &stats)
{
	const uint8_t *src0 = src[1] + window_.x * 5 / 4;
	const uint8_t *src1 = src[2] + window_.x * 5 / 4;
	const unsigned int widthInBytes = window_.width * 5 / 4;

	if (swapLines_)
		std::swap(src0, src1);

	SWSTATS_START_LINE_STATS(uint8_t)

	/* x += 5 sample every other 2x2 block */
	for (unsigned int x = 0; x < widthInBytes; x += 5) {
		/* GBRG */
		g = src0[x];
		b = src0[x + 1];
		r = src1[x];
		g2 = src1[x + 1];
		g = (g + g2) / 2;
		/* Data is already 8 bits, divide by 1 */
		SWSTATS_ACCUMULATE_LINE_STATS(1)
	}

	SWSTATS_FINISH_LINE_STATS()
}

void SwStatsCpu::statsBGGR12PLine0(const uint8_t *src[], SwIspStats &stats)
{
	const uint8_t *src0 = src[1] + window_.x * 3 / 2;
	const uint8_t *src1 = src[2] + window_.x * 3 / 2;
	const unsigned int widthInBytes = window_.width * 3 / 2;

	SWSTATS_START_LINE_STATS(uint8_t)

	if (swapLines_)
		std::swap(src0, src1);

	/* x += 6 sample every other 2x2 block */
	for (unsigned int x = 0; x < widthInBytes; x += 6) {
		b = src0[x];
		g = src0[x + 1];
		g2 = src1[x];
		r = src1[x + 1];

		g = (g + g2) / 2;

		SWSTATS_ACCUMULATE_LINE_STATS(1)
	}

	SWSTATS_FINISH_LINE_STATS()
}

void SwStatsCpu::statsGBRG12PLine0(const uint8_t *src[], SwIspStats &stats)
{
	const uint8_t *src0 = src[1] + window_.x * 3 / 2;
	const uint8_t *src1 = src[2] + window_.x * 3 / 2;
	const unsigned int widthInBytes = window_.width * 3 / 2;

	SWSTATS_START_LINE_STATS(uint8_t)

	if (swapLines_)
		std::swap(src0, src1);

	/* x += 6 sample every other 2x2 block */
	for (unsigned int x = 0; x < widthInBytes; x += 6) {
		g = src0[x];
		b = src0[x + 1];
		r = src1[x];
		g2 = src1[x + 1];

		g = (g + g2) / 2;

		SWSTATS_ACCUMULATE_LINE_STATS(1)
	}

	SWSTATS_FINISH_LINE_STATS()
}

/**
 * \brief Reset state to start statistics gathering for a new frame
 * \param[in] frame The frame number
 *
 * This may only be called after a successful setWindow() call.
 */
void SwStatsCpu::startFrame(uint32_t frame)
{
	if (frame % kStatPerNumFrames)
		return;

	if (window_.width == 0)
		LOG(SwStatsCpu, Error) << "Calling startFrame() without setWindow()";

	sharedStats_->focusFoM = 0;
	sharedStats_->awbTileCount = 0;
	for (auto &s : stats_) {
		s.sum_ = RGB<uint64_t>({ 0, 0, 0 });
		s.yHistogram.fill(0);
	}
}

/**
 * \brief Finish statistics calculation for the current frame
 * \param[in] frame The frame number
 * \param[in] bufferId ID of the statistics buffer
 *
 * This may only be called after a successful setWindow() call.
 */
void SwStatsCpu::finishFrame(uint32_t frame, uint32_t bufferId)
{
	bool valid = frame % kStatPerNumFrames == 0;

	if (valid) {
		sharedStats_->sum_ = RGB<uint64_t>({ 0, 0, 0 });
		sharedStats_->yHistogram.fill(0);
		for (const auto &s : stats_) {
			sharedStats_->sum_ += s.sum_;
			for (unsigned int j = 0; j < SwIspStats::kYHistogramSize; j++)
				sharedStats_->yHistogram[j] += s.yHistogram[j];
		}

		sharedStats_->sum_ >>= sumShift_;
	}

	sharedStats_->valid = valid;
	statsReady.emit(frame, bufferId);
}

/**
 * \brief Setup SwStatsCpu object for standard Bayer orders
 * \param[in] order The Bayer order
 *
 * Check if order is a standard Bayer order and setup xShift_ and swapLines_
 * so that a single BGGR stats function can be used for all 4 standard orders.
 */
int SwStatsCpu::setupStandardBayerOrder(BayerFormat::Order order)
{
	switch (order) {
	case BayerFormat::BGGR:
		xShift_ = 0;
		swapLines_ = false;
		break;
	case BayerFormat::GBRG:
		xShift_ = 1; /* BGGR -> GBRG */
		swapLines_ = false;
		break;
	case BayerFormat::GRBG:
		xShift_ = 0;
		swapLines_ = true; /* BGGR -> GRBG */
		break;
	case BayerFormat::RGGB:
		xShift_ = 1; /* BGGR -> GBRG */
		swapLines_ = true; /* GBRG -> RGGB */
		break;
	default:
		return -EINVAL;
	}

	patternSize_.height = 2;
	patternSize_.width = 2;
	ySkipMask_ = 0x02; /* Skip every 3th and 4th line */
	return 0;
}

/**
 * \brief Configure the statistics object for the passed in input format
 * \param[in] inputCfg The input format
 * \param[in] statsBufferCount number of internal stats buffers to use for multi-threading
 *
 * \return 0 on success, a negative errno value on failure
 */
int SwStatsCpu::configure(const StreamConfiguration &inputCfg, unsigned int statsBufferCount)
{
	stride_ = inputCfg.stride;
	stats_.resize(statsBufferCount);

	BayerFormat bayerFormat =
		BayerFormat::fromPixelFormat(inputCfg.pixelFormat);
	focusGreenByte_ = (bayerFormat.order == BayerFormat::GBRG ||
			   bayerFormat.order == BayerFormat::GRBG) ? 0 : 1;

	if (bayerFormat.packing == BayerFormat::Packing::None &&
	    setupStandardBayerOrder(bayerFormat.order) == 0) {
		processFrame_ = &SwStatsCpu::processBayerFrame2;
		switch (bayerFormat.bitDepth) {
		case 8:
			stats0_ = &SwStatsCpu::statsBGGR8Line0;
			sumShift_ = 0;
			return 0;
		case 10:
			stats0_ = &SwStatsCpu::statsBGGR10Line0;
			sumShift_ = 2;
			return 0;
		case 12:
			stats0_ = &SwStatsCpu::statsBGGR12Line0;
			sumShift_ = 4;
			return 0;
		}
	}

	uint8_t bitDepth = bayerFormat.bitDepth;

	if ((bitDepth == 10 || bitDepth == 12) &&
	    bayerFormat.packing == BayerFormat::Packing::CSI2) {
		if (bitDepth == 10)
			patternSize_.width = 4; /* 5 bytes per *4* pixels */
		else
			patternSize_.width = 2; /* 3 bytes for *2* pixels */

		patternSize_.height = 2;

		/* Skip more lines on high-res (>= 2000px) sensors so CPU stats stay < 5 ms */
		ySkipMask_ = inputCfg.size.width >= 2000 ? 0x0e : 0x02;
		xShift_ = 0;
		sumShift_ = 0;
		processFrame_ = &SwStatsCpu::processBayerFrame2;

		switch (bayerFormat.order) {
		case BayerFormat::BGGR:
		case BayerFormat::GRBG:
			stats0_ = (bitDepth == 10) ? &SwStatsCpu::statsBGGR10PLine0 : &SwStatsCpu::statsBGGR12PLine0;
			swapLines_ = bayerFormat.order == BayerFormat::GRBG;
			return 0;
		case BayerFormat::GBRG:
		case BayerFormat::RGGB:
			stats0_ = (bitDepth == 10) ? &SwStatsCpu::statsGBRG10PLine0 : &SwStatsCpu::statsGBRG12PLine0;
			swapLines_ = bayerFormat.order == BayerFormat::RGGB;
			return 0;
		default:
			break;
		}
	}

	LOG(SwStatsCpu, Info)
		<< "Unsupported input format " << inputCfg.pixelFormat.toString();
	return -EINVAL;
}

/**
 * \brief Specify window coordinates over which to gather statistics
 * \param[in] window The window object.
 *
 * This method specifies the image area over which to gather the statistics.
 * It must be called to set the area, otherwise the default zero-sized
 * \a Rectangle is used and no statistics is gathered.
 *
 * The specified \a window is relative to what is passed to the processLine*
 * methods. For example, if statistics are to be gathered from the entire
 * processed area, then \a window should be a rectangle with the top-left corner
 * of (0,0) and the same size as the processed area. If only a part of the
 * processed area (e.g. its centre) is to be considered for statistics, then
 * \a window should specify such a restriction accordingly.
 *
 * It is the responsibility of the callers to provide sensible \a window values,
 * most notably not exceeding the original image boundaries. This means, among
 * other, that neither coordinate of the top-left corner shall be negative.
 *
 * Due to limitations of the implementation, the method may adjust the window
 * slightly if it is not aligned according to the bayer pattern determined in
 * \a SwStatsCpu::configure(). In that case the window will be modified such that
 * the sides are no larger than the original, and that the new bottom-left
 * corner will be no further from (0,0) (along either axis) than the original
 * was.
 */
void SwStatsCpu::setWindow(const Rectangle &window)
{
	ASSERT(window.x >= 0 && window.y >= 0);

	window_ = window;

	window_.x &= ~(patternSize_.width - 1);
	window_.x += xShift_;
	window_.y &= ~(patternSize_.height - 1);

	/* width_ - xShift_ to make sure the window fits */
	window_.width = (window_.width > xShift_ ? window_.width - xShift_ : 0);
	window_.width &= ~(patternSize_.width - 1);
	window_.height &= ~(patternSize_.height - 1);
}

void SwStatsCpu::processBayerFrame2(MappedFrameBuffer &in)
{
	const uint8_t *src = in.planes()[0].data();
	const uint8_t *linePointers[3];

	/* Adjust src for starting at window_.y */
	src += window_.y * stride_;

	for (unsigned int y = 0; y < window_.height; y += 2) {
		if (y & ySkipMask_) {
			src += stride_ * 2;
			continue;
		}

		/* linePointers[0] is not used by any stats0_ functions */
		linePointers[1] = src;
		linePointers[2] = src + stride_;
		if (lscActive_)
			prepareLscLine(window_.y + y + 1);
		(this->*stats0_)(linePointers, stats_[0]);
		src += stride_ * 2;
	}
}

void SwStatsCpu::processAwbTiles(const MappedFrameBuffer &in, Size size)
{
	constexpr unsigned int tileSize = 128;
	constexpr unsigned int sampleStep = 8;
	constexpr unsigned int clippingThreshold = 251;
	const bool bggr = stats0_ == &SwStatsCpu::statsBGGR10PLine0;
	const unsigned int blueOffset = bggr ? 0 : 1;
	const unsigned int redOffset = 1 - blueOffset;
	const unsigned int columns = (size.width + tileSize - 1) / tileSize;
	const unsigned int rows = (size.height + tileSize - 1) / tileSize;
	if (columns * rows > sharedStats_->awbTiles.size())
		return;

	const uint8_t *data = in.planes()[0].data();
	for (unsigned int ty = 0; ty < rows; ++ty) {
		for (unsigned int tx = 0; tx < columns; ++tx) {
			SwIspStats::AwbTile tile{};
			const unsigned int bottom = std::min(size.height - 1, (ty + 1) * tileSize);
			const unsigned int right = std::min(size.width - 1, (tx + 1) * tileSize);
			for (unsigned int y = ty * tileSize; y < bottom; y += sampleStep) {
				const uint8_t *top = data + y * stride_;
				const uint8_t *next = top + stride_;
				if (swapLines_)
					std::swap(top, next);
				for (unsigned int x = tx * tileSize; x < right; x += sampleStep) {
					const unsigned int i = x * 5 / 4;
					const unsigned int blue = top[i + blueOffset];
					const unsigned int green0 = top[i + redOffset];
					const unsigned int green1 = next[i + blueOffset];
					const unsigned int red = next[i + redOffset];
					if (std::max({ red, green0, green1, blue }) >= clippingThreshold)
						continue;
					tile.red += red;
					tile.green += (green0 + green1) / 2;
					tile.blue += blue;
					++tile.count;
				}
			}
			if (lscActive_ && lscFrameSize_.width > 1 && lscFrameSize_.height > 1) {
				/* Tile-centre gain; clipping was judged on the raw values. */
				const float u = std::min(1.0f, (tx + 0.5f) * tileSize / (lscFrameSize_.width - 1));
				const float v = std::min(1.0f, (ty + 0.5f) * tileSize / (lscFrameSize_.height - 1));
				/* Scale the signal above black only (see lscScale). */
				auto scale = [&](uint32_t sum, unsigned int c) {
					const float black = static_cast<float>(lscBlack_[c]) * tile.count;
					return sum <= black ? sum
							    : static_cast<uint32_t>(black + (sum - black) * lscGainAt(c, u, v));
				};
				tile.red = scale(tile.red, 0);
				tile.green = scale(tile.green, 1);
				tile.blue = scale(tile.blue, 2);
			}
			sharedStats_->awbTiles[sharedStats_->awbTileCount++] = tile;
		}
	}
}

int32_t SwStatsCpu::measureFocus(const MappedFrameBuffer &in, Size size,
				 const std::array<float, 4> &window) const
{
	/*
	 * Compare same-phase green pixels in the window. Keep its origin on
	 * a multiple of 8 so that the samples stay on the same Bayer phase.
	 */
	const auto edge = [](float fraction, unsigned int length) {
		return static_cast<unsigned int>(std::clamp(fraction, 0.0f, 1.0f) * length);
	};
	const unsigned int left = edge(window[0], size.width) & ~7u;
	const unsigned int top = edge(window[1], size.height) & ~7u;
	const unsigned int right = edge(window[0] + window[2], size.width);
	const unsigned int bottom = edge(window[1] + window[3], size.height);
	const uint8_t *data = in.planes()[0].data();
	uint64_t energy = 0, light = 0;
	for (unsigned int y = top; y + 4 < bottom; y += 8) {
		const uint8_t *row = data + y * stride_;
		const uint8_t *below = row + 4 * stride_;
		for (unsigned int x = left; x + 4 < right; x += 8) {
			const unsigned int offset = x * 5 / 4 + focusGreenByte_;
			const int green = row[offset];
			const int horizontal = std::max(std::abs(green - row[offset + 5]) - 3, 0);
			const int vertical = std::max(std::abs(green - below[offset]) - 3, 0);
			energy += horizontal * horizontal + vertical * vertical;
			light += green;
		}
	}

	return light ? energy * 1024 / light : 0;
}

/**
 * \brief Calculate statistics for a frame in one go
 * \param[in] frame The frame number
 * \param[in] bufferId ID of the statistics buffer
 * \param[in] input The frame to process
 * \param[in] inputSize Size of the BGGR RAW10 frame
 * \param[in] tiledAwb Enable tiled white balance statistics
 * \param[in] measureFocus Enable contrast autofocus statistics
 * \param[in] focusWindow Contrast autofocus region, as fractions of the frame
 *
 * This may only be called after a successful setWindow() call.
 */
/**
 * \brief Apply the debayer's lens shading mesh to the statistics
 * \param[in] params The debayer parameters of the frame
 * \param[in] frameSize The size of the frame the mesh spans
 *
 * Without it (or for formats other than 10-bit packed Bayer) the statistics
 * describe the raw frame.
 */
void SwStatsCpu::setLsc(const DebayerParams &params, const Size &frameSize)
{
	const bool supported = stats0_ == &SwStatsCpu::statsBGGR10PLine0 ||
			       stats0_ == &SwStatsCpu::statsGBRG10PLine0;
	if (!supported || params.lscRange <= 0.0f) {
		lscActive_ = false;
		lscR_ = lscG_ = lscB_ = nullptr;
		return;
	}

	lscFrameSize_ = frameSize;
	/* The debayer's black level is normalised to the 8-bit sample range. */
	for (unsigned int c = 0; c < 3; c++)
		lscBlack_[c] = static_cast<unsigned int>(std::lround(params.blackLevel[c] * 255.0f));
	if (!lscActive_ || params.lscRevision != lscRevision_) {
		constexpr unsigned int nodes = DebayerParams::kLscWidth * DebayerParams::kLscHeight;
		for (unsigned int i = 0; i < nodes; i++)
			for (unsigned int c = 0; c < 3; c++)
				lscGains_[c][i] = 1.0f + params.lscMesh[i * 4 + c] / 255.0f * params.lscRange;
		lscRevision_ = params.lscRevision;
	}
	lscActive_ = true;
}

float SwStatsCpu::lscGainAt(unsigned int channel, float u, float v) const
{
	constexpr unsigned int w = DebayerParams::kLscWidth;
	constexpr unsigned int h = DebayerParams::kLscHeight;
	const float fx = std::clamp(u, 0.0f, 1.0f) * (w - 1);
	const float fy = std::clamp(v, 0.0f, 1.0f) * (h - 1);
	const unsigned int x0 = std::min<unsigned int>(fx, w - 2);
	const unsigned int y0 = std::min<unsigned int>(fy, h - 2);
	const float tx = fx - x0, ty = fy - y0;
	const auto &m = lscGains_[channel];
	return m[y0 * w + x0] * (1 - tx) * (1 - ty) + m[y0 * w + x0 + 1] * tx * (1 - ty) +
	       m[(y0 + 1) * w + x0] * (1 - tx) * ty + m[(y0 + 1) * w + x0 + 1] * tx * ty;
}

void SwStatsCpu::prepareLscLine(unsigned int y)
{
	/* The 10-bit packed line functions sample every other 2x2 block: 4 pixels apart. */
	const unsigned int samples = (window_.width + 3) / 4 + 1;
	lscLineR_.resize(samples);
	lscLineG_.resize(samples);
	lscLineB_.resize(samples);

	const float v = lscFrameSize_.height > 1 ? static_cast<float>(y) / (lscFrameSize_.height - 1) : 0.5f;
	for (unsigned int k = 0; k < samples; k++) {
		const unsigned int x = window_.x + 4 * k + 1;
		const float u = lscFrameSize_.width > 1 ? static_cast<float>(x) / (lscFrameSize_.width - 1) : 0.5f;
		lscLineR_[k] = static_cast<uint16_t>(std::lround(lscGainAt(0, u, v) * 256.0f));
		lscLineG_[k] = static_cast<uint16_t>(std::lround(lscGainAt(1, u, v) * 256.0f));
		lscLineB_[k] = static_cast<uint16_t>(std::lround(lscGainAt(2, u, v) * 256.0f));
	}
	lscR_ = lscLineR_.data();
	lscG_ = lscLineG_.data();
	lscB_ = lscLineB_.data();
}

void SwStatsCpu::processFrame(uint32_t frame, uint32_t bufferId, MappedFrameBuffer &input,
			      Size inputSize, bool tiledAwb, bool measureFocus,
			      const std::array<float, 4> &focusWindow)
{
	if (frame % kStatPerNumFrames) {
		finishFrame(frame, bufferId);
		return;
	}

	bench_.startFrame();
	startFrame(frame);
	(this->*processFrame_)(input);
	if (tiledAwb && (stats0_ == &SwStatsCpu::statsBGGR10PLine0 ||
			 stats0_ == &SwStatsCpu::statsGBRG10PLine0))
		processAwbTiles(input, inputSize);
	if (measureFocus)
		sharedStats_->focusFoM = this->measureFocus(input, inputSize, focusWindow);
	finishFrame(frame, bufferId);
	bench_.finishFrame();
}

} /* namespace libcamera */
