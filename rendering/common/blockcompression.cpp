/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/blockcompression.h"
#include "rendering/common/bc7encoder.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <limits>
#include <utility>

namespace gfx
{

namespace
{

struct Colour
{
	float r{0.f};
	float g{0.f};
	float b{0.f};
};

Colour operator+(Colour const &Left, Colour const &Right)
{
	return {Left.r + Right.r, Left.g + Right.g, Left.b + Right.b};
}

Colour operator-(Colour const &Left, Colour const &Right)
{
	return {Left.r - Right.r, Left.g - Right.g, Left.b - Right.b};
}

Colour operator*(Colour const &Left, float const Right)
{
	return {Left.r * Right, Left.g * Right, Left.b * Right};
}

float dot(Colour const &Left, Colour const &Right)
{
	return Left.r * Right.r + Left.g * Right.g + Left.b * Right.b;
}

Colour colourOf(std::array<std::uint8_t, 4> const &Texel)
{
	return {static_cast<float>(Texel[0]), static_cast<float>(Texel[1]), static_cast<float>(Texel[2])};
}

// a colour of 5, 6 and 5 bits, as the endpoints of bc1 keep it
std::uint16_t pack565(Colour const &Value)
{
	auto const quantize = [](float const Channel, int const Levels) {
		return static_cast<std::uint16_t>(std::clamp(static_cast<int>(std::lround(Channel * static_cast<float>(Levels) / 255.f)), 0, Levels));
	};
	return static_cast<std::uint16_t>((quantize(Value.r, 31) << 11) | (quantize(Value.g, 63) << 5) | quantize(Value.b, 31));
}

// the 8 bit channels of a colour of 5, 6 and 5 bits, as the decoders expand them
std::array<int, 3> unpack565(std::uint16_t const Value)
{
	auto const red{(Value >> 11) & 31};
	auto const green{(Value >> 5) & 63};
	auto const blue{Value & 31};
	return {(red << 3) | (red >> 2), (green << 2) | (green >> 4), (blue << 3) | (blue >> 2)};
}

// the 4 colours of a bc1 block of 4 colours
std::array<std::array<int, 3>, 4> paletteOf(std::uint16_t const First, std::uint16_t const Second)
{
	auto const first{unpack565(First)};
	auto const second{unpack565(Second)};
	std::array<std::array<int, 3>, 4> palette{};
	palette[0] = first;
	palette[1] = second;
	for (std::size_t channel = 0; channel < 3; ++channel)
	{
		palette[2][channel] = (2 * first[channel] + second[channel]) / 3;
		palette[3][channel] = (first[channel] + 2 * second[channel]) / 3;
	}
	return palette;
}

// the endpoints of a block and the index of the palette of each texel, with the error they leave
struct ColourFit
{
	std::uint16_t first{0};
	std::uint16_t second{0};
	std::array<std::uint8_t, 16> indices{};
	long long error{std::numeric_limits<long long>::max()};
};

// the nearest colour of the palette for each texel
ColourFit fitIndices(TexelBlock const &Texels, std::uint16_t const First, std::uint16_t const Second)
{
	ColourFit fit;
	fit.first = First;
	fit.second = Second;
	fit.error = 0;
	auto const palette{paletteOf(First, Second)};
	for (std::size_t texel = 0; texel < Texels.size(); ++texel)
	{
		auto best{std::numeric_limits<int>::max()};
		for (std::size_t entry = 0; entry < palette.size(); ++entry)
		{
			auto distance{0};
			for (std::size_t channel = 0; channel < 3; ++channel)
			{
				auto const difference{static_cast<int>(Texels[texel][channel]) - palette[entry][channel]};
				distance += difference * difference;
			}
			if (distance < best)
			{
				best = distance;
				fit.indices[texel] = static_cast<std::uint8_t>(entry);
			}
		}
		fit.error += best;
	}
	return fit;
}

// the direction the colours of the block spread along the most: the principal axis of their covariance
Colour principalAxis(TexelBlock const &Texels, Colour const &Mean)
{
	std::array<float, 6> covariance{}; // rr, rg, rb, gg, gb, bb
	for (auto const &texel : Texels)
	{
		auto const offset{colourOf(texel) - Mean};
		covariance[0] += offset.r * offset.r;
		covariance[1] += offset.r * offset.g;
		covariance[2] += offset.r * offset.b;
		covariance[3] += offset.g * offset.g;
		covariance[4] += offset.g * offset.b;
		covariance[5] += offset.b * offset.b;
	}
	// the power iteration starts from the column of the channel which varies the most: never at a right angle to the spread, as a
	// fixed start can be (red against green is at a right angle to the grey axis)
	std::array<Colour, 3> const columns{Colour{covariance[0], covariance[1], covariance[2]}, Colour{covariance[1], covariance[3], covariance[4]},
	                                    Colour{covariance[2], covariance[4], covariance[5]}};
	auto axis{columns[0]};
	if ((covariance[3] >= covariance[0]) && (covariance[3] >= covariance[5]))
	{
		axis = columns[1];
	}
	else if ((covariance[5] >= covariance[0]) && (covariance[5] >= covariance[3]))
	{
		axis = columns[2];
	}
	for (int iteration = 0; iteration < 8; ++iteration)
	{
		Colour const next{covariance[0] * axis.r + covariance[1] * axis.g + covariance[2] * axis.b, covariance[1] * axis.r + covariance[3] * axis.g + covariance[4] * axis.b,
		                  covariance[2] * axis.r + covariance[4] * axis.g + covariance[5] * axis.b};
		auto const length{std::max({std::abs(next.r), std::abs(next.g), std::abs(next.b)})};
		if (length < 1e-6f)
		{
			break;
		}
		axis = next * (1.f / length);
	}
	return axis;
}

// the endpoints which fit the texels best for the palette entries they were given (least squares), quantized
ColourFit refined(TexelBlock const &Texels, ColourFit const &Fit)
{
	// the share of the first endpoint in each entry of the palette
	constexpr std::array<float, 4> weights{1.f, 0.f, 2.f / 3.f, 1.f / 3.f};
	auto aa{0.f};
	auto ab{0.f};
	auto bb{0.f};
	Colour ax;
	Colour bx;
	for (std::size_t texel = 0; texel < Texels.size(); ++texel)
	{
		auto const a{weights[Fit.indices[texel]]};
		auto const b{1.f - a};
		auto const colour{colourOf(Texels[texel])};
		aa += a * a;
		ab += a * b;
		bb += b * b;
		ax = ax + colour * a;
		bx = bx + colour * b;
	}
	auto const determinant{aa * bb - ab * ab};
	if (std::abs(determinant) < 1e-6f)
	{
		return Fit;
	}
	auto const first{(ax * bb - bx * ab) * (1.f / determinant)};
	auto const second{(bx * aa - ax * ab) * (1.f / determinant)};
	auto candidate{fitIndices(Texels, pack565(first), pack565(second))};
	return (candidate.error < Fit.error ? candidate : Fit);
}

// the block written with its first endpoint the larger one, which makes it a block of 4 colours
std::array<std::uint8_t, 8> written(ColourFit const &Fit)
{
	auto first{Fit.first};
	auto second{Fit.second};
	auto indices{Fit.indices};
	if (first < second)
	{
		std::swap(first, second);
		for (auto &index : indices)
		{
			// 0 and 1, 2 and 3 swap with the endpoints
			index = static_cast<std::uint8_t>(index ^ 1u);
		}
	}
	else if (first == second)
	{
		// a block of 3 colours: the first endpoint for each texel, the 4th entry would be transparent
		indices.fill(0);
	}
	std::uint32_t packed{0};
	for (std::size_t texel = 0; texel < indices.size(); ++texel)
	{
		packed |= static_cast<std::uint32_t>(indices[texel]) << (2 * texel);
	}
	return {static_cast<std::uint8_t>(first & 0xff),   static_cast<std::uint8_t>(first >> 8),           static_cast<std::uint8_t>(second & 0xff),
	        static_cast<std::uint8_t>(second >> 8),    static_cast<std::uint8_t>(packed & 0xff),        static_cast<std::uint8_t>((packed >> 8) & 0xff),
	        static_cast<std::uint8_t>((packed >> 16) & 0xff), static_cast<std::uint8_t>((packed >> 24) & 0xff)};
}

// the texel of an image at a place clamped to its size, as rgba
std::array<std::uint8_t, 4> texelAt(CompressionSource const &Source, std::span<std::uint8_t const> const Texels, std::uint32_t const Width, std::uint32_t const Height, std::uint32_t X, std::uint32_t Y)
{
	X = std::min(X, Width - 1);
	Y = std::min(Y, Height - 1);
	auto const offset{(static_cast<std::size_t>(Y) * Width + X) * 4};
	if (Source.order == TexelOrder::bgra)
	{
		return {Texels[offset + 2], Texels[offset + 1], Texels[offset + 0], Texels[offset + 3]};
	}
	return {Texels[offset + 0], Texels[offset + 1], Texels[offset + 2], Texels[offset + 3]};
}

// the colour channels of srgb bytes in linear light, and back
struct SrgbTables
{
	std::array<float, 256> linear{};
	std::array<std::uint8_t, 4096> encoded{};

	SrgbTables()
	{
		for (std::size_t value = 0; value < linear.size(); ++value)
		{
			auto const channel{static_cast<float>(value) / 255.f};
			linear[value] = (channel <= 0.04045f ? channel / 12.92f : std::pow((channel + 0.055f) / 1.055f, 2.4f));
		}
		for (std::size_t value = 0; value < encoded.size(); ++value)
		{
			auto const channel{static_cast<float>(value) / static_cast<float>(encoded.size() - 1)};
			auto const srgb{(channel <= 0.0031308f ? channel * 12.92f : 1.055f * std::pow(channel, 1.f / 2.4f) - 0.055f)};
			encoded[value] = static_cast<std::uint8_t>(std::clamp(std::lround(srgb * 255.f), 0L, 255L));
		}
	}

	std::uint8_t encode(float const Linear) const
	{
		auto const index{std::clamp(std::lround(Linear * static_cast<float>(encoded.size() - 1)), 0L, static_cast<long>(encoded.size() - 1))};
		return encoded[static_cast<std::size_t>(index)];
	}
};

SrgbTables const &srgbTables()
{
	static SrgbTables const tables;
	return tables;
}

// the texel of the next mipmap at X, Y: the average of the 2x2 texels of the level under it (clamped at its edges)
std::array<std::uint8_t, 4> averaged(std::span<std::uint8_t const> const Level, std::uint32_t const Width, std::uint32_t const Height, std::uint32_t const X, std::uint32_t const Y, bool const Srgb)
{
	auto const &tables{srgbTables()};
	std::array<float, 4> sum{};
	for (std::uint32_t dy = 0; dy < 2; ++dy)
	{
		for (std::uint32_t dx = 0; dx < 2; ++dx)
		{
			auto const offset{(static_cast<std::size_t>(std::min(Y * 2 + dy, Height - 1)) * Width + std::min(X * 2 + dx, Width - 1)) * 4};
			for (std::size_t channel = 0; channel < 3; ++channel)
			{
				sum[channel] += (Srgb ? tables.linear[Level[offset + channel]] : static_cast<float>(Level[offset + channel]));
			}
			sum[3] += static_cast<float>(Level[offset + 3]);
		}
	}
	std::array<std::uint8_t, 4> result{};
	for (std::size_t channel = 0; channel < 3; ++channel)
	{
		result[channel] = (Srgb ? tables.encode(sum[channel] * 0.25f) : static_cast<std::uint8_t>(std::lround(sum[channel] * 0.25f)));
	}
	result[3] = static_cast<std::uint8_t>(std::lround(sum[3] * 0.25f));
	return result;
}

// the next mipmap of a level, half its size rounded down (at least 1), the channels in the order of the level
std::vector<std::uint8_t> nextMipmap(std::span<std::uint8_t const> const Level, std::uint32_t const Width, std::uint32_t const Height, bool const Srgb)
{
	auto const width{std::max(Width / 2, 1u)};
	auto const height{std::max(Height / 2, 1u)};
	std::vector<std::uint8_t> result(static_cast<std::size_t>(width) * height * 4);
	for (std::uint32_t y = 0; y < height; ++y)
	{
		for (std::uint32_t x = 0; x < width; ++x)
		{
			auto const texel{averaged(Level, Width, Height, x, y, Srgb)};
			std::ranges::copy(texel, result.begin() + static_cast<std::ptrdiff_t>((static_cast<std::size_t>(y) * width + x) * 4));
		}
	}
	return result;
}

bool isCancelled(CompressionSource const &Source)
{
	return (Source.cancelled != nullptr) && Source.cancelled->load();
}

// compresses one level into the blocks of the format, appended to Output
void compressLevel(CompressionSource const &Source, std::span<std::uint8_t const> const Level, std::uint32_t const Width, std::uint32_t const Height, std::vector<std::uint8_t> &Output)
{
	auto const blocksWide{(Width + 3) / 4};
	auto const blocksHigh{(Height + 3) / 4};
	TexelBlock block{};
	for (std::uint32_t row = 0; (row < blocksHigh) && (false == isCancelled(Source)); ++row)
	{
		for (std::uint32_t column = 0; column < blocksWide; ++column)
		{
			for (std::uint32_t texel = 0; texel < 16; ++texel)
			{
				block[texel] = texelAt(Source, Level, Width, Height, column * 4 + texel % 4, row * 4 + texel / 4);
			}
			if (Source.format == BlockFormat::bc7)
			{
				std::ranges::copy(EncodeBc7Block(block), std::back_inserter(Output));
				continue;
			}
			if (Source.format == BlockFormat::bc3)
			{
				std::ranges::copy(EncodeAlphaBlock(block), std::back_inserter(Output));
			}
			std::ranges::copy(EncodeBc1Block(block), std::back_inserter(Output));
		}
	}
}

// the bytes of the blocks of an image of the size in the format
std::size_t compressedSize(std::uint32_t const Width, std::uint32_t const Height, BlockFormat const Format)
{
	return static_cast<std::size_t>((Width + 3) / 4) * ((Height + 3) / 4) * (Format == BlockFormat::bc1 ? 8 : 16);
}

// the bytes of the blocks of an image and all of its mipmaps
std::size_t chainSize(std::uint32_t Width, std::uint32_t Height, BlockFormat const Format)
{
	auto total{compressedSize(Width, Height, Format)};
	while ((Width > 1) || (Height > 1))
	{
		Width = std::max(Width / 2, 1u);
		Height = std::max(Height / 2, 1u);
		total += compressedSize(Width, Height, Format);
	}
	return total;
}

} // namespace

std::array<std::uint8_t, 8> EncodeBc1Block(TexelBlock const &Texels)
{
	auto const sameColour = [&Texels](std::array<std::uint8_t, 4> const &Texel) {
		return (Texel[0] == Texels[0][0]) && (Texel[1] == Texels[0][1]) && (Texel[2] == Texels[0][2]);
	};
	if (std::ranges::all_of(Texels, sameColour))
	{
		// a block of a single colour, the common case of the flat parts of the textures
		auto const colour{pack565(colourOf(Texels[0]))};
		return written(fitIndices(Texels, colour, colour));
	}
	Colour mean;
	for (auto const &texel : Texels)
	{
		mean = mean + colourOf(texel);
	}
	mean = mean * (1.f / static_cast<float>(Texels.size()));
	auto const axis{principalAxis(Texels, mean)};
	// the texels farthest apart along the axis, moved in a little towards each other: the ends of the line are rarely hit exactly
	auto lowest{std::numeric_limits<float>::max()};
	auto highest{std::numeric_limits<float>::lowest()};
	Colour low;
	Colour high;
	for (auto const &texel : Texels)
	{
		auto const colour{colourOf(texel)};
		auto const along{dot(colour - mean, axis)};
		if (along < lowest)
		{
			lowest = along;
			low = colour;
		}
		if (along > highest)
		{
			highest = along;
			high = colour;
		}
	}
	auto const inset{(high - low) * (1.f / 16.f)};
	auto fit{fitIndices(Texels, pack565(high - inset), pack565(low + inset))};
	fit = refined(Texels, fit);
	return written(fit);
}

std::array<std::uint8_t, 8> EncodeAlphaBlock(TexelBlock const &Texels)
{
	auto highest{0};
	auto lowest{255};
	for (auto const &texel : Texels)
	{
		highest = std::max<int>(highest, texel[3]);
		lowest = std::min<int>(lowest, texel[3]);
	}
	std::array<std::uint8_t, 8> block{static_cast<std::uint8_t>(highest), static_cast<std::uint8_t>(lowest), 0, 0, 0, 0, 0, 0};
	if (highest == lowest)
	{
		// every texel the first value
		return block;
	}
	// 8 values: the two ends, and 6 between them
	std::array<int, 8> values{highest, lowest};
	for (int index = 2; index < 8; ++index)
	{
		values[static_cast<std::size_t>(index)] = ((8 - index) * highest + (index - 1) * lowest) / 7;
	}
	std::uint64_t packed{0};
	for (std::size_t texel = 0; texel < Texels.size(); ++texel)
	{
		auto best{std::numeric_limits<int>::max()};
		std::uint64_t chosen{0};
		for (std::size_t index = 0; index < values.size(); ++index)
		{
			auto const distance{std::abs(values[index] - Texels[texel][3])};
			if (distance < best)
			{
				best = distance;
				chosen = index;
			}
		}
		packed |= chosen << (3 * texel);
	}
	for (std::size_t byte = 0; byte < 6; ++byte)
	{
		block[2 + byte] = static_cast<std::uint8_t>((packed >> (8 * byte)) & 0xff);
	}
	return block;
}

bool TexelsOpaque(std::span<std::uint8_t const> const Texels)
{
	for (std::size_t offset = 3; offset < Texels.size(); offset += 4)
	{
		if (Texels[offset] != 255)
		{
			return false;
		}
	}
	return true;
}

CompressedImage CompressWithMipmaps(CompressionSource const &Source)
{
	CompressedImage result;
	if ((Source.width == 0) || (Source.height == 0) || (Source.texels.size() < static_cast<std::size_t>(Source.width) * Source.height * 4))
	{
		return result;
	}
	result.data.reserve(chainSize(Source.width, Source.height, Source.format));

	auto width{Source.width};
	auto height{Source.height};
	std::vector<std::uint8_t> mipmap;
	std::span<std::uint8_t const> level{Source.texels};
	while (true)
	{
		compressLevel(Source, level, width, height, result.data);
		if (isCancelled(Source))
		{
			return {};
		}
		++result.levels;
		if ((width == 1) && (height == 1))
		{
			break;
		}
		mipmap = nextMipmap(level, width, height, Source.srgb);
		level = mipmap;
		width = std::max(width / 2, 1u);
		height = std::max(height / 2, 1u);
	}
	return result;
}

} // namespace gfx
