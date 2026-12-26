/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/vehiclemini.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace vehicle_mini
{

namespace
{

// the miniatures drawn by hand: 30 rows, 5.83 pixels for a metre (the median of those of the game data), the lowest row the rail
constexpr double handDrawnRows{30.0};
constexpr double handDrawnScale{5.83};

float toLinear(std::uint8_t const Value)
{
	static auto const table{[]() {
		std::array<float, 256> values{};
		for (std::size_t idx = 0; idx < values.size(); ++idx)
		{
			auto const value{static_cast<float>(idx) / 255.f};
			values[idx] = value <= 0.04045f ? value / 12.92f : std::pow((value + 0.055f) / 1.055f, 2.4f);
		}
		return values;
	}()};
	return table[Value];
}

std::uint8_t toByte(float const Value)
{
	return static_cast<std::uint8_t>(std::lround(std::clamp(Value, 0.f, 1.f) * 255.f));
}

std::uint8_t toSrgb(float const Value)
{
	auto const value{std::clamp(Value, 0.f, 1.f)};
	return toByte(value <= 0.0031308f ? value * 12.92f : 1.055f * std::pow(value, 1.f / 2.4f) - 0.055f);
}

// one pixel of the result: the mean of its samples, each weighted by its alpha
std::array<std::uint8_t, 4> resolvePixel(std::span<std::uint8_t const> const Colours, std::span<float const> const Alpha, glm::ivec2 const Pixel, int const Width, int const Samples)
{
	glm::vec3 colour{0.f};
	float covered{0.f};
	auto const stride{static_cast<std::size_t>(Width) * Samples};
	for (int y = 0; y < Samples; ++y)
	{
		for (int x = 0; x < Samples; ++x)
		{
			auto const sample{(static_cast<std::size_t>(Pixel.y) * Samples + y) * stride + static_cast<std::size_t>(Pixel.x) * Samples + x};
			auto const alpha{Alpha[sample]};
			colour += alpha * glm::vec3{toLinear(Colours[sample * 4]), toLinear(Colours[sample * 4 + 1]), toLinear(Colours[sample * 4 + 2])};
			covered += alpha;
		}
	}
	auto const alpha{toByte(covered / static_cast<float>(Samples * Samples))};
	if (alpha == 0)
		return {};
	colour /= covered;
	return {toSrgb(colour.r), toSrgb(colour.g), toSrgb(colour.b), alpha};
}

// the mean colour of the neighbours of the pixel which have one; false when none has
bool colourOfNeighbours(std::span<std::uint8_t const> const Image, std::vector<bool> const &Coloured, glm::ivec2 const Size, glm::ivec2 const Pixel, std::array<std::uint8_t, 3> &Colour)
{
	glm::ivec3 sum{0};
	int count{0};
	for (int y = std::max(0, Pixel.y - 1); y <= std::min(Size.y - 1, Pixel.y + 1); ++y)
	{
		for (int x = std::max(0, Pixel.x - 1); x <= std::min(Size.x - 1, Pixel.x + 1); ++x)
		{
			auto const idx{static_cast<std::size_t>(y) * Size.x + x};
			if (false == Coloured[idx])
				continue;
			sum += glm::ivec3{Image[idx * 4], Image[idx * 4 + 1], Image[idx * 4 + 2]};
			++count;
		}
	}
	if (count == 0)
		return false;
	Colour = {static_cast<std::uint8_t>(sum.r / count), static_cast<std::uint8_t>(sum.g / count), static_cast<std::uint8_t>(sum.b / count)};
	return true;
}

// the colours carried a few pixels out of the vehicle, a row of pixels at a time; the alpha stays
void bleedColours(std::vector<std::uint8_t> &Image, glm::ivec2 const Size)
{
	constexpr int reach{8};
	std::vector<bool> coloured(static_cast<std::size_t>(Size.x) * Size.y);
	for (std::size_t idx = 0; idx < coloured.size(); ++idx)
		coloured[idx] = Image[idx * 4 + 3] != 0;
	for (int step = 0; step < reach; ++step)
	{
		auto const before{coloured};
		for (std::size_t idx = 0; idx < before.size(); ++idx)
		{
			std::array<std::uint8_t, 3> colour{};
			glm::ivec2 const pixel{static_cast<int>(idx % Size.x), static_cast<int>(idx / Size.x)};
			if (before[idx] || false == colourOfNeighbours(Image, before, Size, pixel, colour))
				continue;
			std::ranges::copy(colour, Image.begin() + static_cast<std::ptrdiff_t>(idx * 4));
			coloured[idx] = true;
		}
	}
}

void put(std::vector<std::uint8_t> &Output, std::uint32_t const Value, int const Bytes)
{
	for (int byte = 0; byte < Bytes; ++byte)
		Output.push_back(static_cast<std::uint8_t>((Value >> (8 * byte)) & 0xffu));
}

} // namespace

Frame MakeFrame(double const Length, double const Top, bool const ToScale, int const Height)
{
	// a row for the rail and a free one over the vehicle
	auto const fitted{std::max(Top, 0.1) * handDrawnRows / (handDrawnRows - 2.0)};
	auto const metres{ToScale ? std::max(handDrawnRows / handDrawnScale, fitted) : fitted};
	Frame frame;
	frame.metresPerPixel = metres / Height;
	frame.size = {std::max(1, static_cast<int>(std::lround(Length / frame.metresPerPixel))), Height};
	frame.bottom = -metres / handDrawnRows;
	return frame;
}

std::vector<float> SplitAlpha(std::vector<float> &Black, std::span<float const> const White)
{
	std::vector<float> alpha(Black.size() / 4);
	for (std::size_t idx = 0; idx < alpha.size(); ++idx)
	{
		// what shows of the background: all of it where there's nothing, none of it behind something opaque
		auto background{0.f};
		for (std::size_t channel = 0; channel < 3; ++channel)
			background += (White[idx * 4 + channel] - Black[idx * 4 + channel]) / 3.f;
		auto const covered{std::clamp(1.f - background, 0.f, 1.f)};
		// less than the images can hold, and a value which isn't a number
		auto const kept{covered >= 1.f / 512.f};
		alpha[idx] = kept ? covered : 0.f;
		for (std::size_t channel = 0; channel < 3; ++channel)
			Black[idx * 4 + channel] = kept ? Black[idx * 4 + channel] / covered : 0.f;
	}
	return alpha;
}

std::vector<std::uint8_t> Resolve(std::span<std::uint8_t const> const Colours, std::span<float const> const Alpha, glm::ivec2 const Size, int const Samples)
{
	std::vector<std::uint8_t> image(static_cast<std::size_t>(Size.x) * Size.y * 4);
	for (int y = 0; y < Size.y; ++y)
	{
		for (int x = 0; x < Size.x; ++x)
		{
			auto const pixel{resolvePixel(Colours, Alpha, {x, y}, Size.x, Samples)};
			std::ranges::copy(pixel, image.begin() + (static_cast<std::ptrdiff_t>(y) * Size.x + x) * 4);
		}
	}
	bleedColours(image, Size);
	return image;
}

std::vector<std::uint8_t> EncodeBmp(std::span<std::uint8_t const> const Image, glm::ivec2 const Size)
{
	constexpr std::uint32_t fileHeader{14};
	constexpr std::uint32_t infoHeader{108}; // BITMAPV4HEADER, the first one to have the mask of the alpha
	constexpr std::uint32_t bitFields{3};
	constexpr std::uint32_t sRgb{0x73524742};
	auto const bytes{static_cast<std::uint32_t>(Image.size())};
	std::vector<std::uint8_t> file;
	file.reserve(fileHeader + infoHeader + Image.size());
	put(file, 0x4d42, 2); // BM
	put(file, fileHeader + infoHeader + bytes, 4);
	put(file, 0, 4);
	put(file, fileHeader + infoHeader, 4);
	put(file, infoHeader, 4);
	put(file, static_cast<std::uint32_t>(Size.x), 4);
	put(file, static_cast<std::uint32_t>(Size.y), 4); // above 0: the bottom row first
	put(file, 1, 2);
	put(file, 32, 2);
	put(file, bitFields, 4);
	put(file, bytes, 4);
	put(file, 0, 4); // pixels per metre
	put(file, 0, 4);
	put(file, 0, 4); // no palette
	put(file, 0, 4);
	put(file, 0x00ff0000, 4);
	put(file, 0x0000ff00, 4);
	put(file, 0x000000ff, 4);
	put(file, 0xff000000, 4);
	put(file, sRgb, 4);
	file.resize(fileHeader + infoHeader); // the end points and the gammas, of no use for srgb
	for (std::size_t idx = 0; idx + 3 < Image.size(); idx += 4)
		file.insert(file.end(), {Image[idx + 2], Image[idx + 1], Image[idx], Image[idx + 3]});
	return file;
}

} // namespace vehicle_mini
