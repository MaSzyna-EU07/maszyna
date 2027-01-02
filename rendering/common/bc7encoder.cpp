/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/bc7encoder.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <span>
#include <utility>

namespace gfx
{

namespace
{

using Values = std::array<float, 4>;
using Points = std::array<Values, 16>;
using Ends = std::array<std::array<int, 4>, 2>; // as the block keeps them
using Indices = std::array<std::uint8_t, 16>;

// how far along the line from one end to the other each index is, of 64
constexpr std::array<int, 4> weights2{0, 21, 43, 64};
constexpr std::array<int, 16> weights4{0, 4, 9, 13, 17, 21, 26, 30, 34, 38, 43, 47, 51, 55, 60, 64};

// under it, the squares of the errors of all the values of a block together, mode 5 isn't tried: an error of 1 in every other value
constexpr int closeEnough{32};

constexpr int interpolated(int const First, int const Second, int const Weight)
{
	return ((64 - Weight) * First + Weight * Second + 32) >> 6;
}

// writes the fields of a block one after another, the lowest bit first
class BitWriter
{
  public:
	void Put(std::uint32_t const Value, int const Bits)
	{
		for (int bit = 0; bit < Bits; ++bit)
		{
			halves[static_cast<std::size_t>(position / 64)] |= static_cast<std::uint64_t>((Value >> bit) & 1u) << (position % 64);
			++position;
		}
	}
	std::array<std::uint8_t, 16> Block() const
	{
		std::array<std::uint8_t, 16> block{};
		for (std::size_t index = 0; index < block.size(); ++index)
		{
			block[index] = static_cast<std::uint8_t>(halves[index / 8] >> (index % 8 * 8));
		}
		return block;
	}

  private:
	std::array<std::uint64_t, 2> halves{};
	int position{0};
};

// a line through the values: a point of it and its direction
struct Line
{
	Values mean{};
	Values axis{};
};

// the line the values lie closest to, in the channels from First up to Last
Line fittedLine(Points const &Texels, std::size_t const First, std::size_t const Last)
{
	Line line;
	for (auto const &texel : Texels)
	{
		for (auto channel = First; channel < Last; ++channel)
		{
			line.mean[channel] += texel[channel] / 16.f;
		}
	}
	std::array<Values, 4> covariance{};
	for (auto const &texel : Texels)
	{
		for (auto row = First; row < Last; ++row)
		{
			for (auto column = First; column < Last; ++column)
			{
				covariance[row][column] += (texel[row] - line.mean[row]) * (texel[column] - line.mean[column]);
			}
		}
	}
	// the longest row is never at a right angle to the axis, as the grey one may be
	auto const length = [First, Last](Values const &Row) {
		auto sum{0.f};
		for (auto channel = First; channel < Last; ++channel)
		{
			sum += Row[channel] * Row[channel];
		}
		return sum;
	};
	line.axis = *std::ranges::max_element(covariance, {}, length);
	for (int step = 0; step < 6; ++step)
	{
		auto const size{std::sqrt(length(line.axis))};
		if (size < 1e-6f)
		{
			return line;
		}
		Values next{};
		for (auto row = First; row < Last; ++row)
		{
			for (auto column = First; column < Last; ++column)
			{
				next[row] += covariance[row][column] * line.axis[column] / size;
			}
		}
		line.axis = next;
	}
	auto const size{std::sqrt(length(line.axis))};
	for (auto &value : line.axis)
	{
		value = (size > 1e-6f ? value / size : 0.f);
	}
	return line;
}

// the ends of the line, where the farthest of the values fall on it
std::array<Values, 2> lineEnds(Points const &Texels, Line const &Fitted, std::size_t const First, std::size_t const Last)
{
	auto lowest{std::numeric_limits<float>::max()};
	auto highest{std::numeric_limits<float>::lowest()};
	for (auto const &texel : Texels)
	{
		auto along{0.f};
		for (auto channel = First; channel < Last; ++channel)
		{
			along += (texel[channel] - Fitted.mean[channel]) * Fitted.axis[channel];
		}
		lowest = std::min(lowest, along);
		highest = std::max(highest, along);
	}
	std::array<Values, 2> ends{};
	for (auto channel = First; channel < Last; ++channel)
	{
		ends[0][channel] = std::clamp(Fitted.mean[channel] + lowest * Fitted.axis[channel], 0.f, 255.f);
		ends[1][channel] = std::clamp(Fitted.mean[channel] + highest * Fitted.axis[channel], 0.f, 255.f);
	}
	return ends;
}

// the ends which with the indices given come closest to the values (least squares). false when the indices are all the same
bool refinedEnds(Points const &Texels, Indices const &Steps, std::span<int const> const Weights, std::size_t const First, std::size_t const Last, std::array<Values, 2> &Result)
{
	auto aa{0.f};
	auto ab{0.f};
	auto bb{0.f};
	Values a{};
	Values b{};
	for (std::size_t texel = 0; texel < Texels.size(); ++texel)
	{
		auto const second{static_cast<float>(Weights[Steps[texel]]) / 64.f};
		auto const first{1.f - second};
		aa += first * first;
		ab += first * second;
		bb += second * second;
		for (auto channel = First; channel < Last; ++channel)
		{
			a[channel] += first * Texels[texel][channel];
			b[channel] += second * Texels[texel][channel];
		}
	}
	auto const determinant{aa * bb - ab * ab};
	if (std::abs(determinant) < 1e-4f)
	{
		return false;
	}
	for (auto channel = First; channel < Last; ++channel)
	{
		Result[0][channel] = std::clamp((a[channel] * bb - b[channel] * ab) / determinant, 0.f, 255.f);
		Result[1][channel] = std::clamp((b[channel] * aa - a[channel] * ab) / determinant, 0.f, 255.f);
	}
	return true;
}

// the index of each texel between two ends given at full precision, and the error of them all. the steps are even enough for the
// nearest one to be where the texel falls on the line
int chooseIndices(TexelBlock const &Texels, Ends const &Full, std::span<int const> const Weights, std::size_t const First, std::size_t const Last, Indices &Steps)
{
	std::array<std::array<int, 4>, 16> palette{};
	for (std::size_t step = 0; step < Weights.size(); ++step)
	{
		for (auto channel = First; channel < Last; ++channel)
		{
			palette[step][channel] = interpolated(Full[0][channel], Full[1][channel], Weights[step]);
		}
	}
	std::array<int, 4> direction{};
	int length{0};
	for (auto channel = First; channel < Last; ++channel)
	{
		direction[channel] = Full[1][channel] - Full[0][channel];
		length += direction[channel] * direction[channel];
	}
	auto const last{static_cast<int>(Weights.size()) - 1};
	auto const scale{length > 0 ? static_cast<float>(last) / static_cast<float>(length) : 0.f};
	int total{0};
	for (std::size_t texel = 0; texel < Texels.size(); ++texel)
	{
		int along{0};
		for (auto channel = First; channel < Last; ++channel)
		{
			along += (Texels[texel][channel] - Full[0][channel]) * direction[channel];
		}
		auto const step{std::clamp(static_cast<int>(static_cast<float>(along) * scale + 0.5f), 0, last)};
		Steps[texel] = static_cast<std::uint8_t>(step);
		for (auto channel = First; channel < Last; ++channel)
		{
			auto const difference{palette[static_cast<std::size_t>(step)][channel] - Texels[texel][channel]};
			total += difference * difference;
		}
	}
	return total;
}

// a block of mode 6: ends of 7 bits a channel and one bit more shared by the channels of each
struct WholeFit
{
	Ends ends{};
	std::array<int, 2> shared{};
	Indices steps{};
	int error{std::numeric_limits<int>::max()};
};

WholeFit wholeFit(TexelBlock const &Texels, std::array<Values, 2> const &Line)
{
	WholeFit best;
	for (int bits = 0; bits < 4; ++bits)
	{
		WholeFit fit;
		fit.shared = {bits & 1, bits >> 1};
		Ends full{};
		for (std::size_t end = 0; end < 2; ++end)
		{
			for (std::size_t channel = 0; channel < 4; ++channel)
			{
				fit.ends[end][channel] = std::clamp(static_cast<int>(std::lround((Line[end][channel] - static_cast<float>(fit.shared[end])) / 2.f)), 0, 127);
				full[end][channel] = fit.ends[end][channel] * 2 + fit.shared[end];
			}
		}
		fit.error = chooseIndices(Texels, full, weights4, 0, 4, fit.steps);
		if (fit.error < best.error)
		{
			best = fit;
		}
	}
	return best;
}

WholeFit wholeFit(TexelBlock const &Texels, Points const &Values4)
{
	auto ends{lineEnds(Values4, fittedLine(Values4, 0, 4), 0, 4)};
	auto best{wholeFit(Texels, ends)};
	for (int pass = 0; (pass < 2) && (best.error > 0) && refinedEnds(Values4, best.steps, weights4, 0, 4, ends); ++pass)
	{
		auto const fit{wholeFit(Texels, ends)};
		if (fit.error >= best.error)
		{
			break;
		}
		best = fit;
	}
	return best;
}

std::array<std::uint8_t, 16> written(WholeFit Fit)
{
	if (Fit.steps[0] > 7)
	{
		// the highest bit of the first index isn't kept, it's 0
		std::swap(Fit.ends[0], Fit.ends[1]);
		std::swap(Fit.shared[0], Fit.shared[1]);
		std::ranges::transform(Fit.steps, Fit.steps.begin(), [](std::uint8_t const Step) { return static_cast<std::uint8_t>(15 - Step); });
	}
	BitWriter writer;
	writer.Put(1u << 6, 7);
	for (std::size_t channel = 0; channel < 4; ++channel)
	{
		writer.Put(static_cast<std::uint32_t>(Fit.ends[0][channel]), 7);
		writer.Put(static_cast<std::uint32_t>(Fit.ends[1][channel]), 7);
	}
	writer.Put(static_cast<std::uint32_t>(Fit.shared[0]), 1);
	writer.Put(static_cast<std::uint32_t>(Fit.shared[1]), 1);
	for (std::size_t texel = 0; texel < 16; ++texel)
	{
		writer.Put(Fit.steps[texel], texel == 0 ? 3 : 4);
	}
	return writer.Block();
}

// a part of a block of mode 5, the three channels or the one: its ends as the block keeps them and the steps between them
struct PartFit
{
	Ends ends{};
	Indices steps{};
	int error{std::numeric_limits<int>::max()};
};

// Bits: of an end, 7 (the lowest bit repeats the highest one) or 8
PartFit partFit(TexelBlock const &Texels, std::array<Values, 2> const &Line, std::size_t const First, std::size_t const Last, int const Bits)
{
	PartFit fit;
	Ends full{};
	for (std::size_t end = 0; end < 2; ++end)
	{
		for (auto channel = First; channel < Last; ++channel)
		{
			auto const value{static_cast<int>(std::lround(Line[end][channel] * (Bits == 7 ? 127.f / 255.f : 1.f)))};
			fit.ends[end][channel] = value;
			full[end][channel] = (Bits == 7 ? (value << 1) | (value >> 6) : value);
		}
	}
	fit.error = chooseIndices(Texels, full, weights2, First, Last, fit.steps);
	return fit;
}

PartFit partFit(TexelBlock const &Texels, Points const &Values4, std::size_t const First, std::size_t const Last, int const Bits)
{
	auto ends{lineEnds(Values4, fittedLine(Values4, First, Last), First, Last)};
	auto best{partFit(Texels, ends, First, Last, Bits)};
	for (int pass = 0; (pass < 2) && (best.error > 0) && refinedEnds(Values4, best.steps, weights2, First, Last, ends); ++pass)
	{
		auto const fit{partFit(Texels, ends, First, Last, Bits)};
		if (fit.error >= best.error)
		{
			break;
		}
		best = fit;
	}
	return best;
}

// the highest bit of the first index isn't kept, it's 0
void orderEnds(PartFit &Fit)
{
	if (Fit.steps[0] > 1)
	{
		std::swap(Fit.ends[0], Fit.ends[1]);
		std::ranges::transform(Fit.steps, Fit.steps.begin(), [](std::uint8_t const Step) { return static_cast<std::uint8_t>(3 - Step); });
	}
}

void putSteps(BitWriter &Writer, Indices const &Steps)
{
	for (std::size_t texel = 0; texel < 16; ++texel)
	{
		Writer.Put(Steps[texel], texel == 0 ? 1 : 2);
	}
}

// Apart: the channel with a line of its own, written in the place of the alpha; 3: none changes places
std::array<std::uint8_t, 16> written(PartFit Colour, PartFit Alone, std::size_t const Apart)
{
	orderEnds(Colour);
	orderEnds(Alone);
	BitWriter writer;
	writer.Put(1u << 5, 6);
	writer.Put(Apart == 3 ? 0u : static_cast<std::uint32_t>(Apart) + 1u, 2);
	for (std::size_t channel = 0; channel < 3; ++channel)
	{
		writer.Put(static_cast<std::uint32_t>(Colour.ends[0][channel]), 7);
		writer.Put(static_cast<std::uint32_t>(Colour.ends[1][channel]), 7);
	}
	writer.Put(static_cast<std::uint32_t>(Alone.ends[0][3]), 8);
	writer.Put(static_cast<std::uint32_t>(Alone.ends[1][3]), 8);
	putSteps(writer, Colour.steps);
	putSteps(writer, Alone.steps);
	return writer.Block();
}

Points valuesOf(TexelBlock const &Texels)
{
	Points values{};
	for (std::size_t texel = 0; texel < Texels.size(); ++texel)
	{
		std::ranges::transform(Texels[texel], values[texel].begin(), [](std::uint8_t const Value) { return static_cast<float>(Value); });
	}
	return values;
}

} // namespace

std::array<std::uint8_t, 16> EncodeBc7Block(TexelBlock const &Texels)
{
	auto const whole{wholeFit(Texels, valuesOf(Texels))};
	if (whole.error <= closeEnough)
	{
		return written(whole);
	}
	auto best{whole.error};
	auto block{written(whole)};
	for (std::size_t apart = 0; apart < 4; ++apart)
	{
		auto turned{Texels};
		for (auto &texel : turned)
		{
			std::swap(texel[apart], texel[3]);
		}
		auto const values{valuesOf(turned)};
		auto const colour{partFit(turned, values, 0, 3, 7)};
		if (colour.error >= best)
		{
			continue;
		}
		if (auto const alone{partFit(turned, values, 3, 4, 8)}; colour.error + alone.error < best)
		{
			best = colour.error + alone.error;
			block = written(colour, alone, apart);
		}
	}
	return block;
}

} // namespace gfx
