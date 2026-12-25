/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/loadingconsist.h"

#include "utilities/utilities.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <span>
#include <sstream>

namespace
{

// the letter of the kind of the vehicles, as the launcher reads it (vehicles_bank::parse_category_entry())
LoadingDrive driveOf(char const category)
{
	switch (category)
	{
	case 'e':
	case 'z':
		return LoadingDrive::electric;
	case 's':
	case 'p':
	case 'a':
		return LoadingDrive::combustion;
	default:
		return LoadingDrive::none;
	}
}

std::string skinName(std::string_view const skin)
{
	auto result{ToLower(std::string{skin})};
	erase_extension(result);
	return result;
}

// a miniature being cut out of its background
class Cutting
{
  public:
	Cutting(std::vector<std::uint8_t> &picture, int const pictureWidth)
	    : rgba{picture}, width{pictureWidth}, height{static_cast<int>(picture.size() / 4) / pictureWidth}, background{picture[0], picture[1], picture[2]}, cut(picture.size() / 4, false)
	{
	}

	void Run()
	{
		measureBackground();
		cutFromEdges();
		cutClosedOff();
		cutSpecks();
		blendEdges();
		bleedColours();
	}

  private:
	static constexpr std::array<std::array<int, 2>, 4> sides{{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}};

	std::size_t indexOf(int const x, int const y) const { return static_cast<std::size_t>(y) * static_cast<std::size_t>(width) + static_cast<std::size_t>(x); }
	bool isInside(int const x, int const y) const { return x >= 0 && x < width && y >= 0 && y < height; }

	// how far the colour of the pixel is from the background
	int distance(std::size_t const pixel) const
	{
		auto result{0};
		for (std::size_t channel{0}; channel < background.size(); ++channel)
			result = std::max(result, std::abs(rgba[pixel * 4 + channel] - background[channel]));
		return result;
	}

	bool touchesCut(int const x, int const y) const
	{
		return std::ranges::any_of(sides, [this, x, y](auto const &side) { return isInside(x + side[0], y + side[1]) && cut[indexOf(x + side[0], y + side[1])]; });
	}

	// how even the background is, by the row over the vehicle. as little as it may be: a roof is often painted in a colour close to it
	void measureBackground()
	{
		constexpr int most{14};
		for (int x{0}; x < width; ++x)
		{
			if (auto const uneven{distance(indexOf(x, 0)) + 3}; uneven <= most)
				tolerance = std::max(tolerance, uneven);
		}
	}

	// the background reached from the edges: the same colour inside of a vehicle stays, many are painted in one like it
	void cutFromEdges()
	{
		std::vector<std::array<int, 2>> waiting;
		for (int x{0}; x < width; ++x)
			waiting.push_back(std::array{x, 0});
		for (int y{0}; y < height; ++y)
		{
			waiting.push_back(std::array{0, y});
			waiting.push_back(std::array{width - 1, y});
		}
		while (false == waiting.empty())
		{
			auto const [x, y]{waiting.back()};
			waiting.pop_back();
			if (false == isInside(x, y) || cut[indexOf(x, y)] || distance(indexOf(x, y)) > tolerance)
				continue;
			cut[indexOf(x, y)] = true;
			for (auto const &side : sides)
				waiting.push_back(std::array{x + side[0], y + side[1]});
		}
	}

	// the background closed off between the bogies and in the pantograph
	void cutClosedOff()
	{
		for (int y{0}; y < height; ++y)
		{
			if (y >= height / 5 && y < height * 4 / 5)
				continue;
			for (int x{0}; x < width; ++x)
			{
				if (distance(indexOf(x, y)) <= std::min(tolerance, 8))
					cut[indexOf(x, y)] = true;
			}
		}
	}

	int leftInRow(int const y) const
	{
		auto const first{cut.begin() + static_cast<std::ptrdiff_t>(indexOf(0, y))};
		return static_cast<int>(std::count(first, first + width, false));
	}

	// a few pixels in a row along a flat roof, the rest of the row being cut: they'd show as dashes over it
	void cutSpecks()
	{
		int top{0};
		while (top < height && leftInRow(top) == 0)
			++top;
		if (top + 1 >= height || leftInRow(top) * 2 > width || leftInRow(top + 1) * 4 < width * 3)
			return;
		for (int x{0}; x < width; ++x)
			cut[indexOf(x, top)] = true;
	}

	// how far from the background the vehicle is around the pixel, as much as makes a pixel surely its own at most
	int vehicleDistance(int const x, int const y) const
	{
		constexpr int surelyVehicle{70};
		auto result{1};
		for (int neighbour{0}; neighbour < 9; ++neighbour)
		{
			auto const besideX{x + neighbour % 3 - 1};
			auto const besideY{y + neighbour / 3 - 1};
			if (isInside(besideX, besideY) && false == cut[indexOf(besideX, besideY)])
				result = std::max(result, distance(indexOf(besideX, besideY)));
		}
		return std::min(result, surelyVehicle);
	}

	// the pixels along the cut are mixed with the background: it's taken out of them again
	void blendEdges()
	{
		for (int y{0}; y < height; ++y)
		{
			for (int x{0}; x < width; ++x)
			{
				auto const pixel{indexOf(x, y)};
				if (cut[pixel])
				{
					rgba[pixel * 4 + 3] = 0;
					continue;
				}
				if (false == touchesCut(x, y))
					continue;
				auto const share{std::clamp(static_cast<float>(distance(pixel)) / static_cast<float>(vehicleDistance(x, y)), 0.05f, 1.f)};
				for (std::size_t channel{0}; channel < background.size(); ++channel)
				{
					auto const mixed{static_cast<float>(rgba[pixel * 4 + channel])};
					rgba[pixel * 4 + channel] = static_cast<std::uint8_t>(std::clamp((mixed - (1.f - share) * static_cast<float>(background[channel])) / share, 0.f, 255.f));
				}
				rgba[pixel * 4 + 3] = static_cast<std::uint8_t>(share * 255.f);
			}
		}
	}

	// the filtering mixes the colours of the transparent pixels in: they take the colour of what is beside them, black elsewhere
	void bleedColours()
	{
		auto const source{rgba};
		for (int y{0}; y < height; ++y)
		{
			for (int x{0}; x < width; ++x)
			{
				if (cut[indexOf(x, y)])
					takeColourBeside(source, x, y);
			}
		}
	}

	void takeColourBeside(std::vector<std::uint8_t> const &source, int const x, int const y)
	{
		std::array<int, 3> sum{};
		auto count{0};
		for (int neighbour{0}; neighbour < 9; ++neighbour)
		{
			auto const besideX{x + neighbour % 3 - 1};
			auto const besideY{y + neighbour / 3 - 1};
			if (false == isInside(besideX, besideY) || cut[indexOf(besideX, besideY)])
				continue;
			++count;
			for (std::size_t channel{0}; channel < sum.size(); ++channel)
				sum[channel] += source[indexOf(besideX, besideY) * 4 + channel];
		}
		for (std::size_t channel{0}; channel < sum.size(); ++channel)
			rgba[indexOf(x, y) * 4 + channel] = static_cast<std::uint8_t>(count > 0 ? sum[channel] / count : 0);
	}

	std::vector<std::uint8_t> &rgba;
	int width;
	int height;
	std::array<std::uint8_t, 3> background;
	int tolerance{6}; // how far from it a pixel of it may be
	std::vector<bool> cut;
};

// a pixel of the picture twice as large lies a quarter of a pixel from the middle of the one it's made of: the shares of the pixel
// behind that one, of itself, and of the two on the side it lies on. those below zero sharpen
constexpr std::array<float, 4> sharpShares{-0.2109f, 0.9141f, 0.3672f, -0.0704f};
constexpr float contrast{1.2f};
constexpr float saturation{1.25f};

using Colour = std::array<float, 4>;

// the pixels made into twice as many, written step apart: a row or a column of the result
void enlargeLine(std::span<Colour const> const source, std::span<Colour> const result, std::size_t const step)
{
	auto const length{static_cast<int>(source.size())};
	for (int place{0}; place < length * 2; ++place)
	{
		auto const side{place % 2 == 0 ? -1 : 1};
		Colour sum{};
		for (int share{0}; share < 4; ++share)
		{
			auto const &pixel{source[static_cast<std::size_t>(std::clamp(place / 2 + side * (share - 1), 0, length - 1))]};
			for (std::size_t channel{0}; channel < sum.size(); ++channel)
				sum[channel] += pixel[channel] * sharpShares[static_cast<std::size_t>(share)];
		}
		result[static_cast<std::size_t>(place) * step] = sum;
	}
}

std::uint8_t toByte(float const value)
{
	return static_cast<std::uint8_t>(std::lround(std::clamp(value, 0.f, 255.f)));
}

} // namespace

std::optional<LoadingMiniature> MiniatureOf(std::string_view const textures, std::string_view const skin)
{
	std::istringstream lines{std::string{textures}};
	std::string line;
	auto drive{LoadingDrive::none};
	while (std::getline(lines, line))
	{
		// <skin>=<model>,<miniature of the kind>,<miniature of its own>//<description>
		line.erase(std::min(line.find("//"), line.size()));
		while (false == line.empty() && (line.back() == '\r' || line.back() == ' '))
			line.pop_back();
		auto const equals{line.find('=')};
		if (equals == std::string::npos || equals + 1 == line.size())
			continue;
		if (line.front() == '!')
		{
			drive = driveOf(line[equals + 1]);
			continue;
		}
		if (line.front() == '*' || line.front() == '@' || skinName(std::string_view{line}.substr(0, equals)) != skin)
			continue;
		std::istringstream fields{line.substr(equals + 1)};
		std::string model;
		std::string kind;
		std::string own;
		std::getline(fields, model, ',');
		std::getline(fields, kind, ',');
		std::getline(fields, own, ',');
		return LoadingMiniature{ToLower(own), ToLower(kind), drive};
	}
	return std::nullopt;
}

std::vector<LoadingMiniature> MiniaturesOf(scenario_index::FileContents const &scenario, std::string_view const vehicle, TexturesReader const &textures)
{
	auto const wanted{ToLower(std::string{vehicle})};
	auto const isWanted{[&wanted](scenario_index::Vehicle const &item) { return ToLower(item.name) == wanted; }};
	auto train{std::ranges::find_if(scenario.trainsets, [&isWanted](scenario_index::Trainset const &item) { return std::ranges::any_of(item.vehicles, isWanted); })};
	std::vector<LoadingMiniature> result;
	if (train == scenario.trainsets.end())
	{
		// no vehicle of the player: the free camera or the editor. the first train with a driver runs
		train = std::ranges::find_if(scenario.trainsets, [](scenario_index::Trainset const &item) {
			return std::ranges::any_of(item.vehicles, [](scenario_index::Vehicle const &one) { return one.driver == "headdriver" || one.driver == "reardriver"; });
		});
	}
	if (train == scenario.trainsets.end())
		return result;
	// the vehicles of a train come mostly from a few folders
	std::map<std::string, std::string, std::less<>> read;
	for (auto const &item : train->vehicles)
	{
		auto const [folder, isNew]{read.try_emplace(item.folder)};
		if (isNew)
			folder->second = textures(item.folder);
		result.push_back(MiniatureOf(folder->second, skinName(item.skin)).value_or(LoadingMiniature{}));
	}
	return result;
}

void CutOutMiniature(std::vector<std::uint8_t> &rgba, int const width)
{
	if (width > 0 && rgba.size() >= static_cast<std::size_t>(width) * 4)
		Cutting{rgba, width}.Run();
}

std::vector<std::uint8_t> EnlargedMiniature(std::vector<std::uint8_t> const &rgba, int const width)
{
	auto const columns{static_cast<std::size_t>(width)};
	auto const rows{rgba.size() / 4 / columns};
	std::vector<Colour> wide(columns * 2 * rows);
	std::vector<Colour> line(columns);
	for (std::size_t row{0}; row < rows; ++row)
	{
		for (std::size_t pixel{0}; pixel < columns * 4; ++pixel)
			line[pixel / 4][pixel % 4] = static_cast<float>(rgba[row * columns * 4 + pixel]);
		enlargeLine(line, std::span{wide}.subspan(row * columns * 2, columns * 2), 1);
	}
	std::vector<Colour> large(wide.size() * 2);
	line.resize(rows);
	for (std::size_t column{0}; column < columns * 2; ++column)
	{
		for (std::size_t row{0}; row < rows; ++row)
			line[row] = wide[row * columns * 2 + column];
		enlargeLine(line, std::span{large}.subspan(column), columns * 2);
	}
	std::vector<std::uint8_t> result;
	result.reserve(large.size() * 4);
	for (auto const &[red, green, blue, alpha] : large)
	{
		auto const grey{0.3f * red + 0.59f * green + 0.11f * blue};
		for (auto const channel : {red, green, blue})
			result.push_back(toByte(128.f + (grey + (channel - grey) * saturation - 128.f) * contrast));
		result.push_back(toByte(alpha));
	}
	return result;
}

ImVec2 TopOfPicture(std::vector<std::uint8_t> const &rgba, int const width)
{
	auto const columns{static_cast<std::size_t>(width)};
	for (std::size_t pixel{0}; pixel * 4 + 3 < rgba.size(); ++pixel)
	{
		if (rgba[pixel * 4 + 3] != 0)
			return {static_cast<float>(pixel % columns), static_cast<float>(pixel / columns)};
	}
	return {};
}

SignalAspect const &AspectOf(float const progress)
{
	using enum SignalLight;
	struct Step
	{
		float until;
		SignalAspect aspect;
	};
	static constexpr std::array steps{Step{0.12f, {"S1", off, off, steady, off}},          Step{0.22f, {"S13", off, steady, off, steady}},
	                                  Step{0.32f, {"S12", off, blinking, off, steady}},     Step{0.42f, {"S11", blinking, off, off, steady}},
	                                  Step{0.52f, {"S10", steady, off, off, steady}},       Step{0.62f, {"S4", off, blinking, off, off}},
	                                  Step{0.72f, {"S3", blinking, off, off, off}}};
	static constexpr SignalAspect clear{"S2", steady, off, off, off};
	auto const step{std::ranges::find_if(steps, [progress](Step const &item) { return progress < item.until; })};
	return step != steps.end() ? step->aspect : clear;
}

SignalAspect const &SubstituteAspect()
{
	using enum SignalLight;
	static constexpr SignalAspect substitute{"Sz", off, off, steady, off, blinking};
	return substitute;
}

SignalAspect const &DistantAspectOf(SignalAspect const &aspect)
{
	using enum SignalLight;
	static constexpr SignalAspect stop{"Os1", off, steady};
	static constexpr SignalAspect slow{"Os4", off, blinking};
	static constexpr SignalAspect clear{"Os2", steady};
	if (aspect.red != off)
		return stop;
	return aspect.lowerOrange != off ? slow : clear;
}
