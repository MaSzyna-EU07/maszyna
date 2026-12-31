/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorMapTracks.hpp"
#include "editor/editorMapCatalogue.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <format>
#include <string_view>

namespace map_tracks
{

namespace
{

// m a pixel the service still draws the tracks at: at 12.9 it does, at 13.3 the picture is empty
double constexpr coarsest{12.5};
// the longest side of a picture the service gives
int constexpr longest{4096};
// m a pixel from which the lines are drawn wider: closer in the tracks of a station lie apart, and would run together
double constexpr wideFrom{5.0};
// the lines are drawn in twice the size of the map and brought down, for smooth edges
int constexpr fine{2};

std::uint8_t constexpr edge{1};
std::uint8_t constexpr line{2};

struct Offset
{
	int x{0};
	int y{0};
};

std::vector<Offset> disc(int const Radius)
{
	std::vector<Offset> offsets;
	for (int y = -Radius; y <= Radius; ++y)
		for (int x = -Radius; x <= Radius; ++x)
			if (x * x + y * y <= Radius * Radius + Radius * 4 / 5)
				offsets.push_back({x, y});
	return offsets;
}

// what is drawn, in pixels finer than the ones of the map
struct Canvas
{
	Size size;
	std::vector<std::uint8_t> marks;

	explicit Canvas(Size const &Map) :
		size{Map.width * fine, Map.height * fine},
		marks(static_cast<std::size_t>(size.width) * size.height, 0)
	{
	}
	void mark(int const X, int const Y, std::vector<Offset> const &Around, std::uint8_t const Mark)
	{
		for (auto const &offset : Around)
		{
			auto const x{X + offset.x};
			if (auto const y{Y + offset.y}; x >= 0 && x < size.width && y >= 0 && y < size.height)
				marks[static_cast<std::size_t>(y) * size.width + x] |= Mark;
		}
	}
	// how many of the fine pixels under one of the map have the mark
	int count(int const X, int const Y, std::uint8_t const Mark) const
	{
		auto found{0};
		for (int i = 0; i < fine * fine; ++i)
			found += (marks[static_cast<std::size_t>(Y * fine + i / fine) * size.width + X * fine + i % fine] & Mark) != 0 ? 1 : 0;
		return found;
	}
};

std::string layers()
{
	auto const sets{map_catalogue::Sets()};
	auto const tracks{std::ranges::find_if(sets, [](map_catalogue::Set const &Set) { return map_catalogue::Has(Set.layers, "LKNelJ"); })};
	// the trams are of the streets, not of the railway
	return tracks != sets.end() ? map_catalogue::Without(tracks->layers, "LTra") : std::string{};
}

} // namespace

std::optional<Size> Asked(Size const &Map, double const Scale)
{
	if (Map.width <= 0 || Map.height <= 0 || false == (Scale > 0.0))
		return std::nullopt;
	auto const finer{Scale / std::min(Scale / fine, coarsest)};
	if (std::max(Map.width, Map.height) * finer > longest)
		return std::nullopt;
	return Size{static_cast<int>(std::lround(Map.width * finer)), static_cast<int>(std::lround(Map.height * finer))};
}

std::string Url(glm::dvec2 const &Low, glm::dvec2 const &High, Size const &Picture)
{
	auto const asked{layers()};
	// a style for each layer, the default one
	std::string const styles(static_cast<std::size_t>(std::ranges::count(asked, ',')), ',');
	return std::format("{}?SERVICE=WMS&VERSION=1.1.1&REQUEST=GetMap&SRS=EPSG:2180&FORMAT=image/png&TRANSPARENT=TRUE&LAYERS={}&STYLES={}&WIDTH={}&HEIGHT={}&BBOX={:.1f},{:.1f},{:.1f},{:.1f}",
	                   map_catalogue::Services().front().url, asked, styles, Picture.width, Picture.height, Low.x, Low.y, High.x, High.y);
}

std::vector<std::uint8_t> Drawn(std::vector<std::uint8_t> const &Rgba, Size const &Picture, Size const &Map, double const Scale)
{
	std::vector<std::uint8_t> drawn;
	if (Picture.width <= 0 || Picture.height <= 0 || Map.width <= 0 || Map.height <= 0 || Rgba.size() != static_cast<std::size_t>(Picture.width) * Picture.height * 4)
		return drawn;
	Canvas canvas{Map};
	auto const radius{Scale > wideFrom ? 2 : 1};
	auto const inner{disc(radius)};
	auto const outer{disc(radius + fine)};
	for (int y = 0; y < Picture.height; ++y)
		for (int x = 0; x < Picture.width; ++x)
		{
			if (Rgba[(static_cast<std::size_t>(y) * Picture.width + x) * 4 + 3] < 128)
				continue;
			auto const column{static_cast<int>((x + 0.5) * canvas.size.width / Picture.width)};
			auto const row{static_cast<int>((y + 0.5) * canvas.size.height / Picture.height)};
			canvas.mark(column, row, inner, line);
			canvas.mark(column, row, outer, edge);
		}
	// white where there's nothing too, though clear: the pixels are blended with their neighbours when the map is zoomed
	drawn.assign(static_cast<std::size_t>(Map.width) * Map.height * 4, 255);
	auto *pixel{drawn.data()};
	for (int y = 0; y < Map.height; ++y)
		for (int x = 0; x < Map.width; ++x, pixel += 4)
		{
			// the line lies within its edge, so the edge alone tells how much of the pixel is covered
			auto const covered{canvas.count(x, y, edge)};
			pixel[3] = static_cast<std::uint8_t>(covered * 255 / (fine * fine));
			if (covered > 0)
				std::fill_n(pixel, 3, static_cast<std::uint8_t>((covered - canvas.count(x, y, line)) * 255 / covered));
		}
	return drawn;
}

} // namespace map_tracks
