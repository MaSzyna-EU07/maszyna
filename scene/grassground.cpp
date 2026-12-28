/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "scene/grassground.h"

#include "utilities/globalgraphics.h"
#include "world/worldgeometry.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <initializer_list>
#include <iterator>
#include <limits>
#include <optional>
#include <ranges>
#include <string_view>

namespace scene
{

namespace
{

// a triangle of the ground is level up to this: the height of its normal against its length (a slope of about 50 degrees)
double constexpr level{0.65};
// metres another surface over the grass keeps the blades away within: a road or a yard laid on the ground, not a roof nor a bridge
double constexpr coverAbove{1.5};
double constexpr coverBelow{0.05};
// metres a track or a road is off the ground at most where it keeps the blades away: not a bridge over the grass
double constexpr stripReach{3.0};
// metres the blades thin out over at the edge of a strip
double constexpr stripFade{0.75};
// slack of the bounds of the points of the grids within a triangle
double constexpr inside{1e-6};

double constexpr unknown{std::numeric_limits<double>::lowest()};

bool isLevel(std::array<glm::dvec3, 3> const &points)
{
	auto const normal{glm::cross(points[1] - points[0], points[2] - points[0])};
	auto const doubled{glm::length(normal)};
	return (doubled > 1e-9) && (std::abs(normal.y) >= level * doubled);
}

// the points of a grid of side x side points step apart from corner that lie within the triangle seen from above, each with the
// height of the triangle there: visit(index, height)
template <typename Visit> void rasterize(std::array<glm::dvec3, 3> const &points, glm::dvec2 const &corner, double const step, int const side, Visit &&visit)
{
	auto const &a{points[0]};
	auto const &b{points[1]};
	auto const &c{points[2]};
	auto const doubled{(b.x - a.x) * (c.z - a.z) - (c.x - a.x) * (b.z - a.z)};
	if (std::abs(doubled) < 1e-9)
	{
		return;
	}
	auto const low{(glm::dvec2{std::min({a.x, b.x, c.x}), std::min({a.z, b.z, c.z})} - corner) / step};
	auto const high{(glm::dvec2{std::max({a.x, b.x, c.x}), std::max({a.z, b.z, c.z})} - corner) / step};
	auto const x0{std::max(0, static_cast<int>(std::ceil(low.x - inside)))};
	auto const z0{std::max(0, static_cast<int>(std::ceil(low.y - inside)))};
	auto const x1{std::min(side - 1, static_cast<int>(std::floor(high.x + inside)))};
	auto const z1{std::min(side - 1, static_cast<int>(std::floor(high.y + inside)))};
	for (auto z = z0; z <= z1; ++z)
	{
		for (auto x = x0; x <= x1; ++x)
		{
			glm::dvec2 const p{corner.x + x * step, corner.y + z * step};
			auto const wa{((b.x - p.x) * (c.z - p.y) - (c.x - p.x) * (b.z - p.y)) / doubled};
			auto const wb{((c.x - p.x) * (a.z - p.y) - (a.x - p.x) * (c.z - p.y)) / doubled};
			auto const wc{1.0 - wa - wb};
			if ((wa < -inside) || (wb < -inside) || (wc < -inside))
			{
				continue;
			}
			visit(static_cast<std::size_t>(z) * side + x, wa * a.y + wb * b.y + wc * c.y);
		}
	}
}

// the mean of the known neighbours of the point of the grid
std::optional<double> knownNeighbours(std::vector<double> const &heights, int const side, int const x, int const z)
{
	auto sum{0.0};
	auto count{0};
	for (auto const [dx, dz] : {std::pair{-1, 0}, std::pair{1, 0}, std::pair{0, -1}, std::pair{0, 1}})
	{
		auto const nx{x + dx};
		auto const nz{z + dz};
		if ((nx < 0) || (nz < 0) || (nx >= side) || (nz >= side))
		{
			continue;
		}
		if (auto const height{heights[static_cast<std::size_t>(nz) * side + nx]}; height != unknown)
		{
			sum += height;
			++count;
		}
	}
	if (count == 0)
	{
		return std::nullopt;
	}
	return sum / count;
}

// the heights of the points with no grass under them taken from the points around, so that the blades by the edge of the grass
// one pass of filled() over the row z: the unknown heights of it with known neighbours take their mean into next
bool fillRow(std::vector<double> const &heights, std::vector<double> &next, int const side, int const z)
{
	auto changed{false};
	for (auto x = 0; x < side; ++x)
	{
		auto const index{static_cast<std::size_t>(z) * side + x};
		if (heights[index] != unknown)
		{
			continue;
		}
		if (auto const mean{knownNeighbours(heights, side, x, z)}; mean.has_value())
		{
			next[index] = *mean;
			changed = true;
		}
	}
	return changed;
}

// stand on the ground and not on a slope down to nothing
std::vector<float> filled(std::vector<double> heights, int const side)
{
	if (std::ranges::all_of(heights, [](double const height) { return height == unknown; }))
	{
		return std::vector<float>(heights.size(), 0.f);
	}
	auto changed{true};
	while (changed)
	{
		changed = false;
		auto next{heights};
		for (auto z = 0; z < side; ++z)
		{
			changed = fillRow(heights, next, side, z) || changed;
		}
		heights = std::move(next);
	}
	std::vector<float> result;
	result.reserve(heights.size());
	std::ranges::transform(heights, std::back_inserter(result), [](double const height) { return static_cast<float>(height); });
	return result;
}

// the topmost grass at the samples of the density of a chunk, and the share of its blades the strips leave
struct Samples
{
	glm::dvec2 corner{0.0};
	double step{ClassicGrassGround::chunkSize / ClassicGrassGround::chunkSamples};
	int side{ClassicGrassGround::chunkSamples + 1};
	std::vector<double> height;
	std::vector<int> kind;
	std::vector<double> share;

	explicit Samples(glm::dvec2 const &Corner) : corner{Corner}
	{
		auto const count{static_cast<std::size_t>(side) * side};
		height.assign(count, unknown);
		kind.assign(count, -1);
		share.assign(count, 1.0);
	}
	void grow(ClassicGrassGround::Triangle const &triangle)
	{
		rasterize(triangle.points, corner, step, side, [this, &triangle](std::size_t const index, double const y) {
			if (y > height[index])
			{
				height[index] = y;
				kind[index] = triangle.kind;
			}
		});
	}
	// another surface lying on the grass, or just over it
	void cover(ClassicGrassGround::Triangle const &triangle)
	{
		rasterize(triangle.points, corner, step, side, [this](std::size_t const index, double const y) {
			if ((kind[index] >= 0) && (y > height[index] - coverBelow) && (y < height[index] + coverAbove))
			{
				kind[index] = -1;
			}
		});
	}
	void keepAway(ClassicGrassGround::Strip const &strip)
	{
		auto const reach{strip.halfWidth + stripFade};
		auto const low{(glm::dvec2{std::min(strip.from.x, strip.to.x), std::min(strip.from.z, strip.to.z)} - reach - corner) / step};
		auto const high{(glm::dvec2{std::max(strip.from.x, strip.to.x), std::max(strip.from.z, strip.to.z)} + reach - corner) / step};
		auto const x0{std::max(0, static_cast<int>(std::ceil(low.x)))};
		auto const z0{std::max(0, static_cast<int>(std::ceil(low.y)))};
		auto const x1{std::min(side - 1, static_cast<int>(std::floor(high.x)))};
		auto const z1{std::min(side - 1, static_cast<int>(std::floor(high.y)))};
		for (auto z = z0; z <= z1; ++z)
		{
			for (auto x = x0; x <= x1; ++x)
			{
				keepAwayAt(strip, static_cast<std::size_t>(z) * side + x, glm::dvec2{corner.x + x * step, corner.y + z * step});
			}
		}
	}
	void keepAwayAt(ClassicGrassGround::Strip const &strip, std::size_t const index, glm::dvec2 const &point)
	{
		if (kind[index] < 0)
		{
			return;
		}
		glm::dvec2 const from{strip.from.x, strip.from.z};
		glm::dvec2 const along{strip.to.x - strip.from.x, strip.to.z - strip.from.z};
		auto const length2{glm::dot(along, along)};
		auto const t{(length2 > 1e-9) ? std::clamp(glm::dot(point - from, along) / length2, 0.0, 1.0) : 0.0};
		auto const distance{glm::length(point - (from + along * t))};
		if (auto const y{std::lerp(strip.from.y, strip.to.y, t)}; (distance >= strip.halfWidth + stripFade) || (std::abs(y - height[index]) > stripReach))
		{
			return;
		}
		share[index] = std::min(share[index], std::clamp((distance - strip.halfWidth) / stripFade, 0.0, 1.0));
	}
};

} // namespace

namespace
{

bool isLetter(char const c)
{
	auto const byte{static_cast<unsigned char>(c)};
	return (byte >= 0x80) || (std::isalpha(byte) != 0);
}

bool containsAny(std::string_view const name, std::initializer_list<std::string_view> const parts)
{
	return std::ranges::any_of(parts, [name](std::string_view const part) { return name.find(part) != std::string_view::npos; });
}

// a word of the name (between the characters which aren't letters: the slashes of the folders, _, the digits) begins with one of
// the stems, or holds one of the words
bool grassWord(std::string_view const name)
{
	std::size_t start{0};
	while (start < name.size())
	{
		while ((start < name.size()) && (false == isLetter(name[start])))
		{
			++start;
		}
		auto end{start};
		while ((end < name.size()) && isLetter(name[end]))
		{
			++end;
		}
		if (auto const word{name.substr(start, end - start)}; word.starts_with("gras") || word.starts_with("traw") || word.starts_with("laka") || (word.find("meadow") != std::string_view::npos))
		{
			return true;
		}
		start = end;
	}
	return false;
}

} // namespace

int ClassicGrassGround::KindOf(std::string_view const name)
{
	if (name.find("farm05") != std::string_view::npos)
	{
		return fieldKind;
	}
	// the snow, the plates of the platforms, the paving with grass between the stones and the fields of crops have no blades
	if (containsAny(name, {"snow", "snieg", "zima", "winter", "plate", "platform", "peron", "kostka", "field", "plowed", "orane"}) || (false == grassWord(name)))
	{
		return -1;
	}
	return containsAny(name, {"dead", "brown", "dry", "such", "zolt", "yellow"}) ? 1 : 0;
}

int ClassicGrassGround::KindShown(std::string_view const name, std::string_view const season)
{
	auto const kind{KindOf(name)};
	return ((kind == fieldKind) && (season == "autumn:")) ? -1 : kind;
}

bool ClassicGrassGround::Wanted()
{
	return Global.gfx_grass && Global.grassGround && (false == world_geometry::current_body().curved());
}

bool ClassicGrassGround::UnderSnow()
{
	// the materials of grass show their snow in the winter (their winter: textures): the blades would stand on it
	return Global.SeasonShown() == "winter:";
}

ClassicGrassGround::Grids ClassicGrassGround::Build(glm::dvec2 const &corner, std::vector<Triangle> const &triangles, std::vector<Strip> const &strips)
{
	auto const heightSide{chunkCells + 1};
	std::vector heights(static_cast<std::size_t>(heightSide) * heightSide, unknown);
	Samples samples{corner};
	for (auto const &triangle : triangles)
	{
		if ((triangle.kind < 0) || (false == isLevel(triangle.points)))
		{
			continue;
		}
		rasterize(triangle.points, corner, chunkSize / chunkCells, heightSide, [&heights](std::size_t const index, double const y) { heights[index] = std::max(heights[index], y); });
		samples.grow(triangle);
	}
	for (auto const &triangle : triangles)
	{
		if ((triangle.kind < 0) && isLevel(triangle.points))
		{
			samples.cover(triangle);
		}
	}
	for (auto const &strip : strips)
	{
		samples.keepAway(strip);
	}
	Grids grids;
	grids.heights = filled(std::move(heights), heightSide);
	auto const plane{samples.kind.size()};
	grids.density.assign(plane * kindCount, 0);
	for (std::size_t index = 0; index < plane; ++index)
	{
		auto const kind{samples.kind[index]};
		if ((kind < 0) || (kind >= kindCount))
		{
			continue;
		}
		auto const value{static_cast<std::uint8_t>(std::lround(255.0 * samples.share[index]))};
		grids.density[static_cast<std::size_t>(kind) * plane + index] = value;
		grids.any = grids.any || (value > 0);
	}
	return grids;
}

} // namespace scene
