/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "scene/grassclumps.h"

#include "utilities/globalgraphics.h"
#include "world/worldgeometry.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <ranges>

namespace scene
{

ClassicGrassClumps &GrassClumps()
{
	static ClassicGrassClumps instance;
	return instance;
}

namespace
{

// a plane of a clump stands upright: the height of its normal against its length at most this
double constexpr upright{0.2};
// metres a plane of a clump is tall, and across at most; a little over the 3 m of the grass of treesmall.inc, as the heights of
// the vertices placed high above the zero come with a rounding error
double constexpr lowest{0.3};
double constexpr tallest{3.05};
double constexpr widest{4.05};
// two clumps nearer than this (metres, seen from above) are the same one, its planes met again
double constexpr same{0.25};

// a kind of grass, the colours as they are seen (sRGB), lit by the renderer in linear rgb
gfx::grass_kind kindOf(glm::vec3 const &base, glm::vec3 const &tip, glm::vec3 const &dry, glm::vec4 const &shape, float const density, float const seasonal)
{
	gfx::grass_kind kind;
	kind.base = glm::pow(base, glm::vec3{2.2f});
	kind.tip = glm::pow(tip, glm::vec3{2.2f});
	kind.dry = glm::pow(dry, glm::vec3{2.2f});
	kind.height = shape.x;
	kind.variation = shape.y;
	kind.width = shape.z;
	kind.bend = shape.w;
	kind.density = density;
	kind.seasonal = seasonal;
	return kind;
}

// the kinds of the clumps, by gfx::ModelKind(): grass, taller and thicker than that of a meadow, and the reeds by the water
std::array<gfx::grass_kind, 2> const &clumpKinds()
{
	static std::array<gfx::grass_kind, 2> const kinds{
	    kindOf({0.13f, 0.20f, 0.05f}, {0.40f, 0.50f, 0.18f}, {0.70f, 0.60f, 0.36f}, {1.0f, 0.35f, 0.025f, 0.35f}, 150.f, 1.f),
	    kindOf({0.15f, 0.22f, 0.07f}, {0.42f, 0.50f, 0.24f}, {0.66f, 0.56f, 0.34f}, {1.4f, 0.25f, 0.016f, 0.2f}, 120.f, 0.8f)};
	return kinds;
}

std::int64_t cellOf(double const coordinate, double const size)
{
	return static_cast<std::int64_t>(std::floor(coordinate / size));
}

// one number of the two of a square, x in the high half
std::int64_t joined(std::int64_t const x, std::int64_t const z)
{
	return static_cast<std::int64_t>((static_cast<std::uint64_t>(x) << 32) | (static_cast<std::uint64_t>(z) & 0xffffffffu));
}

// the clump nearest to point seen from above, of those given
glm::dvec3 const *nearestFoot(std::vector<glm::dvec3> const &feet, glm::dvec2 const &point)
{
	glm::dvec3 const *nearest{nullptr};
	auto best{std::numeric_limits<double>::max()};
	for (auto const &foot : feet)
	{
		auto const distance{glm::length(glm::dvec2{foot.x, foot.z} - point)};
		if (distance < best)
		{
			best = distance;
			nearest = &foot;
		}
	}
	return nearest;
}

} // namespace

std::optional<ClassicGrassClumps::Plane> ClassicGrassClumps::PlaneOf(world_vertex const *triangle)
{
	auto const &a{triangle[0].position};
	auto const &b{triangle[1].position};
	auto const &c{triangle[2].position};
	auto const normal{glm::cross(b - a, c - a)};
	if (auto const doubled{glm::length(normal)}; (doubled < 1e-6) || (std::abs(normal.y) > upright * doubled))
	{
		return std::nullopt;
	}
	auto const low{glm::min(a, glm::min(b, c))};
	auto const high{glm::max(a, glm::max(b, c))};
	auto const height{high.y - low.y};
	if ((height < lowest) || (height > tallest) || (glm::length(glm::dvec2{high.x - low.x, high.z - low.z}) > widest))
	{
		return std::nullopt;
	}
	return Plane{glm::dvec3{(low.x + high.x) * 0.5, low.y, (low.z + high.z) * 0.5}, static_cast<float>(height)};
}

bool ClassicGrassClumps::Wanted()
{
	return Global.gfx_grass && Global.gfx_grass_classic && (false == world_geometry::current_body().curved());
}

double ClassicGrassClumps::Reach()
{
	// as far as gfx::grass_field::prepare() draws the blades
	auto const fade{std::max(5.f, Global.gfx_grass_distance)};
	return static_cast<double>(std::max(fade + 1.f, Global.gfx_grass_fadedistance));
}

std::int64_t ClassicGrassClumps::Square(glm::dvec3 const &foot)
{
	return joined(cellOf(foot.x, squareSize), cellOf(foot.z, squareSize));
}

void ClassicGrassClumps::Add(glm::dvec3 const &foot, int const kind)
{
	auto const x{cellOf(foot.x, 1.0)};
	auto const z{cellOf(foot.z, 1.0)};
	for (auto dx = -1; dx <= 1; ++dx)
		for (auto dz = -1; dz <= 1; ++dz)
		{
			auto const lookup{places.find({x + dx, z + dz})};
			if ((lookup != places.end()) && std::ranges::any_of(lookup->second, [&foot](glm::dvec3 const &other) {
				    return glm::length(glm::dvec2{other.x - foot.x, other.z - foot.z}) < same;
			    }))
				return;
		}
	places[{x, z}].push_back(foot);
	++count;
	// into every chunk the grass of the clump reaches
	auto const radius{static_cast<double>(clumpRadius)};
	for (auto cx = cellOf(foot.x - radius, chunkSize); cx <= cellOf(foot.x + radius, chunkSize); ++cx)
		for (auto cz = cellOf(foot.z - radius, chunkSize); cz <= cellOf(foot.z + radius, chunkSize); ++cz)
		{
			auto &entry{chunks[{cx, cz}]};
			entry.clumps.emplace_back(foot, kind);
			++version;
			entry.version = version;
		}
}

void ClassicGrassClumps::Chunk::build(glm::dvec2 const &corner)
{
	std::vector<glm::dvec3> feet;
	feet.reserve(clumps.size());
	for (auto const &entry : clumps)
		feet.push_back(entry.foot);
	// the ground: that of the nearest clump, the blades stand only about the clumps
	auto const side{chunkCells + 1};
	auto const spacing{chunkSize / chunkCells};
	heights.assign(static_cast<std::size_t>(side) * side, 0.f);
	for (int z = 0; z < side; ++z)
		for (int x = 0; x < side; ++x)
			if (auto const *nearest{nearestFoot(feet, corner + glm::dvec2{x * spacing, z * spacing})}; nearest != nullptr)
				heights[static_cast<std::size_t>(z) * side + x] = static_cast<float>(nearest->y);
	// the grass of a clump, thinning out towards its edge
	auto const samples{chunkSamples + 1};
	auto const plane{static_cast<std::size_t>(samples) * samples};
	auto const step{chunkSize / chunkSamples};
	density.assign(plane * clumpKinds().size(), 0);
	for (auto const &entry : clumps)
	{
		auto const middle{(glm::dvec2{entry.foot.x, entry.foot.z} - corner) / step};
		auto const reach{static_cast<double>(clumpRadius) / step};
		auto const x0{std::clamp(static_cast<int>(std::floor(middle.x - reach)), 0, chunkSamples)};
		auto const x1{std::clamp(static_cast<int>(std::ceil(middle.x + reach)), 0, chunkSamples)};
		auto const z0{std::clamp(static_cast<int>(std::floor(middle.y - reach)), 0, chunkSamples)};
		auto const z1{std::clamp(static_cast<int>(std::ceil(middle.y + reach)), 0, chunkSamples)};
		auto *const values{density.data() + plane * static_cast<std::size_t>(entry.kind)};
		for (int z = z0; z <= z1; ++z)
			for (int x = x0; x <= x1; ++x)
			{
				auto const share{glm::length(glm::dvec2{x, z} - middle) / reach};
				auto const value{static_cast<std::uint8_t>(std::lround(255.0 * std::max(0.0, 1.0 - share * share)))};
				auto &sample{values[static_cast<std::size_t>(z) * samples + x]};
				sample = std::max(sample, value);
			}
	}
}

void ClassicGrassClumps::Publish(glm::dvec3 const &camera, double const reach, std::vector<gfx::grass_kind> &kinds, std::vector<gfx::grass_chunk> &out)
{
	if (chunks.empty())
	{
		return;
	}
	auto const first{static_cast<int>(kinds.size())};
	kinds.insert(kinds.end(), clumpKinds().begin(), clumpKinds().end());
	if (first != firstKind)
	{
		// the kinds given changed in number (a kind of grass added to the heightmap terrain in the editor): the chunks get new
		// versions, so that the grass takes them again with the kinds where they are now
		firstKind = first;
		for (auto &entry : chunks | std::views::values)
		{
			auto const current{entry.built == entry.version};
			entry.version = ++version;
			if (current)
			{
				entry.built = entry.version;
			}
		}
	}
	for (auto &[place, entry] : chunks)
	{
		glm::dvec2 const corner{static_cast<double>(place.first) * chunkSize, static_cast<double>(place.second) * chunkSize};
		if (glm::dvec2 const nearest{std::clamp(camera.x, corner.x, corner.x + chunkSize), std::clamp(camera.z, corner.y, corner.y + chunkSize)}; glm::length(nearest - glm::dvec2{camera.x, camera.z}) > reach)
		{
			continue;
		}
		if (entry.built != entry.version)
		{
			entry.build(corner);
			entry.built = entry.version;
		}
		if (entry.heights.empty())
		{
			// never built (no clumps yet): no grid to take the heights from, and nothing to draw
			continue;
		}
		gfx::grass_chunk grass;
		// apart from the serial numbers of the chunks of the heightmap terrain
		grass.id = (std::uint64_t{1} << 63) | static_cast<std::uint64_t>(joined(place.first, place.second) & std::numeric_limits<std::int64_t>::max());
		grass.version = entry.version;
		grass.corner = corner;
		grass.size = static_cast<float>(chunkSize);
		// the grid is not empty here (checked above); the iterators keep the analyser from taking the bounds of an empty range as unset
		auto const [low, high]{std::ranges::minmax_element(entry.heights)};
		grass.low = *low;
		grass.high = *high;
		grass.cells = chunkCells;
		grass.heights = entry.heights.data();
		grass.samples = chunkSamples;
		grass.density = entry.density.data();
		grass.kinds = {first, first + 1, -1, -1};
		out.push_back(grass);
	}
}

void ClassicGrassClumps::Clear()
{
	chunks.clear();
	places.clear();
	count = 0;
}

} // namespace scene
