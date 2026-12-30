/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the grass of the ground of the classic sceneries (scene/grassground.h): the chunks made of the scenery about the camera

#include "stdafx.h"
#include "scene/grassground.h"
#include "utilities/globalsession.h"

#include "rendering/renderer.h"
#include "scene/heightmapterrain.h"
#include "scene/scene.h"
#include "simulation/simulation.h"
#include "world/Segment.h"
#include "world/Track.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>
#include <ranges>
#include <string>
#include <unordered_map>

namespace scene
{

ClassicGrassGround &GrassGround()
{
	static ClassicGrassGround instance;
	return instance;
}

namespace
{

// metres about a chunk the strips of the tracks and the roads are looked for within, past half their width (the blades fade out
// by them)
double constexpr slack{1.0};
// metres between the points of a track the strips go through
double constexpr stripStep{2.0};
// metres beyond the ballast and its slope or the verge of a road the blades are kept away
double constexpr stripMargin{0.3};
// frames before a chunk made while sections about it weren't drawn yet is made again
std::uint64_t constexpr retryFrames{60};

std::int64_t cellOf(double const coordinate, double const size)
{
	return static_cast<std::int64_t>(std::floor(coordinate / size));
}

// the triangles and the strips of the scenery about a chunk
struct Gathering
{
	glm::dvec2 low{0.0}; // the bounds of the chunk, seen from above
	glm::dvec2 high{0.0};
	glm::dvec3 centre{0.0};
	double radius{0.0};
	std::vector<ClassicGrassGround::Triangle> triangles;
	std::vector<ClassicGrassGround::Strip> strips;
	bool complete{true};
	std::unordered_map<material_handle, int> kinds;

	Gathering(glm::dvec2 const &corner, double const height)
	    : low{corner}, high{corner + ClassicGrassGround::chunkSize}, centre{corner.x + 0.5 * ClassicGrassGround::chunkSize, height, corner.y + 0.5 * ClassicGrassGround::chunkSize},
	      radius{ClassicGrassGround::chunkSize * std::numbers::sqrt2 * 0.5}
	{
	}
	bool reaches(bounding_area const &area, double const extra) const
	{
		return glm::length(glm::dvec2{area.center.x - centre.x, area.center.z - centre.z}) <= static_cast<double>(area.radius) + radius + extra;
	}
	int kindOf(material_handle const material)
	{
		if (auto const lookup{kinds.find(material)}; lookup != kinds.end())
		{
			return lookup->second;
		}
		auto kind{-1};
		if (auto const *source{(material != null_handle) ? GfxRenderer->Material(material) : nullptr})
		{
			auto name{source->GetName()};
			std::ranges::transform(name, name.begin(), [](unsigned char const c) { return static_cast<char>(std::tolower(c)); });
			kind = ClassicGrassGround::KindShown(name, Global.SeasonShown());
		}
		kinds.emplace(material, kind);
		return kind;
	}
	void addShape(shape_node const &shape)
	{
		auto const &data{shape.data()};
		if ((false == data.visible) || (data.geometry == gfx::geometry_handle{0, 0}) || (false == reaches(data.area, 0.0)))
		{
			return;
		}
		if (auto const primitive{GfxRenderer->Primitive(data.geometry)}; (primitive != GL_TRIANGLES) && (primitive != -1))
		{
			return;
		}
		auto const kind{kindOf(data.material)};
		auto const &vertices{GfxRenderer->Vertices(data.geometry)};
		auto const &indices{GfxRenderer->Indices(data.geometry)};
		auto const count{indices.empty() ? vertices.size() : indices.size()};
		for (std::size_t i = 0; i + 2 < count; i += 3)
		{
			std::array<std::size_t, 3> const corners{indices.empty() ? i : indices[i], indices.empty() ? i + 1 : indices[i + 1], indices.empty() ? i + 2 : indices[i + 2]};
			if (std::ranges::any_of(corners, [&vertices](std::size_t const index) { return index >= vertices.size(); }))
			{
				continue;
			}
			addTriangle({data.origin + glm::dvec3{vertices[corners[0]].position}, data.origin + glm::dvec3{vertices[corners[1]].position},
			             data.origin + glm::dvec3{vertices[corners[2]].position}},
			            kind);
		}
	}
	void addTriangle(std::array<glm::dvec3, 3> const &points, int const kind)
	{
		auto const lowest{glm::min(points[0], glm::min(points[1], points[2]))};
		if (auto const highest{glm::max(points[0], glm::max(points[1], points[2]))}; (highest.x < low.x) || (lowest.x > high.x) || (highest.z < low.y) || (lowest.z > high.y))
		{
			return;
		}
		triangles.emplace_back(points, kind);
	}
	// the stretches of the track or the road, every segment of a switch
	void addPath(TTrack const &path)
	{
		auto const width{static_cast<double>(std::max(std::abs(path.fTrackWidth), std::abs(path.fTrackWidth2)))};
		auto halfWidth{0.5 * width};
		if ((path.iCategoryFlag & 3) != 0)
		{
			// the ballast out of the rails and its slope, or the verge of the road
			halfWidth += std::abs(path.fTexWidth) + std::abs(path.fTexSlope) + stripMargin;
		}
		else if ((path.iCategoryFlag & 4) == 0)
		{
			return;
		}
		addSegment(path.Segment.get(), halfWidth);
		if (path.SwitchExtension)
		{
			for (auto const &segment : path.SwitchExtension->Segments)
			{
				addSegment(segment.get(), halfWidth);
			}
		}
	}
	void addSegment(TSegment const *segment, double const halfWidth)
	{
		if (segment == nullptr)
		{
			return;
		}
		auto const pieces{std::max(1, static_cast<int>(std::ceil(segment->GetLength() / stripStep)))};
		auto from{segment->FastGetPoint(0.0)};
		for (auto piece = 1; piece <= pieces; ++piece)
		{
			auto const to{segment->FastGetPoint(static_cast<double>(piece) / pieces)};
			auto const lowest{glm::min(glm::dvec2{from.x, from.z}, glm::dvec2{to.x, to.z}) - halfWidth - slack};
			if (auto const highest{glm::max(glm::dvec2{from.x, from.z}, glm::dvec2{to.x, to.z}) + halfWidth + slack}; (highest.x >= low.x) && (lowest.x <= high.x) && (highest.y >= low.y) && (lowest.y <= high.y))
			{
				strips.emplace_back(from, to, halfWidth);
			}
			from = to;
		}
	}
	void addCell(basic_cell const &cell)
	{
		if (false == reaches(cell.area(), slack))
		{
			return;
		}
		for (auto const &shape : cell.m_shapesopaque)
		{
			addShape(shape);
		}
		for (auto const &shape : cell.m_shapestranslucent)
		{
			addShape(shape);
		}
		for (auto const *path : cell.m_paths)
		{
			addPath(*path);
		}
	}
	void walk()
	{
		std::vector<basic_section *> sections;
		simulation::Region->sections(centre, static_cast<float>(radius + slack), sections);
		for (auto const *section : sections)
		{
			if (false == section->m_geometrycreated)
			{
				complete = false;
				continue;
			}
			for (auto const &shape : section->m_shapes)
			{
				addShape(shape);
			}
			for (auto const &cell : section->m_cells)
			{
				addCell(cell);
			}
		}
	}
};

// a kind of the heightmap terrain's palette to start with, in the colours (sRGB) of the textures of the classic ground, darker
// than those of the palette, so that the blades and the ground beyond them are of one colour
gfx::grass_kind groundKind(std::string_view const preset, glm::vec3 const &base, glm::vec3 const &tip, float const height)
{
	auto const &presets{heightmap::grass_presets()};
	auto const found{std::ranges::find(presets, preset, &heightmap::grass_def::name)};
	auto kind{(found != presets.end()) ? *found : presets.front()};
	kind.base = base;
	kind.tip = tip;
	kind.height = height;
	return heightmap::GrassKind(kind);
}

std::array<gfx::grass_kind, ClassicGrassGround::kindCount> const &groundKinds()
{
	static auto const kinds{[] {
		std::array<gfx::grass_kind, ClassicGrassGround::kindCount> made{
		    groundKind("meadow", {0.10f, 0.16f, 0.05f}, {0.26f, 0.36f, 0.12f}, 0.25f), groundKind("dry grass", {0.26f, 0.24f, 0.12f}, {0.55f, 0.50f, 0.30f}, 0.30f),
		    // the young cereal of farm05: short and dense as a lawn, in the pale green of the texture
		    groundKind("lawn", {0.36f, 0.40f, 0.26f}, {0.58f, 0.62f, 0.44f}, 0.12f)};
		made.back().wintergreen = true;
		return made;
	}()};
	return kinds;
}

} // namespace

ClassicGrassGround::Chunk ClassicGrassGround::make(Key const &key, double const height)
{
	glm::dvec2 const corner{static_cast<double>(key.first) * chunkSize, static_cast<double>(key.second) * chunkSize};
	Gathering gathering{corner, height};
	gathering.walk();
	Chunk chunk;
	chunk.grids = Build(corner, gathering.triangles, gathering.strips);
	chunk.complete = gathering.complete;
	if (false == chunk.grids.heights.empty())
	{
		chunk.low = std::ranges::min(chunk.grids.heights);
		chunk.high = std::ranges::max(chunk.grids.heights);
	}
	return chunk;
}

void ClassicGrassGround::Publish(glm::dvec3 const &camera, double const reach, std::vector<gfx::grass_kind> &kinds, std::vector<gfx::grass_chunk> &out)
{
	if (UnderSnow())
	{
		// nothing handed over: the grass drawn before goes, and comes back once the snow does
		return;
	}
	if (auto const &shown{Global.SeasonShown()}; shown != season)
	{
		// what the ground grows follows the textures it shows (the field ploughed in the autumn): made again for the time of the year
		season = shown;
		chunks.clear();
	}
	++frame;
	auto const first{static_cast<int>(kinds.size())};
	kinds.insert(kinds.end(), groundKinds().begin(), groundKinds().end());
	if (first != firstKind)
	{
		// the kinds given before changed in number: the chunks get new versions, so that the grass takes them again with the kinds
		// where they are now
		firstKind = first;
		for (auto &chunk : chunks | std::views::values)
		{
			chunk.version = ++version;
		}
	}
	auto const distanceTo = [&camera](Key const &key) {
		glm::dvec2 const corner{static_cast<double>(key.first) * chunkSize, static_cast<double>(key.second) * chunkSize};
		glm::dvec2 const nearest{std::clamp(camera.x, corner.x, corner.x + chunkSize), std::clamp(camera.z, corner.y, corner.y + chunkSize)};
		return glm::length(nearest - glm::dvec2{camera.x, camera.z});
	};
	// those left behind go
	std::erase_if(chunks, [&distanceTo, reach](auto const &entry) { return distanceTo(entry.first) > reach + chunkSize; });
	// one chunk made a frame, the nearest of those missing within reach, or made before the sections about it were drawn
	std::optional<Key> wanted;
	auto nearest{std::numeric_limits<double>::max()};
	for (auto cx = cellOf(camera.x - reach, chunkSize); cx <= cellOf(camera.x + reach, chunkSize); ++cx)
	{
		for (auto cz = cellOf(camera.z - reach, chunkSize); cz <= cellOf(camera.z + reach, chunkSize); ++cz)
		{
			Key const key{cx, cz};
			auto const lookup{chunks.find(key)};
			auto const stale{(lookup == chunks.end()) || ((false == lookup->second.complete) && (frame - lookup->second.made > retryFrames))};
			if (auto const distance{distanceTo(key)}; stale && (distance <= reach) && (distance < nearest))
			{
				nearest = distance;
				wanted = key;
			}
		}
	}
	if (wanted.has_value())
	{
		auto chunk{make(*wanted, camera.y)};
		chunk.version = ++version;
		chunk.made = frame;
		chunks.insert_or_assign(*wanted, std::move(chunk));
	}
	for (auto const &[key, chunk] : chunks)
	{
		if ((false == chunk.grids.any) || (distanceTo(key) > reach))
		{
			continue;
		}
		gfx::grass_chunk grass;
		// apart from the serial numbers of the chunks of the heightmap terrain and from the chunks of the clumps (the top bit)
		auto const joined{(static_cast<std::uint64_t>(key.first) << 31) ^ (static_cast<std::uint64_t>(key.second) & 0x7fffffffu)};
		grass.id = (std::uint64_t{1} << 62) | (joined & ((std::uint64_t{1} << 62) - 1));
		grass.version = chunk.version;
		grass.corner = glm::dvec2{static_cast<double>(key.first) * chunkSize, static_cast<double>(key.second) * chunkSize};
		grass.size = static_cast<float>(chunkSize);
		grass.low = chunk.low;
		grass.high = chunk.high;
		grass.cells = chunkCells;
		grass.heights = chunk.grids.heights.data();
		grass.samples = chunkSamples;
		grass.density = chunk.grids.density.data();
		grass.kinds = {first, first + 1, first + 2, -1};
		out.push_back(grass);
	}
}

void ClassicGrassGround::Clear()
{
	chunks.clear();
}

} // namespace scene
