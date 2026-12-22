/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/watersurroundings.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <format>
#include <limits>
#include <numbers>

#include "editor/editorTerrainStreamer.hpp"
#include "model/material.h"
#include "rendering/renderer.h"
#include "scene/heightmapterrain.h"
#include "scene/scene.h"
#include "utilities/Globals.h"

namespace
{

// the camera this far from the middle of the map has it made anew around it: an eighth of the map
constexpr double MOVE_SHARE{0.125};
// how often the water around is looked at for changes
constexpr std::chrono::seconds CHECK_EVERY{3};
// a triangle of water steeper than this (the y of its unit normal) is the slope of a weir or a wall, not a surface
constexpr double FLAT{0.9};

std::uint64_t hash_mix(std::uint64_t Hash, std::uint64_t const Value)
{
	Hash ^= Value + 0x9e3779b97f4a7c15ull + (Hash << 6) + (Hash >> 2);
	return Hash;
}

std::uint64_t hash_mix_double(std::uint64_t const Hash, double const Value)
{
	std::uint64_t bits;
	std::memcpy(&bits, &Value, sizeof(bits));
	return hash_mix(Hash, bits);
}

std::uint64_t signature_of(std::vector<water_map::triangle> const &Water)
{
	std::uint64_t hash{0x3a7e2f09};
	for (auto const &triangle : Water)
	{
		for (auto const &point : {triangle.a, triangle.b, triangle.c})
		{
			hash = hash_mix_double(hash, point.x);
			hash = hash_mix_double(hash, point.y);
		}
		hash = hash_mix_double(hash, static_cast<double>(triangle.level));
	}
	return hash;
}

// the box around an outline (x, z) and a number which changes with its points
struct outline_bounds
{
	glm::dvec2 low{std::numeric_limits<double>::max()};
	glm::dvec2 high{std::numeric_limits<double>::lowest()};
	std::uint64_t signature{0x51ed270b};
};

outline_bounds bounds_of(std::vector<glm::dvec2> const &Outline)
{
	outline_bounds bounds;
	for (auto const &point : Outline)
	{
		bounds.low = glm::min(bounds.low, point);
		bounds.high = glm::max(bounds.high, point);
		bounds.signature = hash_mix_double(hash_mix_double(bounds.signature, point.x), point.y);
	}
	return bounds;
}

// a triangle of a water surface in the world, taken when it lies nearly flat and reaches into the square between Low and High
void add_triangle(std::array<glm::dvec3, 3> const &Points, glm::dvec2 const &Low, glm::dvec2 const &High, std::vector<water_map::triangle> &Water)
{
	auto const &[a, b, c]{Points};
	auto const minx{std::min({a.x, b.x, c.x})};
	auto const maxx{std::max({a.x, b.x, c.x})};
	auto const minz{std::min({a.z, b.z, c.z})};
	auto const maxz{std::max({a.z, b.z, c.z})};
	if (false == ((maxx >= Low.x) && (minx <= High.x) && (maxz >= Low.y) && (minz <= High.y)))
		return;
	auto const normal{glm::cross(b - a, c - a)};
	auto const length{glm::length(normal)};
	if ((length > 0.0) && (std::abs(normal.y) < FLAT * length))
		return;
	Water.push_back(water_map::triangle{glm::dvec2{a.x, a.z}, glm::dvec2{b.x, b.z}, glm::dvec2{c.x, c.z}, static_cast<float>((a.y + b.y + c.y) / 3.0)});
}

} // namespace

namespace gfx
{

water_surroundings &water_surroundings::instance()
{
	static water_surroundings surroundings;
	return surroundings;
}

void water_surroundings::clear()
{
	m_map.clear();
	m_materials.clear();
	m_bodies.clear();
	m_built = false;
	m_signature = 0;
	m_triangles = 0;
	++m_version;
}

void water_surroundings::update(scene::basic_region *Region, glm::dvec3 const &Camera)
{
	if ((false == Global.gfx_water_fog) || (Region == nullptr))
	{
		if (m_built)
			clear();
		return;
	}
	glm::dvec2 const camera{Camera.x, Camera.z};
	auto const now{std::chrono::steady_clock::now()};
	auto const moved{(false == m_built) || (m_map.offset(camera) > MOVE_SHARE * m_map.size())};
	if ((false == moved) && (now - m_checktime < CHECK_EVERY))
		return;
	m_checktime = now;
	// where the map stays, the water is gathered around its middle, to be compared with what it was made of
	auto const centre{moved ? camera : m_map.corner() + glm::dvec2{0.5 * m_map.size()}};
	std::vector<water_map::triangle> water;
	gather(Region, centre, water);
	auto const signature{signature_of(water)};
	if ((false == moved) && (signature == m_signature))
		return;
	m_map.build(centre, water);
	m_built = true;
	m_signature = signature;
	m_triangles = water.size();
	++m_version;
	m_buildtime = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - now).count();
}

bool water_surroundings::is_water(material_handle const Material)
{
	if (Material == null_handle)
		return false;
	if (auto const known{m_materials.find(Material)}; known != m_materials.end())
		return known->second;
	auto const *material{dynamic_cast<opengl_material const *>(GfxRenderer->Material(Material))};
	if ((material == nullptr) || (material->shader == nullptr))
		return false;
	auto const shader{GfxRenderer->Shader_Name(material->shader)};
	auto const water{(shader == "water") || (shader == "water_specgloss")};
	m_materials.emplace(Material, water);
	return water;
}

void water_surroundings::gather_shape(scene::shape_node const &Shape, glm::dvec2 const &Low, glm::dvec2 const &High, std::vector<water_map::triangle> &Water)
{
	auto const &data{Shape.data()};
	if ((false == data.visible) || (false == is_water(data.material)))
		return;
	if (data.geometry == gfx::geometry_handle{0, 0})
	{
		// not made into geometry yet: the source of it, in world space
		for (std::size_t i = 0; i + 2 < data.vertices.size(); i += 3)
			add_triangle({data.vertices[i].position, data.vertices[i + 1].position, data.vertices[i + 2].position}, Low, High, Water);
		return;
	}
	if (auto const primitive{GfxRenderer->Primitive(data.geometry)}; (primitive != GL_TRIANGLES) && (primitive != -1))
		return;
	auto const &vertices{GfxRenderer->Vertices(data.geometry)};
	auto const &indices{GfxRenderer->Indices(data.geometry)};
	auto const count{indices.empty() ? vertices.size() : indices.size()};
	auto const point = [&data, &vertices, &indices](std::size_t const Index) { return data.origin + glm::dvec3{vertices[indices.empty() ? Index : indices[Index]].position}; };
	for (std::size_t i = 0; i + 2 < count; i += 3)
		add_triangle({point(i), point(i + 1), point(i + 2)}, Low, High, Water);
}

void water_surroundings::gather_terrain(glm::dvec2 const &Low, glm::dvec2 const &High, std::vector<water_map::triangle> &Water)
{
	if (false == EditorTerrain.active())
	{
		m_bodies.clear();
		return;
	}
	auto const &bodies{EditorTerrain.water()};
	m_bodies.resize(bodies.size());
	for (std::size_t index = 0; index < bodies.size(); ++index)
	{
		auto const &body{bodies[index]};
		if (body.outline.size() < 3)
			continue;
		// the bodies away from the map aren't cut into triangles at all, the others once, until their outline changes
		auto const box{bounds_of(body.outline)};
		if (false == ((box.high.x >= Low.x) && (box.low.x <= High.x) && (box.high.y >= Low.y) && (box.low.y <= High.y)))
			continue;
		auto &known{m_bodies[index]};
		if (known.signature != box.signature)
		{
			known.indices = heightmap::triangulate(body.outline);
			known.signature = box.signature;
		}
		auto const point = [&body](std::uint32_t const Index) {
			auto const &place{body.outline[Index]};
			return glm::dvec3{place.x, body.level, place.y};
		};
		auto const &indices{known.indices};
		for (std::size_t i = 0; i + 2 < indices.size(); i += 3)
			add_triangle({point(indices[i]), point(indices[i + 1]), point(indices[i + 2])}, Low, High, Water);
	}
}

void water_surroundings::gather(scene::basic_region *Region, glm::dvec2 const &Centre, std::vector<water_map::triangle> &Water)
{
	auto const half{0.5 * m_map.size()};
	glm::dvec2 const low{Centre - glm::dvec2{half}};
	glm::dvec2 const high{Centre + glm::dvec2{half}};
	// the sections are a copy: the list of the region is its own scratchpad
	auto const &found{Region->sections(glm::dvec3{Centre.x, 0.0, Centre.y}, static_cast<float>(half * std::numbers::sqrt2))};
	std::vector<scene::basic_section *> const sections{found.begin(), found.end()};
	for (auto const *section : sections)
	{
		for (auto const &shape : section->m_shapes)
			gather_shape(shape, low, high, Water);
		for (auto const &cell : section->m_cells)
		{
			for (auto const &shape : cell.m_shapesopaque)
				gather_shape(shape, low, high, Water);
			for (auto const &shape : cell.m_shapestranslucent)
				gather_shape(shape, low, high, Water);
		}
	}
	gather_terrain(low, high, Water);
}

std::string water_surroundings::info(glm::dvec3 const &Position) const
{
	if (false == m_built)
		return "no map of the water (gfx.water.fog)";
	auto const here{m_map.sample(glm::dvec2{Position.x, Position.z})};
	auto const nearest{here.distance < m_map.reach() ? std::format("the nearest water {:.0f} m away, at {:.1f} m", here.distance, here.level) : std::format("no water within {:.0f} m", m_map.reach())};
	return std::format("{}; the map: {} triangles of water, {} cells of {} of them water, made in {:.1f} ms", nearest, m_triangles, m_map.water_cells(), m_map.side() * m_map.side(), m_buildtime);
}

} // namespace gfx
