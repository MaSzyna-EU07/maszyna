/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the lines the arcing of the pantographs (catenary.arcing, world/catenary_arcing.h) is drawn with: the streaks of the sparks and the
// cores of the arcs, added to the picture by the program of the wires

#pragma once

#include "rendering/geometrybank.h"
#include "utilities/utilities.h"
#include "world/catenary_arcing.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <span>

namespace gfx
{

// the groups of the lines, each of one colour: the sparks by their heat, the hottest first, then the cores of the arcs
inline constexpr std::size_t sparkHeats{4};
inline constexpr std::size_t arcingGroups{sparkHeats + 1};
// the streak of a spark is at least this long, metres, so that the slow ones are seen too
inline constexpr float shortestStreak{0.03f};

inline std::size_t SparkGroup(float const heat)
{
	return static_cast<std::size_t>(std::clamp(static_cast<int>((1.f - heat) * static_cast<float>(sparkHeats)), 0, static_cast<int>(sparkHeats) - 1));
}

// a line around the origin the points are relative to
inline void AddLine(vertex_array &vertices, glm::vec3 const &from, glm::vec3 const &to)
{
	vertices.emplace_back(from, glm::vec3{0.f, 1.f, 0.f}, glm::vec2{});
	vertices.emplace_back(to, glm::vec3{0.f, 1.f, 0.f}, glm::vec2{});
}

// the streak behind a spark: its way in the last step
inline void AddSpark(vertex_array &vertices, catenary_arcing::spark const &spark, glm::dvec3 const &origin)
{
	glm::vec3 const head{spark.position - origin};
	glm::vec3 tail{spark.previous - origin};
	if (glm::length(head - tail) < shortestStreak)
	{
		tail = head - (glm::length(spark.velocity) > 1e-3f ? glm::normalize(spark.velocity) : glm::vec3{0.f, 1.f, 0.f}) * shortestStreak;
	}
	AddLine(vertices, tail, head);
}

// the core of an arc: a few short zigzags from the point of the contact, others each time, a line of them up to half of reach along
// each axis
inline void AddArc(vertex_array &vertices, catenary_arcing::arc const &arc, glm::dvec3 const &origin, float const reach)
{
	glm::vec3 const centre{arc.position - origin};
	for (int strand = 0; strand < 5; ++strand)
	{
		auto point{centre};
		for (int step = 0; step < 4; ++step)
		{
			auto const x{static_cast<float>(LocalRandom(-1.0, 1.0))};
			auto const y{static_cast<float>(LocalRandom(-1.0, 1.0))};
			auto const z{static_cast<float>(LocalRandom(-1.0, 1.0))};
			auto const next{point + glm::vec3{x, y, z} * reach * 0.5f};
			AddLine(vertices, point, next);
			point = next;
		}
	}
}

class ArcingLines
{
  public:
	// the lines of the sparks and the arcs there are now, made anew once the simulation moved them on. false: there are none
	bool Update(glm::dvec3 const &camera)
	{
		auto const &sparks{catenary_arcing::sparks()};
		auto const &arcs{catenary_arcing::arcs()};
		if (sparks.empty() && arcs.empty())
		{
			return false;
		}
		if (revision == catenary_arcing::revision())
		{
			return true;
		}
		revision = catenary_arcing::revision();
		origin = camera;
		for (auto &group : groups)
		{
			group.clear();
		}
		for (auto const &spark : sparks)
		{
			AddSpark(groups[SparkGroup(spark.heat)], spark, origin);
		}
		auto const &size{catenary_arcing::parameters().arc_core_size};
		for (auto const &arc : arcs)
		{
			AddArc(groups[sparkHeats], arc, origin, size[0] + size[1] * arc.intensity);
		}
		return true;
	}
	// the point the lines are relative to: the camera as they were made. they stay as they are for the other views of the frame, and as
	// long as catenary_arcing::update() isn't called (the editor), while the cameras are elsewhere
	glm::dvec3 const &Origin() const
	{
		return origin;
	}
	// the lines of a group, a pair of vertices each
	std::span<basic_vertex const> Vertices(std::size_t const group) const
	{
		return groups[group];
	}
	// the colour of a group (data/traction_arcing.txt), encoded; above 1 it's brighter than white, for the bloom
	static glm::vec4 Colour(std::size_t const group)
	{
		auto const &settings{catenary_arcing::parameters()};
		return (group < sparkHeats ? settings.spark_color[group] : settings.core_color);
	}

  private:
	std::array<vertex_array, arcingGroups> groups;
	glm::dvec3 origin{0.0};
	std::size_t revision{0};
};

} // namespace gfx
