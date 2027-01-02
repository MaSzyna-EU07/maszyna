/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "model/meshclip.h"

#include <array>
#include <cstdint>
#include <numeric>

namespace
{

// a corner of the cut mesh: a place on the edge between two vertices of the whole one
struct Corner
{
	std::size_t from{0};
	std::size_t to{0};
	float part{0.f};
};

// the part of a triangle on the near side of the plane, as a polygon: a triangle cut by a plane has at most 4 corners
struct Polygon
{
	std::array<Corner, 4> corners;
	std::size_t count{0};

	void Add(Corner const &Added)
	{
		corners[count] = Added;
		++count;
	}
};

// Beyond: how far past the plane each vertex of the triangle is, negative on the near side
Polygon cutTriangle(std::array<std::size_t, 3> const &Triangle, std::array<float, 3> const &Beyond)
{
	Polygon polygon;
	for (std::size_t side{0}; side < Triangle.size(); ++side)
	{
		auto const next{(side + 1) % Triangle.size()};
		auto const kept{Beyond[side] <= 0.f};
		if (kept)
		{
			polygon.Add({Triangle[side], Triangle[side], 0.f});
		}
		if (kept != (Beyond[next] <= 0.f))
		{
			polygon.Add({Triangle[side], Triangle[next], Beyond[side] / (Beyond[side] - Beyond[next])});
		}
	}
	return polygon;
}

gfx::basic_vertex cornerVertex(std::span<gfx::basic_vertex const> const Vertices, Corner const &At)
{
	auto const &from{Vertices[At.from]};
	auto const &to{Vertices[At.to]};
	gfx::basic_vertex vertex{glm::mix(from.position, to.position, At.part), glm::mix(from.normal, to.normal, At.part), glm::mix(from.texture, to.texture, At.part)};
	// the handedness is that of the triangle
	vertex.tangent = glm::vec4{glm::mix(glm::vec3{from.tangent}, glm::vec3{to.tangent}, At.part), from.tangent.w};
	return vertex;
}

} // namespace

namespace gfx
{

ClippedMesh ClipTriangles(std::span<basic_index const> const Indices, std::span<basic_vertex const> const Vertices, std::span<vertex_userdata const> const Userdata, glm::vec3 const &Axis, float const Distance)
{
	// the polygon as a fan of two triangles
	constexpr std::array<std::size_t, 6> fan{0, 1, 2, 0, 2, 3};
	auto const count{(Indices.empty() ? Vertices.size() : Indices.size()) / 3};
	ClippedMesh clipped;
	clipped.vertices.reserve(count * fan.size());
	clipped.userdata.reserve(Userdata.empty() ? 0 : count * fan.size());
	for (std::size_t first{0}; first < count * 3; first += 3)
	{
		std::array<std::size_t, 3> triangle{};
		std::array<float, 3> beyond{};
		for (std::size_t corner{0}; corner < triangle.size(); ++corner)
		{
			triangle[corner] = Indices.empty() ? first + corner : Indices[first + corner];
			beyond[corner] = glm::dot(Axis, Vertices[triangle[corner]].position) - Distance;
		}
		auto const polygon{cutTriangle(triangle, beyond)};
		for (auto const point : fan)
		{
			// past the corners of the polygon its first one comes again, for a triangle with no area
			auto const &corner{polygon.corners[point < polygon.count ? point : 0]};
			clipped.vertices.emplace_back(cornerVertex(Vertices, corner));
			if (false == Userdata.empty())
			{
				clipped.userdata.emplace_back(vertex_userdata{glm::mix(Userdata[corner.from].data, Userdata[corner.to].data, corner.part)});
			}
		}
	}
	clipped.indices.resize(clipped.vertices.size());
	std::iota(clipped.indices.begin(), clipped.indices.end(), basic_index{0});
	return clipped;
}

} // namespace gfx
