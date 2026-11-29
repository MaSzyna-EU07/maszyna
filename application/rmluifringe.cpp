/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/rmluifringe.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <map>

namespace rmlui
{
namespace
{

// the positions told apart to 1/256 of a pixel: the same point computed the same way is the same
constexpr float grid{256.f};
// shorter edges than that have no direction to speak of
constexpr float shortest{1e-4f};
// the corners sharper than a right angle get the strip at most this much wider than Width
constexpr float widest{2.f};

using point_key = std::array<std::int32_t, 2>;
using edge_key = std::array<std::int32_t, 4>;

point_key key_of(point const &Point)
{
	return {static_cast<std::int32_t>(std::lround(Point.x * grid)), static_cast<std::int32_t>(std::lround(Point.y * grid))};
}

// an edge of a triangle: from a to b, c the third vertex of the triangle; the key the same both ways
struct triangle_edge
{
	edge_key key;
	int a;
	int b;
	int c;
};

triangle_edge edge_of(std::span<point const> const Positions, int const A, int const B, int const C)
{
	auto const first{key_of(Positions[static_cast<std::size_t>(A)])};
	auto const second{key_of(Positions[static_cast<std::size_t>(B)])};
	if (second < first)
		return {{second[0], second[1], first[0], first[1]}, A, B, C};
	return {{first[0], first[1], second[0], second[1]}, A, B, C};
}

// an edge of the outline, with the direction out of the mesh
struct outline_edge
{
	int a;
	int b;
	point normal;
	bool straight; // horizontal or vertical
};

// the outline: the edges of the triangles no other triangle has
std::vector<outline_edge> outline_of(std::span<point const> const Positions, std::span<int const> const Indices)
{
	std::vector<triangle_edge> edges;
	edges.reserve(Indices.size());
	for (std::size_t first{0}; first + 2 < Indices.size(); first += 3)
	{
		auto const a{Indices[first]};
		auto const b{Indices[first + 1]};
		auto const c{Indices[first + 2]};
		edges.push_back(edge_of(Positions, a, b, c));
		edges.push_back(edge_of(Positions, b, c, a));
		edges.push_back(edge_of(Positions, c, a, b));
	}
	std::ranges::sort(edges, {}, &triangle_edge::key);

	std::vector<outline_edge> outline;
	auto run{edges.begin()};
	while (run != edges.end())
	{
		auto const next{std::ranges::find_if(run, edges.end(), [&run](triangle_edge const &Edge) { return Edge.key != run->key; })};
		auto const single{next - run == 1};
		auto const &edge{*run};
		run = next;
		if (false == single)
			continue;
		auto const &a{Positions[static_cast<std::size_t>(edge.a)]};
		auto const &b{Positions[static_cast<std::size_t>(edge.b)]};
		auto const &c{Positions[static_cast<std::size_t>(edge.c)]};
		auto const dx{b.x - a.x};
		auto const dy{b.y - a.y};
		auto const length{std::hypot(dx, dy)};
		if (length < shortest)
			continue;
		point normal{dy / length, -dx / length};
		// away from the rest of the triangle
		if (normal.x * (c.x - a.x) + normal.y * (c.y - a.y) > 0.f)
			normal = {-normal.x, -normal.y};
		auto const straight{std::abs(dx) < shortest || std::abs(dy) < shortest};
		outline.emplace_back(edge.a, edge.b, normal, straight);
	}
	return outline;
}

// the sum of the directions out of the mesh of the edges of the outline at a place
struct place_normal
{
	point sum;
	int edges{0};
};

} // namespace

fringe fringe_of(std::span<point const> const Positions, std::span<int const> const Indices, float const Width)
{
	fringe strip;
	auto const outline{outline_of(Positions, Indices)};
	if (outline.empty())
		return strip;

	// summed by the place, not by the vertex: where the sides of a corner are made of vertices of their own (the background of a
	// box and its border), the strip still goes round the corner from one side to the other
	std::map<point_key, place_normal> places;
	std::vector<bool> edged(Positions.size(), false);
	for (auto const &edge : outline)
	{
		for (auto const vertex : {edge.a, edge.b})
		{
			auto &normal{places[key_of(Positions[static_cast<std::size_t>(vertex)])]};
			normal.sum.x += edge.normal.x;
			normal.sum.y += edge.normal.y;
			++normal.edges;
			edged[static_cast<std::size_t>(vertex)] = true;
		}
	}
	// the outer side of the strip at each vertex of the outline: the average of the directions of the edges at its place, longer
	// at a corner (mitred, as imgui does it) so the strip is as wide along both edges
	auto const count{static_cast<int>(Positions.size())};
	std::vector<int> outer(Positions.size(), -1);
	for (int vertex{0}; vertex < count; ++vertex)
	{
		if (false == edged[static_cast<std::size_t>(vertex)])
			continue;
		auto const &position{Positions[static_cast<std::size_t>(vertex)]};
		auto const &normal{places.at(key_of(position))};
		point const average{normal.sum.x / static_cast<float>(normal.edges), normal.sum.y / static_cast<float>(normal.edges)};
		auto const lengthsquared{average.x * average.x + average.y * average.y};
		auto const scale{Width / std::max(lengthsquared, 1.f / (widest * widest))};
		outer[static_cast<std::size_t>(vertex)] = count + static_cast<int>(strip.sources.size());
		strip.sources.push_back(vertex);
		strip.positions.emplace_back(position.x + average.x * scale, position.y + average.y * scale);
	}
	for (auto const &edge : outline)
	{
		auto &triangles{edge.straight ? strip.straight : strip.curved};
		auto const outera{outer[static_cast<std::size_t>(edge.a)]};
		auto const outerb{outer[static_cast<std::size_t>(edge.b)]};
		triangles.insert(triangles.end(), {edge.a, edge.b, outerb, edge.a, outerb, outera});
	}
	return strip;
}

} // namespace rmlui
