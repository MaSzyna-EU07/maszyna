/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/castersides.h"

#include <iterator>
#include <tuple>

namespace gfx
{

namespace
{

// twice the area of the triangle, positive when Second lies to the left of the line from Origin through First
double leftTurn(glm::dvec2 const &Origin, glm::dvec2 const &First, glm::dvec2 const &Second)
{
	return (First.x - Origin.x) * (Second.y - Origin.y) - (First.y - Origin.y) * (Second.x - Origin.x);
}

// the convex outline of the points, counterclockwise, without the points lying on its sides (the monotone chain of Andrew)
std::vector<glm::dvec2> convexOutline(std::vector<glm::dvec2> Points)
{
	std::ranges::sort(Points, [](glm::dvec2 const &Left, glm::dvec2 const &Right) { return std::tie(Left.x, Left.y) < std::tie(Right.x, Right.y); });
	if (Points.size() < 3)
		return Points;
	std::vector<glm::dvec2> outline(Points.size() * 2);
	std::size_t count{0};
	// the point goes on the chain, after the points before it which don't turn left towards it are taken off (down to Floor)
	auto const add = [&outline, &count](glm::dvec2 const &Point, std::size_t const Floor) {
		while ((count >= Floor + 2) && (leftTurn(outline[count - 2], outline[count - 1], Point) <= 0.0))
			--count;
		outline[count] = Point;
		++count;
	};
	for (auto const &point : Points)
		add(point, 0);
	auto const lower{count - 1};
	for (auto point{std::next(Points.rbegin())}; point != Points.rend(); ++point)
		add(*point, lower);
	// the last point is the first one again
	outline.resize(count - 1);
	return outline;
}

} // namespace

std::vector<glm::vec4> CasterSides(std::span<glm::vec4 const> const Receivers, glm::dvec3 const &Camera, glm::mat3 const &Lightrotation, float const Margin, std::size_t const Most)
{
	// the axes across the light, the first two rows of the rotation
	glm::dvec3 const across{Lightrotation[0][0], Lightrotation[1][0], Lightrotation[2][0]};
	glm::dvec3 const up{Lightrotation[0][1], Lightrotation[1][1], Lightrotation[2][1]};
	std::vector<glm::dvec2> points;
	points.reserve(Receivers.size());
	for (auto const &receiver : Receivers)
		points.emplace_back(glm::dot(across, glm::dvec3{receiver}), glm::dot(up, glm::dvec3{receiver}));
	auto const outline{convexOutline(std::move(points))};
	std::vector<glm::vec4> sides;
	if ((outline.size() < 3) || (outline.size() > Most))
		return sides;
	for (std::size_t corner = 0; corner < outline.size(); ++corner)
	{
		auto const &from{outline[corner]};
		auto const edge{outline[(corner + 1) % outline.size()] - from};
		// in: to the left of a side of the outline going counterclockwise
		auto const in{glm::dvec2{-edge.y, edge.x} / glm::length(edge)};
		auto const normal{across * in.x + up * in.y};
		// a point of the world less the camera, across the light, less the corner, along the side's normal
		sides.emplace_back(glm::vec3{normal}, static_cast<float>(static_cast<double>(Margin) - glm::dot(in, from) - glm::dot(normal, Camera)));
	}
	return sides;
}

bool SidesHold(std::span<glm::vec4 const> const Sides, std::span<glm::vec4 const> const Receivers, glm::dvec3 const &Camera, float const Reach)
{
	return std::ranges::all_of(Sides, [&](glm::vec4 const &Side) {
		return std::ranges::all_of(Receivers, [&](glm::vec4 const &Point) { return glm::dot(glm::dvec3{Side}, glm::dvec3{Point} + Camera) + static_cast<double>(Side.w) >= static_cast<double>(Reach); });
	});
}

} // namespace gfx
