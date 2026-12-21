/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <glm/glm.hpp>

#include "world/worldgeometry.h"

// the vertical and the ground at a point of the current body, for the code that took +y of the world for up and its (x, z) for the
// ground (the roads, their junctions and points, the level crossings). on the plane each gives exactly what that code computed, bit
// for bit; on a curved body (world.planet), where the y of the world is far from the vertical, they go along the vertical there
namespace world_geometry {

// the vertical at the point: exactly (0, 1, 0) on the plane
inline glm::dvec3 up_at(glm::dvec3 const &Point) {
	auto const &body{current_body()};
	if (false == body.curved())
		return {0.0, 1.0, 0.0};
	return body.up(Point);
}

// the share of the vector across the vertical at the point, what of it lies on the ground: (x, 0, z) on the plane
inline glm::dvec3 level_at(glm::dvec3 const &Point, glm::dvec3 const &Vector) {
	auto const &body{current_body()};
	if (false == body.curved())
		return {Vector.x, 0.0, Vector.z};
	auto const up{body.up(Point)};
	return Vector - up * glm::dot(up, Vector);
}

// how far the vector goes up along the vertical at the point: its y on the plane
inline double rise_at(glm::dvec3 const &Point, glm::dvec3 const &Vector) {
	auto const &body{current_body()};
	if (false == body.curved())
		return Vector.y;
	return glm::dot(body.up(Point), Vector);
}

// the vector, or the point, moved by Height up along the vertical at the point At: its y alone on the plane
inline void raise_at(glm::dvec3 &Vector, glm::dvec3 const &At, double const Height) {
	auto const &body{current_body()};
	if (false == body.curved()) {
		Vector.y += Height;
		return;
	}
	Vector += Height * body.up(At);
}

// a level vector square to the direction at the point, to the left of it (with the direction along +z, +x of the plane), as long as
// the level share of the direction: exactly (z, 0, -x) on the plane
inline glm::dvec3 level_left(glm::dvec3 const &Point, glm::dvec3 const &Direction) {
	auto const &body{current_body()};
	if (false == body.curved())
		return {Direction.z, 0.0, -Direction.x};
	return glm::cross(body.up(Point), Direction);
}

// where the point lies seen from above: x and z of it in the plan of the scenery (plan_point), those of the world on the plane
inline glm::dvec2 plan_xz(glm::dvec3 const &Point) {
	auto const plan{plan_point(Point)};
	return {plan.x, plan.z};
}

// where the vector goes seen from above: x and z of it in the plan of the scenery (plan_vector), those of the world on the plane
inline glm::dvec2 plan_xz_vector(glm::dvec3 const &Vector) {
	auto const plan{plan_vector(Vector)};
	return {plan.x, plan.z};
}

// a direction on the ground given seen from above, x and z of the plan of the scenery, as a vector of the world lying level at the
// point, as long as the direction: (x, 0, z) on the plane
inline glm::dvec3 plan_level(glm::dvec3 const &Point, glm::dvec2 const &Direction) {
	if (false == current_body().curved())
		return {Direction.x, 0.0, Direction.y};
	auto const level{level_at(Point, plan_world_vector(glm::dvec3{Direction.x, 0.0, Direction.y}))};
	auto const length{glm::length(level)};
	return length > 0.0 ? level * (glm::length(Direction) / length) : level;
}

} // namespace world_geometry
