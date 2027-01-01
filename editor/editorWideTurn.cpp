/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorWideTurn.hpp"

#include <algorithm>
#include <cmath>

namespace alignment
{

namespace
{

constexpr double kFilling{1e6}; // a radius larger than any room: the arc fills it

} // namespace

std::vector<vertex> turn_vertices(design const &Between, vertex const &Whole, double const Turn)
{
	auto halved{Between};
	halved.vertices = {Whole};
	if (false == is_wide(Turn) || Whole.compound)
		return halved.vertices;
	halved.vertices.front().radius = kFilling;
	if (false == split_turn(halved, false))
		return {Whole};
	auto &first{halved.vertices.front()};
	auto &last{halved.vertices.back()};
	first.position = glm::dvec2{halved.start.x, halved.start.z} + glm::normalize(halved.start_direction) * first.offset;
	last.position = glm::dvec2{halved.end.x, halved.end.z} - glm::normalize(halved.end_direction) * last.offset;
	return halved.vertices;
}

bool wide_turn::take(design &Design, double const Turn, double const Length)
{
	halves = is_wide(Turn) && split_curve(Design, Turn, Length);
	return halves;
}

void wide_turn::recognise(design const &Design, result const &Result)
{
	halves = Design.vertices.size() == 2 && Result.curves.size() == 2 && Result.curves.front().curvature_out > 0.0 && halves_of_turn(Design);
}

bool wide_turn::joined(design const &Design) const
{
	return halves && halves_of_turn(Design);
}

void wide_turn::settle(design &Design)
{
	// one going on from the curve beside it is laid by that curve
	if (Design.start_curved || Design.end_curved)
		return;
	if (straights_miss(Design))
		halves = split_turn(Design, false);
	else if (joined(Design))
		settle_turn(Design);
}

void wide_turn::follow(design &Design, int const Half) const
{
	auto &vertices{Design.vertices};
	if (false == halves || vertices.size() != 2 || Half < 0 || Half > 1)
		return;
	auto const &from{vertices[Half]};
	auto &other{vertices[1 - Half]};
	other.radius = from.radius;
	other.cant = from.cant;
	other.speed = from.speed;
}

void wide_turn::slide(design &Design, design const &From, bool const Atend, glm::dvec2 const &Point, bool const Filling) const
{
	Design.vertices = From.vertices;
	glm::dvec2 const start{Design.start.x, Design.start.z};
	glm::dvec2 const end{Design.end.x, Design.end.z};
	auto const offset{Atend ? glm::dot(end - Point, glm::normalize(Design.end_direction)) : glm::dot(Point - start, glm::normalize(Design.start_direction))};
	slide_turn(Design, Atend, std::max(0.1, offset));
	if (Filling)
		for (auto &half : Design.vertices)
			half.radius = kFilling;
}

void last_laid::keep(design const &Design, result const &Result)
{
	if (false == Result.valid)
		return;
	laid = Design;
	back = false;
}

bool last_laid::restore(design &Design)
{
	if (false == laid.has_value())
		return false;
	Design = *laid;
	back = true;
	return true;
}

} // namespace alignment
