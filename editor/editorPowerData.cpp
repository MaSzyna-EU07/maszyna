/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorPowerData.hpp"

#include <cmath>
#include <cstddef>
#include <numbers>

#include "editor/editorGeoLines.hpp"

namespace power_data
{

namespace
{

constexpr double straightOn{std::numbers::pi / 180.0}; // rad, a turn smaller than this isn't a bend
constexpr double samePoint{0.01}; // m
constexpr double shortestSpan{1.0}; // m, a shorter one isn't a span of a line

// the angle the line turns by at B on its way from A to C
double turnAt(glm::dvec2 const &A, glm::dvec2 const &B, glm::dvec2 const &C)
{
	auto const in{B - A};
	auto const out{C - B};
	return std::abs(std::atan2(in.x * out.y - in.y * out.x, in.x * out.x + in.y * out.y));
}

// the points of the line poles have to stand at: its ends and its bends
std::vector<glm::dvec2> cornersOf(std::vector<glm::dvec2> const &Points)
{
	std::vector<glm::dvec2> corners{Points.front()};
	for (std::size_t i = 1; i + 1 < Points.size(); ++i)
	{
		if (glm::distance(Points[i], corners.back()) < samePoint)
			continue;
		if (turnAt(corners.back(), Points[i], Points[i + 1]) > straightOn)
			corners.push_back(Points[i]);
	}
	if (glm::distance(Points.back(), corners.back()) >= samePoint)
		corners.push_back(Points.back());
	return corners;
}

} // namespace

std::optional<Voltage> VoltageOf(std::string_view const Kind)
{
	if (false == Kind.starts_with("linia elektroenergetyczna"))
		return std::nullopt;
	if (Kind.find("średniego") != std::string_view::npos)
		return Voltage::medium;
	if (Kind.find("najwyższego") != std::string_view::npos)
		return Voltage::highest;
	if (Kind.find("wysokiego") != std::string_view::npos)
		return Voltage::high;
	return std::nullopt;
}

double UsualSpan(Voltage const Of)
{
	switch (Of)
	{
	case Voltage::medium:
		return 100.0;
	case Voltage::high:
		return 300.0;
	default:
		return 400.0;
	}
}

std::vector<Line> LinesOf(std::vector<geo_data::Feature> const &Lines)
{
	std::vector<Line> made;
	for (auto const &line : geo_data::JoinLines(Lines))
		if (auto const voltage{VoltageOf(line.kind)})
			made.emplace_back(*voltage, line.parts.front());
	return made;
}

std::vector<glm::dvec2> Poles(Line const &Of, double const Span)
{
	std::vector<glm::dvec2> poles;
	if (Of.points.size() < 2 || false == std::isfinite(Span) || Span < shortestSpan)
		return poles;
	auto const corners{cornersOf(Of.points)};
	poles.push_back(corners.front());
	for (std::size_t i = 1; i < corners.size(); ++i)
	{
		auto const spans{static_cast<int>(std::ceil(glm::distance(corners[i - 1], corners[i]) / Span - 1e-9))};
		for (int span = 1; span < spans; ++span)
			poles.push_back(glm::mix(corners[i - 1], corners[i], static_cast<double>(span) / spans));
		poles.push_back(corners[i]);
	}
	return poles;
}

} // namespace power_data
