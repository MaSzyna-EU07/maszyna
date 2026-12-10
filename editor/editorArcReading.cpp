/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorArcReading.hpp"

#include "editor/editorGeometry.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

namespace arc_reading
{

namespace
{

// [m] the radius is read over this much of the track at least: a kink where two pieces meet doesn't read as a sharp curve
double constexpr kWindow{10.0};

// the angle from one heading to the next, in (-pi, pi]
double turnBetween(double const From, double const To)
{
	auto turn{std::remainder(To - From, 2.0 * std::numbers::pi)};
	if (turn <= -std::numbers::pi)
		turn += 2.0 * std::numbers::pi;
	return turn;
}

// the steps between the points of a line: their headings, lengths and the turn to each from the first one
struct Steps
{
	std::vector<double> lengths;
	std::vector<double> turned; // [rad] signed, from the heading of the first step

	explicit Steps(std::vector<glm::dvec2> const &Line)
	{
		double heading{0.0};
		for (std::size_t i = 1; i < Line.size(); ++i)
		{
			auto const step{Line[i] - Line[i - 1]};
			auto const length{glm::length(step)};
			if (length < 1e-6)
				continue;
			auto const next{std::atan2(step.y, step.x)};
			turned.push_back(turned.empty() ? 0.0 : turned.back() + turnBetween(heading, next));
			lengths.push_back(length);
			heading = next;
		}
	}

	// [rad] both ways added up. the headings of the steps tell the turn from the middle of the first one to the middle of the last
	// one: the half steps at the ends turn as the line does on average
	double Turn() const
	{
		double turn{0.0};
		double between{0.0};
		for (std::size_t i = 1; i < turned.size(); ++i)
		{
			turn += std::abs(turned[i] - turned[i - 1]);
			between += 0.5 * (lengths[i - 1] + lengths[i]);
		}
		if (between <= 0.0)
			return turn;
		auto const whole{between + 0.5 * (lengths.front() + lengths.back())};
		return turn * whole / between;
	}

	// [m] the smallest radius over kWindow of the line, or over the whole of a shorter one; infinity for none
	double Sharpest() const
	{
		auto sharpest{std::numeric_limits<double>::infinity()};
		for (std::size_t from = 0; from + 1 < lengths.size(); ++from)
		{
			// from the middle of the step From to the middle of the step To
			double length{0.5 * lengths[from]};
			auto to{from + 1};
			while (to + 1 < lengths.size() && length + 0.5 * lengths[to] < kWindow)
			{
				length += lengths[to];
				++to;
			}
			length += 0.5 * lengths[to];
			if (auto const turn{std::abs(turned[to] - turned[from])}; turn > 1e-12)
				sharpest = std::min(sharpest, length / turn);
			if (to + 1 >= lengths.size())
				break;
		}
		return sharpest;
	}
};

} // namespace

std::vector<glm::dvec2> PlanPoints(segment_data const &Path, int const Parts)
{
	std::vector<glm::dvec2> points;
	auto const take = [&points, Parts](segment_data const &Piece) {
		geometry::bezier const curve{Piece};
		for (int i = points.empty() ? 0 : 1; i <= Parts; ++i)
			points.push_back(geometry::plan_of(curve.point(static_cast<double>(i) / Parts)));
	};
	if (Path.pieces.empty())
		take(Path);
	for (auto const &piece : Path.pieces)
		take(piece);
	return points;
}

Reading Read(std::vector<std::vector<glm::dvec2>> const &Lines)
{
	Reading reading;
	auto sharpest{std::numeric_limits<double>::infinity()};
	for (auto const &line : Lines)
	{
		Steps const steps{line};
		for (auto const length : steps.lengths)
			reading.length += length;
		reading.turn += steps.Turn();
		sharpest = std::min(sharpest, steps.Sharpest());
	}
	reading.sharpest = sharpest > kStraightRadius ? 0.0 : sharpest;
	return reading;
}

} // namespace arc_reading
