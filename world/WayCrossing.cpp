/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/WayCrossing.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <tuple>
#include <utility>

#include "world/Fouling.h"

namespace waycrossing
{

namespace
{

glm::dvec2 plan(glm::dvec3 const &point)
{
	return {point.x, point.z};
}

// a stretch of one way within the room of the other one: its points, the stretch of the other way nearest to them, and
// where the two come nearest
struct Run
{
	std::size_t first{0};
	std::size_t last{0};
	double footLow{0.0}; // [m] along the other way
	double footHigh{0.0};
	double nearest{0.0}; // [m] the least distance in the plan
	glm::dvec3 point{0.0};
	double angle{0.0};
};

// the direction of the polyline in the plan at its point Index, or of its segment from it
glm::dvec2 direction_at(std::vector<glm::dvec3> const &points, std::size_t const index)
{
	auto const before{index > 0 ? index - 1 : index};
	auto const after{std::min(index + 1, points.size() - 1)};
	return plan(points[after]) - plan(points[before]);
}

// [rad] between two directions in the plan, folded into 0 to a right angle; a right angle where either is none
double angle_between(glm::dvec2 const &first, glm::dvec2 const &second)
{
	auto const lengths{glm::length(first) * glm::length(second)};
	if (lengths < 1e-12)
	{
		return 0.5 * std::numbers::pi;
	}
	return std::acos(std::clamp(std::abs(glm::dot(first, second)) / lengths, 0.0, 1.0));
}

// the stretches of the way One within the room of the way Other
class RunFinder
{
public:
	RunFinder(Way const &one, std::vector<double> const &oneAlong, Way const &other, std::vector<double> const &otherAlong, Rules const &rules)
	    : m_one{one}, m_oneAlong{oneAlong}, m_other{other}, m_otherAlong{otherAlong}, m_rules{rules}
	{
	}

	std::vector<Run> find()
	{
		std::vector<Run> runs;
		if (m_one.points.empty() || m_other.points.size() < 2)
		{
			return runs;
		}
		auto const reach{m_one.halfWidth + m_other.halfWidth};
		bool open{false};
		for (std::size_t index = 0; index < m_one.points.size(); ++index)
		{
			double distance;
			std::size_t segment;
			auto const foot{fouling::nearest_on(m_other.points, m_one.points[index], distance, segment)};
			auto const inside{distance < reach && std::abs(m_one.points[index].y - foot.y) < m_rules.height};
			if (false == inside)
			{
				open = false;
				continue;
			}
			auto const footAlong{m_otherAlong[segment] + glm::length(plan(foot) - plan(m_other.points[segment]))};
			if (false == open)
			{
				open = true;
				runs.emplace_back(Run{index, index, footAlong, footAlong, distance, 0.5 * (m_one.points[index] + foot), 0.0});
				runs.back().angle = angle_between(direction_at(m_one.points, index), plan(m_other.points[segment + 1]) - plan(m_other.points[segment]));
				continue;
			}
			extend(runs.back(), index, segment, footAlong, distance, foot);
		}
		return runs;
	}

	// [m] along the way One where the run begins and ends: from the point before its first one to the point after its last
	// one, the room is entered and left between them
	std::pair<double, double> span(Run const &run) const
	{
		auto const from{run.first > 0 ? run.first - 1 : run.first};
		auto const to{std::min(run.last + 1, m_one.points.size() - 1)};
		return {m_oneAlong[from], m_oneAlong[to]};
	}

private:
	void extend(Run &run, std::size_t const index, std::size_t const segment, double const footAlong, double const distance, glm::dvec3 const &foot) const
	{
		run.last = index;
		run.footLow = std::min(run.footLow, footAlong);
		run.footHigh = std::max(run.footHigh, footAlong);
		if (distance >= run.nearest)
		{
			return;
		}
		run.nearest = distance;
		run.point = 0.5 * (m_one.points[index] + foot);
		run.angle = angle_between(direction_at(m_one.points, index), plan(m_other.points[segment + 1]) - plan(m_other.points[segment]));
	}

	Way const &m_one;
	std::vector<double> const &m_oneAlong;
	Way const &m_other;
	std::vector<double> const &m_otherAlong;
	Rules const &m_rules;
};

// whether the end of the way One at its point Index meets an end of the way Other, within the room of both
bool end_meets(Way const &one, std::size_t const index, Way const &other)
{
	auto const reach{one.halfWidth + other.halfWidth};
	auto const point{plan(one.points[index])};
	return glm::length(point - plan(other.points.front())) < reach || glm::length(point - plan(other.points.back())) < reach;
}

// whether the run of the way One takes in an end of it which meets an end of the other way
bool at_shared_end(Run const &run, Way const &one, Way const &other)
{
	return (run.first == 0 && end_meets(one, 0, other)) || (run.last + 1 == one.points.size() && end_meets(one, run.last, other));
}

} // namespace

std::vector<double> Distances(std::vector<glm::dvec3> const &points)
{
	std::vector<double> result;
	result.reserve(points.size());
	auto along{0.0};
	for (std::size_t index = 0; index < points.size(); ++index)
	{
		if (index > 0)
		{
			along += glm::length(plan(points[index]) - plan(points[index - 1]));
		}
		result.emplace_back(along);
	}
	return result;
}

std::vector<Overlap> FindOverlaps(Way const &first, Way const &second, Rules const &rules)
{
	std::vector<Overlap> result;
	auto const firstAlong{Distances(first.points)};
	auto const secondAlong{Distances(second.points)};
	RunFinder firstFinder{first, firstAlong, second, secondAlong, rules};
	RunFinder secondFinder{second, secondAlong, first, firstAlong, rules};
	auto const firstRuns{firstFinder.find()};
	if (firstRuns.empty())
	{
		return result;
	}
	auto const secondRuns{secondFinder.find()};
	for (auto const &run : firstRuns)
	{
		if (run.angle < rules.angle || (rules.sharedEnds && at_shared_end(run, first, second)))
		{
			continue;
		}
		Overlap overlap;
		std::tie(overlap.fromFirst, overlap.toFirst) = firstFinder.span(run);
		overlap.fromSecond = run.footLow;
		overlap.toSecond = run.footHigh;
		overlap.point = run.point;
		overlap.angle = run.angle;
		// the stretch of the second way within the room of the first one, which this one is nearest to
		auto const matching{std::ranges::find_if(secondRuns, [&secondFinder, &run](Run const &candidate) {
			auto const [from, to]{secondFinder.span(candidate)};
			return from <= run.footHigh && to >= run.footLow;
		})};
		if (matching != secondRuns.end())
		{
			if (rules.sharedEnds && at_shared_end(*matching, second, first))
			{
				continue;
			}
			std::tie(overlap.fromSecond, overlap.toSecond) = secondFinder.span(*matching);
		}
		result.emplace_back(overlap);
	}
	return result;
}

} // namespace waycrossing
