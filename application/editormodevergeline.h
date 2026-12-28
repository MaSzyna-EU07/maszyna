/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// GeoTools, Green strips: the ways along the tracks, for application/editormodevergeground.cpp and editormodevergeplants.cpp

#include "editor/editorGeometry.hpp"
#include "editor/editorTrackBed.hpp"
#include "world/Track.h"

#include <algorithm>
#include <cmath>
#include <set>
#include <utility>
#include <vector>

namespace verge_line
{

double constexpr axisStep{5.0}; // m between the points of the axes

inline glm::dvec2 PlanOf(glm::dvec3 const &point)
{
	return {point.x, point.z};
}

inline std::vector<glm::dvec2> PointsAlong(TTrack const &track, std::size_t const path)
{
	geometry::bezier const curve{track.m_paths[path]};
	auto const steps{std::max(1, static_cast<int>(std::ceil(curve.plan_length() / axisStep)))};
	std::vector<glm::dvec2> points;
	for (int i = 0; i <= steps; ++i)
		points.push_back(PlanOf(curve.point(static_cast<double>(i) / steps)));
	return points;
}

// the way a line of points ends
inline glm::dvec2 EndWay(std::vector<glm::dvec2> const &points)
{
	auto const way{points.back() - points[points.size() - 2]};
	auto const length{glm::length(way)};
	return length > 1e-9 ? way / length : glm::dvec2{0.0, 1.0};
}

// the path of the track which goes on straightest from the end of the points, turned to start there; empty for none
inline std::vector<glm::dvec2> PathOnward(TTrack const &track, std::vector<glm::dvec2> const &points)
{
	double constexpr joined{0.5}; // m between the ends of two tracks which meet
	auto const way{EndWay(points)};
	std::vector<glm::dvec2> best;
	auto straightest{0.5};
	for (std::size_t path = 0; path < track.m_paths.size(); ++path)
	{
		auto next{PointsAlong(track, path)};
		if (glm::distance(next.back(), points.back()) < glm::distance(next.front(), points.back()))
			std::ranges::reverse(next);
		if (glm::distance(next.front(), points.back()) > joined)
			continue;
		auto const chord{next[1] - next[0]};
		auto const straight{glm::dot(chord, way) / std::max(1e-9, glm::length(chord))};
		if (straight <= straightest)
			continue;
		straightest = straight;
		best = std::move(next);
	}
	return best;
}

// the points carried on over the tracks joined to the last one, straight on through the switches
inline void WalkOn(TTrack const *track, std::vector<glm::dvec2> &points, double const most)
{
	std::set<TTrack const *> passed{track};
	auto length{0.0};
	while (track != nullptr && length < most)
	{
		TTrack const *onward{nullptr};
		std::vector<glm::dvec2> next;
		for (auto const *joined : {track->CurrentNext(), track->CurrentPrev()})
		{
			if (joined == nullptr || joined->m_editorremoved || passed.contains(joined))
				continue;
			if (auto path{PathOnward(*joined, points)}; false == path.empty())
			{
				onward = joined;
				next = std::move(path);
				break;
			}
		}
		if (onward != nullptr)
		{
			passed.insert(onward);
			for (std::size_t i = 1; i < next.size(); ++i)
				length += glm::distance(next[i - 1], next[i]);
			points.insert(points.end(), next.begin() + 1, next.end());
		}
		track = onward;
	}
}

inline track_bed::Axis MeasuredAxis(std::vector<glm::dvec2> const &points)
{
	std::vector<track_bed::AxisPoint> made;
	for (auto const &point : points)
		made.emplace_back(point, 0.0, 0.0);
	return track_bed::Resampled(made, axisStep);
}

// whether a place of a bed is within reach of the line
class NearLine
{
  public:
	explicit NearLine(track_bed::Axis const &axis)
	{
		for (auto const &point : axis.points)
			for (int around = 0; around < 9; ++around)
				m_cells.insert({cellOf(point.x) + around % 3 - 1, cellOf(point.y) + around / 3 - 1});
	}
	bool Holds(glm::dvec2 const &place) const { return m_cells.contains({cellOf(place.x), cellOf(place.y)}); }
	// whether any of the rectangle is
	bool Meets(glm::dvec2 const &low, glm::dvec2 const &high) const
	{
		return std::ranges::any_of(m_cells, [&low, &high](std::pair<int, int> const &cell) {
			return cell.first >= cellOf(low.x) && cell.first <= cellOf(high.x) && cell.second >= cellOf(low.y) && cell.second <= cellOf(high.y);
		});
	}

  private:
	static int cellOf(double const value) { return static_cast<int>(std::floor(value / 200.0)); } // the farthest a strip reaches across, and a bed beyond

	std::set<std::pair<int, int>> m_cells;
};

} // namespace verge_line
