/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <vector>
#include <glm/glm.hpp>

#include "world/Segment.h"

// the curve of a stretch of track as the plan of its paths tells it, roughly: the inspector of the editor shows it for the tracks
// selected, the filter of the selection tells the straights from the curves by it
namespace arc_reading
{

// [m] a curve flatter than this is taken for a straight
double constexpr kStraightRadius{20000.0};

struct Reading
{
	double length{0.0}; // [m] in the plan
	double turn{0.0}; // [rad] how far the stretch turns, both ways added up
	double sharpest{0.0}; // [m] the smallest radius along it, 0 for a straight

	bool Straight() const { return sharpest == 0.0; }
	// [m] the radius the stretch would have as one arc, 0 for a straight
	double MeanRadius() const { return Straight() || turn <= 0.0 ? 0.0 : length / turn; }
};

// the points of the plan (x, z) along a path, Steps to each of its pieces
std::vector<glm::dvec2> PlanPoints(segment_data const &Path, int Steps = 16);

// what the points of the plan tell of the curve: Lines, the points of each track along it in their order
Reading Read(std::vector<std::vector<glm::dvec2>> const &Lines);

} // namespace arc_reading
