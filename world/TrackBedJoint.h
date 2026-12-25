/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>
#include <cstddef>
#include <numbers>

#include <glm/glm.hpp>

#include "rendering/geometrybank.h"

// the ballast of a track led into that of the track joined at its end where the two lie at different heights (the shift of the
// ballast in sleepermodel, another rail profile, the measures of tracks joined end to end): each goes half of the way over a ramp of
// its own, so they meet at the joint with no hole between them. engine-free, so the unit tests reach it
namespace track_bed {

std::size_t constexpr ringSize { 5 }; // points of the cross-section of the ballast
double constexpr rampSlope { std::numbers::inv_sqrt3 }; // tangent of the 30 degrees the ramp goes up or down at

// the cross-section of the ballast at an end of a track: across (to the left, looking from p1 to p2) and up
using Section = std::array<glm::vec2, ringSize>;

struct Ramp {
    Section shift {}; // how far the points of the section move at the end of the track
    double length { 0.0 }; // from the end into the track, m; 0: none
};

// the ramp from the section the ballast of a track has at its end, half way to the one of the track joined there. Facing: the two
// tracks run opposite ways (p1 joined to p1 or p2 to p2). the ramp is no longer than Limit, steeper where that's too short for it
Ramp MeetHalfway( Section const &Own, Section const &Theirs, bool const Facing, double const Limit );

// lays the ramp in the strip of ballast lofted from the 5 points of the section, at its last end or the first one. a ramp of some
// length always adds one ring of vertices to the strip, also where it moves nothing
void LayRamp( gfx::vertex_array &Strip, Ramp const &Laid, bool const Atend );

} // namespace track_bed
