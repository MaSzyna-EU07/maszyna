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

// the side a switch turns off to: whether its second path leaves the first one to the right. it decides on which side each path has its
// blade (TTrack::blade_side()) and how the trackbed of the switch is put together (TTrack::create_switch_trackbed())
namespace switch_side {

// whether the second path turns off to the right of the first one, by their chords from the start of the switch: the turn between their
// headings in the plan, x across and z along, y up. on a curved body without a view of this thread (world_geometry::curved_here()) the
// chords are of the world, in which y isn't up, and are taken in the local axes of the body at the start (Start) first
bool TurnsRight( glm::dvec3 const &Start, glm::dvec3 const &Straight, glm::dvec3 const &Diverging );

} // namespace switch_side
