/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <span>

#include <glm/glm.hpp>

// the loop a road vehicle turns back along where its road ends (TTrack::NullCreate()): how far ahead of the end it goes. a road cut at
// the rails, its level crossing taken away, ends a few metres short of them, and the loop of the full size would lead over the tracks.
// all in the plan: x and z, metres
namespace road_end_loop {

// a straight piece of the axis of a rail track
struct Rail {
	glm::dvec2 start{0.0};
	glm::dvec2 end{0.0};
};

// how far ahead of the end of the road the full loop goes [m], and the least it is made, however near the rails are
inline constexpr double Fullreach{40.0};
inline constexpr double Leastreach{4.0};
// the axis of the loop keeps this far from the axis of a rail track [m]: half of a train (1.6), half of a lorry (1.3) and what of it
// hangs out over the loop as it turns
inline constexpr double Clearance{4.5};
// the speed on the full loop [km/h], and the least on a smaller one
inline constexpr double Fullspeed{20.0};
inline constexpr double Leastspeed{8.0};

// the farthest the loop may go [m] from the End of the road, which goes along Forward (of length 1) there, without coming nearer than
// Clearance to any of the Rails: Fullreach with none of them in the way, Leastreach where even that is too near
double Reach(glm::dvec2 const &End, glm::dvec2 const &Forward, std::span<Rail const> Rails);

// the speed [km/h] on a loop going that far: the same acceleration to the side as on the full one
double Speed(double Reach);

} // namespace road_end_loop
