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

#include "vehicle/carfollowing.h"

// the AI driver of a road vehicle at a level crossing of a scenery whose roads tell it nothing of the trains (the roads of
// `track road` of the older sceneries, with no road_order of the road points): it waits short of the crossing while a rail
// vehicle is on it or would come to it soon, as the lights and the barriers of a crossing would tell it. with the road
// collisions (physics.collisions.road) a car that drove on under a train was a wreck.
//
// the warning time is an estimate of what the signals of an automatic crossing give before a train comes, not taken from
// the rules of the crossings (the regulation on the technical conditions of the crossings of rails and roads) or checked
// against them
namespace crossing_yield {

// [s] a rail vehicle that comes to the crossing sooner than this closes it
inline constexpr double warningTime{30.0};
// [m] how far along the rails from the crossing the rail vehicles are looked for: a train at 160 km/h covers it in 34 s
inline constexpr double lookRange{1500.0};
// [m] short of the room of the rails the front of a waiting car stops
inline constexpr double stopShort{2.5};
// [m] a car whose front is nearer than this to the room of the rails goes on over the crossing rather than stop on it
inline constexpr double committed{0.5};
// [m/s] a rail vehicle closing in slower than this stands
inline constexpr double standing{0.1};
// [m] a car standing nearer than this to where it is to stop stays: creeping up to it, a car of the AI, which looks around once
// in two seconds while it stands, sped up to 13 km/h and went into the side of a train going over the crossing
inline constexpr double creep{1.0};

// a rail vehicle near the crossing
struct Train {
	double distance{0.0}; // [m] from its nearer end to the room of the road over the rails, 0 or less on it
	double closing{0.0}; // [m/s] towards the crossing, negative going away
};

// whether the rail vehicles keep the crossing closed to the road traffic
bool Closed(std::span<Train const> Trains);

// whether a car going at Own [km/h] with its front Front [m] short of the room of the rails stops at a closed crossing: not
// when it is already on it, nor when it couldn't stop short of it (car_following::hardestBraking), then it clears it
bool Stops(double Own, double Front);

// the gap to give car_following::Follow() as to a vehicle standing ahead, for the car to stop stopShort of the room of the
// rails
double StoppingGap(double Front);

// what the car stopping at Own [km/h] with its front Front [m] short of the room of the rails is to do: car_following::Follow()
// with stopping_gap(), and standing still where it is within creep of the stop
car_following::Advice Advise(double Own, double Front);

// a rail vehicle Length [m] long with its middle at Position, going at Velocity [m/s], seen from a crossing whose axes meet at
// Crossing, the room of the road being HalfRoad [m] to each side of that along the rails: the distance and the closing speed are
// taken level at the rail vehicle, straight, never further than along the rails, so a train is found as near as it is or nearer
Train TrainAt(glm::dvec3 const &Crossing, double HalfRoad, glm::dvec3 const &Position, double Length, glm::dvec3 const &Velocity);

// [m] along a road track, where a vehicle going towards its point 2 (Direction > 0) or towards its point 1 comes into the room of the
// rails (entry) and where it leaves it (exit), the room being From to To [m] along the track from its point 1
struct Edges {
	double entry{0.0};
	double exit{0.0};
};
Edges EdgesOf(int Direction, double From, double To);

// [m] how far Point is ahead of End along Heading, in the plan; Heading is of unit length and lies level at End
// (world_geometry::level_vector, no height on the plane). on a bend a point of the road is never further ahead this way than along
// the road, so a car brakes for a crossing early rather than late
double Ahead(glm::dvec3 const &End, glm::dvec3 const &Heading, glm::dvec3 const &Point);

} // namespace crossing_yield
