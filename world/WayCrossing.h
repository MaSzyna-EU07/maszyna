/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstddef>
#include <vector>

#include <glm/glm.hpp>

// where two ways (the axes of tracks or of roads) cross in the plan, or come so close that the vehicles on them can't pass
// each other: a road over the rails at a level crossing, two roads crossing at a junction. pure geometry, as world/Fouling.h
// is: the crossing zones of the road collisions (vehicle/dynamic/roadzones.h) are made of it
namespace waycrossing
{

// a way: its axis, points a metre or so apart (x and z in the plan, y the height), and how far the room of a vehicle on it
// reaches out of the axis to each side [m]
struct Way
{
	std::vector<glm::dvec3> points;
	double halfWidth{1.75};
};

// what is taken for a crossing
struct Rules
{
	// [m] the axes further apart than this in height where they meet don't meet: one goes over the other on a bridge
	double height{3.0};
	// [rad] two ways nearer to parallel than this where they come close don't cross, they run side by side: the tracks of a
	// tram along a street, a road along the rails. 10 degrees, under the sharpest level crossings
	double angle{0.17};
	// the ways meeting end to end don't cross there: two lanes going on from each other, or out of the same one. not for a
	// road and the rails, where the tracks of either may be cut at the crossing
	bool sharedEnds{false};
};

// a place the rooms of the vehicles of the two ways overlap at
struct Overlap
{
	double fromFirst{0.0}; // [m] along the first way, from its first point, where the overlap begins
	double toFirst{0.0}; // and where it ends
	double fromSecond{0.0}; // the same along the second way
	double toSecond{0.0};
	glm::dvec3 point{0.0}; // where the axes come nearest to each other
	double angle{0.0}; // [rad] between the axes there, 0 to a right angle
};

// [m] along the polyline to each of its points, in the plan
std::vector<double> Distances(std::vector<glm::dvec3> const &points);

// the places the rooms of the vehicles of the two ways overlap at, by the order along the first way
std::vector<Overlap> FindOverlaps(Way const &first, Way const &second, Rules const &rules);

} // namespace waycrossing
