/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <algorithm>
#include <cstddef>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

#include "physics/derailment.h"
#include "vehicle/derailmotion.h"

// flank (side) contacts of two vehicles on the rails (physics.collisions new), at a switch and on its tracks up to the fouling
// point (W 17), where the tracks are too close for two vehicles to pass. the search of the neighbours along the track meets the
// vehicles in line with each other only; two on the two ways of a switch, or on the two tracks beyond it, meet here by their
// bodies, the footprints of derail_motion::collide().
//
// the contact: neither vehicle leaves its rails, so what gives is the body. the side of a body hit by the end (the corner) of
// another one crushes at a low force (sideCrush), deeper in, past its side wall, the floor takes up to the force an end crushes at
// (endCrush); an end hit squarely crushes at endCrush at once. the force rises over the first crushRamp of the overlap, so a graze
// pushes little, and it is no more than stops the two closing in within the step: the bodies don't bounce off each other. the
// force is the same whatever the step, as the overlap and the distance travelled are.
//
// what it does to each vehicle: along its rails it slows it down or speeds it up (with the friction of the sides sliding along
// each other), across them it loads its wheels. a vehicle whose end (corner) is in the contact is turned by the push across it:
// its leading wheels run at an angle to the rail and the flange climbs at Nadal's limit, held over the window of EN 14363, or at
// three times that at once. a body hit along its side moves across bodily, its wheels square to the rail: only three times the
// limit at once takes it off. so the corner that strikes derails and the train struck along its side stays on the rails with its
// side torn: Skierniewice 2023 (PKBWK 6/2024, an ET41 with 1007 t at 25 km/h into the side of an EMU at 53 km/h, the locomotive
// derailed and tipped, the EMU stayed on) and Bromsgrove 2020 (RAIB 14/2020, a train at 137 km/h along a locomotive standing foul,
// it stayed on the rails)
namespace flank
{

// ---- the neighbours on a switch (TDynamicObject::ABuFindObject())

// how far the ends of two vehicles in line go into each other and are still ends meeting [m]: their buffers and the crush of
// both ends
inline constexpr double endReach{2.0};
// how far apart across the ends of two vehicles can be and still meet by their buffers [m]: 1.75 m between the middles of the
// two buffers of an end, and the width of a buffer head (0.45 m). further apart only their corners meet
inline constexpr double bufferReach{2.2};

// a vehicle where it stands: the middle, the way its front faces (level), its length over the buffers and its width
struct Placed
{
	glm::dvec3 position{0.0};
	glm::dvec3 front{0.0, 0.0, 1.0};
	double length{20.0};
	double width{3.0};
};
// whether the two meet by their ends: the ends facing each other off each other by less than bufferReach across (so their
// buffers meet), and apart along the first by about their half lengths. side by side they don't, whichever way they go, and
// neither do two ends meeting only by their corners
bool EndsMeet(Placed const &First, Placed const &Second);
// whether the search of the neighbours of the first vehicle, going over a switch by its way Path, goes past the second one,
// which has its axle there on its way OtherPath: on another way and beside it, not ahead of it. a way not known (-1) is any one
bool PassesBy(int Path, int OtherPath, Placed const &First, Placed const &Second);

// ---- the fouling zones (vehicle/dynamic/flankzones.h)

// the most ways of tracks the zone of one way of a switch walks: a guard against a scenery whose tracks loop back on themselves
inline constexpr std::size_t zoneWays{256};

// the tracks the fouling zone of a switch takes along one of its ways: from the switch on, over every way of the switches the
// walk runs onto from their points (a ladder: a vehicle on the diverging way of the next switch, short of the fouling point of
// the first one, is in its zone as well), as long as a track starts short of Limit [m] from the points of the first switch.
// First: the way of the switch the walk starts from. a Step has the members track and path; Next(Step) gives the steps that
// follow it (all the ways of a switch run onto from its points, the way joined to it of one run onto from its frog end, none
// past the end of the rail tracks), Length(Step) the length of its way [m]. each way of a track is walked once, from the
// nearest start it is met at; each track is told once, in the order the walk met them, the first switch among them
template <typename Step, typename NextSteps, typename StepLength>
auto ZoneReach(Step const &First, double const Limit, NextSteps const &Next, StepLength const &Length)
{
	std::vector<decltype(First.track)> tracks;
	std::vector<std::pair<decltype(First.track), int>> walked;
	std::vector<std::pair<Step, double>> open{{First, 0.0}};
	while (false == open.empty() && walked.size() < zoneWays)
	{
		// the nearest first: a way met again further on is walked already
		auto const nearest{std::ranges::min_element(open, {}, &std::pair<Step, double>::second)};
		auto const [step, start]{*nearest};
		open.erase(nearest);
		auto const way{std::pair{step.track, step.path}};
		auto const length{Length(step)};
		if (length <= 0.0 || std::ranges::find(walked, way) != walked.end())
		{
			continue;
		}
		walked.push_back(way);
		if (std::ranges::find(tracks, step.track) == tracks.end())
		{
			tracks.push_back(step.track);
		}
		if (start + length >= Limit)
		{
			continue;
		}
		for (auto const &following : Next(step))
		{
			open.emplace_back(following, start + length);
		}
	}
	return tracks;
}

// ---- the contact

// [N] the side of a body pushed in by the end of another one, as far as its side wall goes (sideDepth [m]). no standard gives a
// load across a body (EN 12663 and EN 15227 have none): set so that a coach of 40-50 t hit at its middle keeps its wheels below
// Nadal's limit, as the struck trains of Skierniewice and Bromsgrove did
inline constexpr double sideCrush{0.25e6};
inline constexpr double sideDepth{0.5};
// [N] an end crushed, and the floor of a body behind its side wall: the plateau of the crush of collision.cpp
inline constexpr double endCrush{2.0e6};
// [m] of the overlap the force rises over
inline constexpr double crushRamp{0.1};
// [m] from an end the contact is at that end: the corner of the body
inline constexpr double cornerReach{1.5};

// a vehicle on the rails in a contact
struct Body
{
	double mass{0.0}; // all of it [kg], for the force along its rails
	double wheelMass{0.0}; // on the wheels, without the rotating masses [kg], for the load of a wheel
	int axles{4};
	double pivots{0.0}; // the distance of the bogie pivots, of the outer axles without bogies [m]
	derail_motion::footprint print;
	glm::dvec3 guide{0.0, 0.0, 1.0}; // along its rails, level, the way its front faces
	double speed{0.0}; // along the guide [m/s]
};
// what the contact does to one of the two
struct Load
{
	double along{0.0}; // the force along its rails [N], along its guide positive
	double across{0.0}; // across them [N], to the left of its guide positive
	double ratio{0.0}; // Y / Q of the wheel the push across loads most
	bool corner{false}; // the contact at its end: it is turned by the push and climbs at Nadal's limit
};
struct Response
{
	double force{0.0}; // pressing the two apart [N]
	double closing{0.0}; // the speed they close in at across the contact [m/s], none when parting
	Load first;
	Load second;
};
// the force of the contact over the step of Dt [s]: the two apart along the normal of the contact (out of the first into the
// second), and the friction of the sides sliding along each other
Response Respond(derail_motion::contact const &Contact, Body const &First, Body const &Second, double Dt);
// the force [N] the faces of the two give way at, with the overlap Depth [m]: the weaker one
double CrushForce(derail_motion::contact const &Contact, Body const &First, Body const &Second);
// the share of a push across a body at Along [m] from its middle that the end nearer to it takes: rigid, on its two bogies
double EndShare(double Along, double Pivots);
// the Y / Q of the wheel of that end pushed across with the force [N]
double ClimbRatio(Body const &Vehicle, double Across, double Along);

// whether the wheels of a vehicle in the contact climbed the rail, step by step
class Climb
{
public:
	// true once they did: Y / Q at the climbing limit held over the window of EN 14363 by a vehicle with its end in the
	// contact, as it rolled Travel [m] in the step; or three times the limit at once, by any
	bool Update(Load const &Pushed, double Travel);
	void Reset() { m_window.reset(); }
	double Distance() const { return m_window.distance(); }
	// the distance a snapshot kept (simulation/simulationsnapshot.h)
	void Restore(double Distance) { m_window.restore(Distance); }

private:
	derailment::stretch m_window;
};

} // namespace flank
