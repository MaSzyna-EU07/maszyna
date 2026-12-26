/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the movement authority of the ETCS as the track side makes it up from what lies along the route set ahead of the train: the
// signals with what their memory cells show, the speed events, the speeds and the gradients of the tracks. vehicle/etcstrackside.h
// walks the tracks for it

#pragma once

#include <cstddef>
#include <optional>
#include <vector>

#include <glm/vec3.hpp>

#include "physics/etcs/etcscurves.h"
#include "physics/etcs/etcstypes.h"
#include "utilities/Classes.h"

class TTrack;

namespace etcstrackside
{

// a place on the tracks and the way the train runs from it
struct RoutePlace
{
	TTrack *track{nullptr};
	int path{-1}; // of a switch, the path the train is on; -1 for the one it's set to
	double offset{0.0}; // [m] along the path from its start
	int way{1}; // 1 towards the end of the path, -1 towards its start
};

struct RouteRequest
{
	RoutePlace place;
	double ahead{0.0}; // [m] the head of the train is ahead of the place: the distances of the message are from the head
	double reach{4000.0}; // [m] the route is looked at so far
	int signals{3}; // the authority reaches over so many signals showing proceed at most
	double releaseSpeed{physics::etcsvalues::releaseSpeed}; // [km/h] near the end of the authority, the national value
	double overlap{50.0}; // [m] the danger point beyond the end
	// the radio block centre asks: the authority runs on past a signal at stop which lets a train on after it stopped (SetVelocity
	// 0 v, an automatic block signal, a substitute signal), in on sight to the next signal; on a line with the stop markers of
	// level 2 it ends at the last marker before a track with a vehicle on it (Ie-1 W ETCS 10, 11)
	bool radio{false};
	// a balise group at a signal asks: its own signal, the first one within kSignalNear, at stop gives the authority ending at it,
	// behind the head of the train too, and "stop if in staff responsible"; one which lets a train on after it stopped gives the
	// authority to the next signal in on sight (Ir-1a 7.3, 7.7)
	bool group{false};
};

// a signal or a speed event the route runs past, [m] from the place
struct RouteEvent
{
	enum class Kind
	{
		signal, // SetVelocity v1 v2: v1 0 at stop, v2 not 0 then: the train may go on after it stopped, at v2 (-1 any)
		speed, // SectionVelocity, RoadVelocity: v1 from there on, 0 for none
		marker, // an ETCS stop marker (W ETCS 10, 11): the end of a block of level 2, a signal or none
		occupied, // a track with a vehicle on it starts
		shuntingStop, // ShuntVelocity 0: a shunting disc at stop (Ms1), which binds the shunting movements only
		// a crossing warning disc (Osp): value1 [km/h] at the crossing value2 m beyond it, -1 for no limit, 0 to stop before it.
		// PointVelocity v d of its memory cell (pkp/semafory/tsosp.inc), or SetProximityVelocity d v (the older tsosp.inc)
		crossingDisc
	};
	double at{0.0};
	Kind kind{Kind::signal};
	double value1{0.0};
	double value2{0.0};
	bool shunting{false}; // a signal of ShuntVelocity: at stop for a train, it lets a shunting movement on (Ms2)

	// a signal at stop: the authority ends at it
	bool AtStop() const { return kind == Kind::signal && value1 == 0.0; }
	// a signal at stop which lets a train on after it stopped: SetVelocity 0 v (an automatic block signal, a substitute signal)
	bool LetsOn() const { return AtStop() && value2 != 0.0; }
};

// a speed in force from a place of the route, [m] from the place; 0 for none
struct RouteSpeed
{
	double at{0.0};
	double speed{0.0};
};

// what the walk along the route set ahead found, from the place on
struct RouteFacts
{
	std::vector<RouteSpeed> trackSpeeds;
	std::vector<double> divergingSwitches; // [m] where the route runs onto a switch along its diverging path, by their place
	std::vector<RouteEvent> events; // by their place
	std::vector<physics::EtcsGradientStep> gradients;
	double length{0.0}; // [m] walked: the end of the tracks, or of the reach
};

// [m] a signal so near the balise group is the one it belongs to
double constexpr kSignalNear{100.0};
// [m] how far along the route, past an end of the track of its event, the place of a signal is looked for
double constexpr kSignalSearch{150.0};

// a point of the route: how far along it from a place, behind it negative, and where it lies
struct RouteSample
{
	double along{0.0}; // [m]
	glm::dvec3 point{0.0};
};

// the event of the route the command of a memory cell At [m] from the place makes: SetVelocity a signal, SectionVelocity and
// RoadVelocity a speed. ShuntVelocity lets a shunting movement on (Ms2 of a signal or of a shunting disc): a train doesn't go past it
// (the AI turns to shunting there), so it's a signal at stop for the authority; ShuntVelocity 0 is a shunting disc at stop, which
// binds no train, only a shunting movement. none for the other commands
std::optional<RouteEvent> RouteEventOf(TCommandType const Command, double const Value1, double const Value2, double const At);
// the aspect for a shunting movement of the signal of a balise group, the first signal or shunting disc within kSignalNear: true at
// stop (a shunting disc at stop, a signal at stop without Ms2), false when it lets the shunting on; none without one there. what
// the group tells a train in shunting (packet 132, Danger for Shunting)
std::optional<bool> OwnShuntingStop(RouteFacts const &Facts);
// the level crossing of the crossing warning disc of a balise group, the first one within kSignalNear, as its encoder reads the
// disc (Ir-1b § 2 ust. 6, 8): not protected at the speed of Osp1 or of the dark disc, protected at Osp2 (packet 88), of the number
// Id; a stop before it, then the release speed, at 0. none without a disc there. [m] from the place
std::optional<physics::EtcsLevelCrossing> OwnCrossingDisc(RouteFacts const &Facts, int const Id);

// which of the samples of the route, by their distance along it, is the place nearest to Point: from the sample Origin on, the way
// the distance to the point shrinks for as long as it shrinks, as the AI places an event (GetDistanceToEvent() of
// vehicle/ai/routescan.cpp). a route which comes near the point again farther on doesn't take it
std::size_t NearestSample(std::vector<RouteSample> const &Samples, std::size_t const Origin, glm::dvec3 const &Point);

// the message the facts of the route make: the authority up to the first signal at stop, the end of the tracks or of what was
// looked at, the speeds and the gradients up to there. the speed a signal shows holds from the signal on unless the path of the
// first switch past it, before the next signal, comes down to it itself: the tracks give it there, from the switch on
physics::EtcsMessage RouteMessage(RouteFacts const &Facts, RouteRequest const &Request);
// [m] from the place, the signal of a balise group there (the first one within kSignalNear) while it shows stop and doesn't let a
// train on after it stopped: the group gives the authority ending at it then, and "stop if in staff responsible"; none otherwise
std::optional<double> OwnSignalAtStop(RouteFacts const &Facts);
} // namespace etcstrackside
