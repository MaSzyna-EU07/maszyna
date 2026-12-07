/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the track side of the ETCS, as the game makes it up from the scenery: what a balise group of level 1 tells a train (its
// encoder at the signal, the LEU) and what the radio block centre of level 2 sends it. both are worked out from the route set
// ahead of the train as it is at the moment: the speeds of the tracks and of the speed events, the signals with what their
// memory cells show, the gradients of the tracks. a sceneries needs no data of the ETCS beyond its balise groups (trackpoint
// nodes of the system etcs) for it

#pragma once

#include <optional>
#include <string_view>
#include <vector>

#include "physics/atp.h"
#include "vehicle/etcsroute.h"
#include "world/TrackPointDefinition.h"

namespace etcstrackside
{

// what the route set ahead allows, as RouteMessage() makes it of the route walked
physics::EtcsMessage RouteAhead(RouteRequest const &Request);

// a stretch of a track the route set runs along
struct RouteStretch
{
	TTrack *track{nullptr};
	int path{-1}; // of a switch, the path the route runs; -1 for a plain track
	double from{0.0}; // [m] along the path, where the route comes onto it
	double to{0.0}; // [m] along the path, where it leaves it
	double start{0.0}; // [m] along the route from the place to where the stretch starts
};

// the stretches of the route set ahead of the place (the switches as they're set now), as far as Reach or the end of the tracks
std::vector<RouteStretch> RouteStretches(RoutePlace const &Place, double const Reach);
// the stretches of a route from the place over the track Via, as far as Reach: the switches run onto from their blades set the way
// which leads to the track, those past it as they're set now. none if no route of the switches reaches it within Reach
std::optional<std::vector<RouteStretch>> RouteVia(RoutePlace const &Place, std::string_view const Via, double const Reach);
// the route runs over the track named, in any case
bool RouteRunsOver(std::vector<RouteStretch> const &Stretches, std::string_view const Track);
// [m] how far the route the stretches are of runs, from the place
double RouteLength(std::vector<RouteStretch> const &Stretches);
// the place on the axis of the route Distance [m] from its start; none beyond its end
std::optional<glm::dvec3> RoutePoint(std::vector<RouteStretch> const &Stretches, double const Distance);
// [m] along the route from its start to the place of the track nearest to the point given; none where the route doesn't run
// along that track
std::optional<double> RouteDistance(std::vector<RouteStretch> const &Stretches, TTrack const *Track, glm::dvec3 const &Point);

// [m] ahead of the place, the signal of a balise group there while it shows stop: the group then gives no authority but "stop if
// in staff responsible" (OwnSignalAtStop()); none otherwise
std::optional<double> GroupSignalAtStop(RoutePlace const &Place);
// [m] ahead of the place, the signal of a balise group there (OwnSignal()), whatever it shows; none if there's none so near
std::optional<double> GroupSignal(RoutePlace const &Place);

// the place of the route nearest to a point beside the tracks
struct RouteNearest
{
	RoutePlace place; // the way the train runs
	double shift{0.0}; // [m] along the route from the place it was looked for from: ahead positive, behind negative
};
// the place of the route nearest to Point, such as the memory cell of a signal: it stands where the signal does, which needn't be on
// the track of its event. At is the place of the track nearest to the point; where that is an end of the track, the search goes on
// over the tracks the route runs onto past it (or came from), Reach [m] at most. the trains stop at a signal there, as the AI does
RouteNearest NearestOnRoute(RoutePlace const &At, glm::dvec3 const &Point, double const Reach = kSignalSearch);

// what a balise group of the ETCS read at the place tells the train: the level transition its data orders (data level, distance,
// rbc) and, at a signal (one it belongs to, or of the kind "signal"), the authority of the route ahead with "stop if in staff
// responsible" when the signal shows stop; and what the variant of its data its cell selects adds, and the variants of the tracks
// the route set ahead runs over (world/EtcsBalise.h)
physics::EtcsMessage BaliseMessage(TrackPointDefinition const &Balise, RouteRequest const &Request, std::string_view const Variant = {});

} // namespace etcstrackside
