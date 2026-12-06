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
#include "world/TrackPointDefinition.h"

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
	double releaseSpeed{15.0}; // [km/h] near the end of the authority
	double overlap{50.0}; // [m] the danger point beyond the end
};

// what the route set ahead allows: the authority up to the first signal at stop, the end of the tracks or of what was looked
// at, the speeds and the gradients up to there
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

// what a balise group of the ETCS read at the place tells the train: the level transition its data orders (data level, distance,
// rbc) and, at a signal (one it belongs to, or of the kind "signal"), the authority of the route ahead with "stop if in staff
// responsible" when the signal shows stop; and what the variant of its data its cell selects adds, and the variants of the tracks
// the route set ahead runs over (world/EtcsBalise.h)
physics::EtcsMessage BaliseMessage(TrackPointDefinition const &Balise, RouteRequest const &Request, std::string_view const Variant = {});

} // namespace etcstrackside
