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

#include <string_view>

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

// what a balise group of the ETCS read at the place tells the train: the level transition its data orders (data level, distance,
// rbc) and, at a signal (one it belongs to, or of the kind "signal"), the authority of the route ahead with "stop if in staff
// responsible" when the signal shows stop; and what the variant of its data its cell selects adds (world/EtcsBalise.h)
physics::EtcsMessage BaliseMessage(TrackPointDefinition const &Balise, RouteRequest const &Request, std::string_view const Variant = {});

} // namespace etcstrackside
