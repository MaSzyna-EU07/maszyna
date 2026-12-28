/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the tracks of this scenery the vehicles of the other players stand on, by the places of the axles their players sent

#pragma once

#include <array>
#include <optional>
#include <vector>
#include <glm/glm.hpp>
#include "network/mp_limits.h"
#include "network/mp_protocol.h"
#include "world/TrkFoll.h"

namespace network
{

// the front axle (Axle0) and the rear one
using AxlePlaces = std::array<AxlePlace, 2>;

// the places as they are sent to the other players, none when they can't be
std::vector<RemoteAxle> AxlesToSend(AxlePlaces const &places);

// the places on the track nearest to the position, for a vehicle sent without usable ones; none outside the region or with no track
// near. halfSpacing: half the distance between the axles [m]
std::optional<AxlePlaces> NearestPlaces(glm::dvec3 const &position, glm::dvec3 const &front, double halfSpacing);

// finds the places of the axles of one vehicle as its player sent them. a track without a name is looked for by where the vehicle is:
// first the tracks its axles were on and those joined to them, then all near it, as often as the RateLimit lets it
class AxleTracks
{
public:
	// none when the axles weren't sent, a track isn't in this scenery, or they are elsewhere than the vehicle: nobody occupies a
	// section with a train drawn at another place. spacing: between the axles of the vehicle [m], 0 if it isn't known yet
	std::optional<AxlePlaces> Find(remote_vehicle_state const &state, double spacing, RateLimit &searches);

private:
	std::optional<AxlePlaces> look(remote_vehicle_state const &state, double spacing, RateLimit &searches);

	// the state looked at last, and what came of it; not settled: a search was wanted and the limit didn't let it
	std::vector<RemoteAxle> axles;
	glm::dvec3 position{0.0};
	glm::dvec3 front{0.0};
	std::optional<AxlePlaces> places;
	bool settled{false};
	std::optional<glm::dvec3> searchedAt; // where all the tracks near were looked through last
};

// sets off the events of the tracks the vehicle of another player goes over, as one of this game does (TTrackFollower::Move()): a signal
// the train has passed shows stop in every game
class TrackEvents
{
public:
	// the vehicle was put on the tracks where it is now, going with the speed [m/s]. driver: its player sits in it
	void Placed(TDynamicObject &vehicle, double speed, bool driver);

private:
	struct Stand
	{
		AxlePlaces places;
		std::array<glm::dvec3, 2> positions;
	};
	void pass(TDynamicObject const &vehicle, TTrack &on, bool toEnd, bool driver);

	std::optional<Stand> last;
	// the track the leading axle is on, and which of its events have been set off since it got there
	TTrack const *track{nullptr};
	bool startPassed{false};
	bool endPassed{false};
};

} // namespace network
