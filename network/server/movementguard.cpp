/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "network/server/movementguard.h"

#include <algorithm>
#include <cmath>
#include <ranges>

#include "network/server/serverlimits.h"

namespace network::mp_server
{

namespace
{

constexpr double fastest{limits::speed / 3.6}; // [m/s]
constexpr double speedFactor{1.3};
constexpr double extraSpeed{3.0}; // [m/s]
constexpr double acceleration{1.5}; // [m/s2] of a train which may have started or sped up during a silence of the network
constexpr double slack{100.0}; // [m]
constexpr double longestSilence{heartbeatSeconds * (missedAnswers + 1)}; // [s] made up for: the longest a connection lives through
constexpr double couplerGap{15.0}; // [m] between the ends of two vehicles of a train
constexpr double unknownLength{60.0}; // [m] of a vehicle whose length wasn't given
constexpr double longestVehicle{70.0}; // [m] one said to be longer counts as that
constexpr double holdTime{2.0}; // [s] a jump is refused, then taken as a new place: a function of the game moved the train
constexpr std::size_t allowedJumps{3};
constexpr double jumpsTime{300.0}; // [s] in which that many are allowed
constexpr double rememberedTime{600.0}; // [s] a vehicle the player let go of
constexpr std::size_t rememberedVehicles{1024};
// a player takes another train, which may stand anywhere, now and then; vehicles with new names each time aren't a way to jump
constexpr limits::Rate newPlaceRate{4.0, 1.0 / 60.0};

// how far a train of the speed goes at most in the time
double wayIn(double const seconds, double const speed)
{
	double const steady{std::min(speed * speedFactor + extraSpeed, fastest)};
	return std::min(steady * seconds + 0.5 * acceleration * seconds * seconds, fastest * seconds);
}

} // namespace

MovementGuard::MovementGuard() : reach(slack), newPlaces(newPlaceRate) {}

void MovementGuard::NewScenery()
{
	vehicles.clear();
	lastPlace.reset();
	refusedSince.reset();
	speed = 0.0;
	reach = slack;
}

void MovementGuard::SetConsist(std::span<remote_vehicle_desc const> const consist, double const now, std::span<remote_vehicle_desc const> const train)
{
	for (auto &[name, vehicle] : vehicles)
	{
		if (false == vehicle.releasedAt.has_value())
		{
			vehicle.releasedAt = now;
		}
	}
	for (auto const &description : consist)
	{
		auto &vehicle{vehicles[description.name]};
		if (vehicle.releasedAt.has_value() && *vehicle.releasedAt < now)
		{
			vehicle.returned = true;
			vehicle.away += now - *vehicle.releasedAt;
		}
		vehicle.releasedAt.reset();
	}
	double end{0.0};
	// from its end, so that of two vehicles of one name the first counts, which is the one accepted
	for (auto const &description : (train.empty() ? consist : train) | std::views::reverse)
	{
		double const half{0.5 * std::min(description.length > 0.0 ? description.length : unknownLength, longestVehicle)};
		if (auto const vehicle{vehicles.find(description.name)}; vehicle != vehicles.end() && false == vehicle->second.releasedAt.has_value())
		{
			vehicle->second.middle = end + half;
		}
		end += 2.0 * half + couplerGap;
	}
	std::erase_if(vehicles, [now](auto const &entry) { return entry.second.releasedAt.has_value() && now - *entry.second.releasedAt > rememberedTime; });
	if (vehicles.size() > rememberedVehicles)
	{
		std::erase_if(vehicles, [](auto const &entry) { return entry.second.releasedAt.has_value(); });
	}
}

std::vector<remote_vehicle_state> MovementGuard::Own(std::vector<remote_vehicle_state> states) const
{
	std::erase_if(states, [this](remote_vehicle_state const &state) {
		auto const vehicle{vehicles.find(state.name)};
		return vehicle == vehicles.end() || vehicle->second.releasedAt.has_value();
	});
	return states;
}

MovementGuard::Verdict MovementGuard::Check(std::span<remote_vehicle_state const> const states, double const now)
{
	double newSpeed{0.0};
	for (auto const &state : states)
	{
		newSpeed = std::max(newSpeed, std::abs(state.vel) / 3.6);
	}
	extendReach(std::max(newSpeed, speed), now);

	bool const oneTrain{isOneTrain(states)};
	if (oneTrain && isWithinReach(states))
	{
		if (isNewPlace(states) && false == newPlaces.Take(now))
		{
			return Verdict::refused;
		}
		accept(states, newSpeed, reach - std::min(reach, furthestMove(states)));
		return Verdict::good;
	}
	if (false == refusedSince.has_value())
	{
		refusedSince = now;
		return countJump(now) ? Verdict::refused : Verdict::banned;
	}
	if (now - *refusedSince < holdTime)
	{
		return Verdict::refused;
	}
	refusedSince.reset();
	if (false == oneTrain)
	{
		return Verdict::refused;
	}
	accept(states, newSpeed, slack);
	return Verdict::good;
}

// the vehicles of a train are coupled: the middles of two can't be further apart than the lengths of both and of what is between them
// allow
bool MovementGuard::isOneTrain(std::span<remote_vehicle_state const> const states) const
{
	return std::ranges::adjacent_find(states, [this](remote_vehicle_state const &first, remote_vehicle_state const &second) {
		       return glm::distance(first.pos, second.pos) > std::abs(vehicles.at(first.name).middle - vehicles.at(second.name).middle);
	       }) == states.end();
}

bool MovementGuard::isWithinReach(std::span<remote_vehicle_state const> const states) const
{
	return std::ranges::all_of(states, [this](remote_vehicle_state const &state) {
		auto const &vehicle{vehicles.at(state.name)};
		// one let go of may have been driven by the computer meanwhile
		double const allowed{vehicle.returned ? slack + fastest * vehicle.away : reach};
		return false == vehicle.place.has_value() || glm::distance(state.pos, *vehicle.place) <= allowed;
	});
}

// whether a train nothing is known of yet stands elsewhere than the last one
bool MovementGuard::isNewPlace(std::span<remote_vehicle_state const> const states) const
{
	bool const known{std::ranges::any_of(states, [this](remote_vehicle_state const &state) { return vehicles.at(state.name).place.has_value(); })};
	return false == known && (false == lastPlace.has_value() || glm::distance(states.front().pos, *lastPlace) > slack);
}

double MovementGuard::furthestMove(std::span<remote_vehicle_state const> const states) const
{
	double furthest{0.0};
	for (auto const &state : states)
	{
		if (auto const &vehicle{vehicles.at(state.name)}; vehicle.place.has_value() && false == vehicle.returned)
		{
			furthest = std::max(furthest, glm::distance(state.pos, *vehicle.place));
		}
	}
	return furthest;
}

// what a silence of the network held back comes at once, beginning with the speed from before it: the train may have sped up since
void MovementGuard::extendReach(double const newSpeed, double const now)
{
	double const elapsed{std::clamp(now - checkedAt, 0.0, longestSilence)};
	reach = std::min(slack + wayIn(longestSilence, newSpeed), reach + wayIn(elapsed, newSpeed));
	checkedAt = now;
}

void MovementGuard::accept(std::span<remote_vehicle_state const> const states, double const newSpeed, double const newReach)
{
	for (auto const &state : states)
	{
		auto &vehicle{vehicles.at(state.name)};
		vehicle.place = state.pos;
		vehicle.returned = false;
		vehicle.away = 0.0;
	}
	lastPlace = states.front().pos;
	speed = newSpeed;
	reach = newReach;
	refusedSince.reset();
}

bool MovementGuard::countJump(double const now)
{
	std::erase_if(jumps, [now](double const jump) { return now - jump > jumpsTime; });
	if (jumps.size() >= allowedJumps)
	{
		return false;
	}
	jumps.push_back(now);
	return true;
}

} // namespace network::mp_server
