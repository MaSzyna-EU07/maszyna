/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// whether the states a player sends could be true: they are of one train, and it goes no faster than it says. the server doesn't know the
// tracks, so a train which drives off them at a likely speed passes

#pragma once

#include <deque>
#include <optional>
#include <span>
#include <string>
#include <unordered_map>
#include <vector>

#include <glm/glm.hpp>

#include "network/mp_protocol.h"
#include "network/server/serverlimits.h"

namespace network::mp_server
{

class MovementGuard
{
  public:
	enum class Verdict
	{
		good,
		refused, // the state isn't to be used
		banned // too many jumps: the player is to be disconnected
	};

	// the vehicles the player drives from now on. one new to the player may be anywhere, as the player took another train; one the
	// player had goes on from its last place, so letting go of a train and taking it again doesn't move it
	// the train: all the player's game has coupled, in its order, with those the player was refused, which hold the others apart;
	// none when it's the consist itself
	void SetConsist(std::span<remote_vehicle_desc const> consist, double now, std::span<remote_vehicle_desc const> train = {});
	// the player went to another scenery: its vehicles are others, the jumps and the new places still count
	void NewScenery();
	// the vehicles of the states which the player drives
	std::vector<remote_vehicle_state> Own(std::vector<remote_vehicle_state> states) const;
	// of the states of Own(), the times in seconds
	Verdict Check(std::span<remote_vehicle_state const> states, double now);

  private:
	struct Vehicle
	{
		double middle{0.0}; // of the vehicle along the train, the couplings as long as they may be [m]
		std::optional<glm::dvec3> place; // none until its first state
		std::optional<double> releasedAt; // while the player doesn't drive it
		bool returned{false}; // driven again, and no state of it came since
		double away{0.0}; // how long the player didn't drive it
	};

	bool isOneTrain(std::span<remote_vehicle_state const> states) const;
	bool isWithinReach(std::span<remote_vehicle_state const> states) const;
	bool isNewPlace(std::span<remote_vehicle_state const> states) const;
	double furthestMove(std::span<remote_vehicle_state const> states) const;
	void extendReach(double newSpeed, double now);
	void accept(std::span<remote_vehicle_state const> states, double newSpeed, double newReach);
	bool countJump(double now);

	std::unordered_map<std::string, Vehicle> vehicles;
	double speed{0.0}; // [m/s]
	double reach; // how far the train may have gone since its last state [m]
	double checkedAt{0.0};
	std::optional<double> refusedSince;
	std::deque<double> jumps;
	std::optional<glm::dvec3> lastPlace; // of the train
	TimedLimit newPlaces;

  public:
	MovementGuard();
};

} // namespace network::mp_server
