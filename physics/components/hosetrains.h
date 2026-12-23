/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the trains of the air exchange through the hoses (physics::Vehicle::UpdatePipeCouplers()) kept from one step to the next

#pragma once

#include <array>
#include <cstddef>
#include <functional>
#include <vector>

namespace physics
{

class Vehicle;

// the trains of the hose exchange of the brake and the main reservoir pipe, worked out from the list of vehicles given,
// which of them stepped the pipe and which neighbours their hoses join them to. they change only with a coupling or an
// uncoupling, a vehicle going to sleep or waking up, or one added or taken away, so they're kept while all of that
// stays as it was in the step before, which is checked on every step: kept or worked out again, they're the same
class hose_trains_cache
{
  public:
	// what the trains of a pipe were worked out from, for one vehicle of the list
	struct input
	{
		Vehicle const *vehicle{nullptr};
		std::array<Vehicle const *, 2> joined{nullptr, nullptr}; // the neighbour the hose of each end joins it to, or none
		bool pending{false}; // the vehicle stepped the pipe
		bool operator==(input const &) const = default;
	};
	// the trains of a pipe
	struct pipe
	{
		std::vector<input> inputs;
		std::vector<input> scratch; // the inputs of the step, read in to be compared with those, kept for the memory
		std::vector<std::size_t> trains; // the train of each vehicle of the list, none for one which didn't step the pipe
		std::vector<std::size_t> firsts; // train t is members[firsts[t]] up to members[firsts[t + 1]], not included
		std::vector<std::size_t> members; // the indices in the list of the vehicles of each train, in the order of the list
		// the trains which send air into the same vehicle that didn't step the pipe (it ends both of them) make a cluster;
		// the clusters share no vehicle, so they can be exchanged at once. cluster c is the trains clustertrains[clusterfirsts[c]]
		// up to clustertrains[clusterfirsts[c + 1]], not included, in their order
		std::vector<std::size_t> clusterfirsts;
		std::vector<std::size_t> clustertrains;
		bool valid{false};
	};
	pipe brake;
	pipe main;
	// calls Work(index) for each index below Count, in any order and on any threads, and returns when all are done
	// (worker_pool::run()). Members is how many vehicles all of them exchange, for telling whether the work is worth more
	// than one thread. none: one after another
	std::function<void(std::size_t Count, std::size_t Members, std::function<void(std::size_t)> const &Work)> run;
};

// physics::Vehicle::UpdatePipeCouplers(), with the trains kept in Cache from one call to the next. for one list of
// vehicles which comes back in every step (all of the scenery's, vehicle_table::update_brake_pipes())
void UpdatePipeCouplers(std::vector<Vehicle *> const &Vehicles, double dt, hose_trains_cache &Cache);

} // namespace physics
