/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// physics.parallelchecks: the checks of every vehicle of the table on the threads of worker_pool (vehicle/dynamic/parallelchecks.h)
// give what one loop over the table gives: the same lists in the same order, and, where telling of one vehicle can change the
// ones after it, the same vehicles told of

#include "stdafx.h"
#include "vehicle/dynamic/parallelchecks.h"
#include "utilities/Globals.h"

#include "doctest.h"

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <random>
#include <vector>

namespace
{

// Global.performance_multithreading on for the test, as it was after it
struct multithreading_on
{
	bool const was{Global.performance_multithreading};
	multithreading_on() { Global.performance_multithreading = true; }
	~multithreading_on() { Global.performance_multithreading = was; }
	multithreading_on(multithreading_on const &) = delete;
	multithreading_on &operator=(multithreading_on const &) = delete;
};

// what a check adds for a vehicle: none for most, one or two for some, as the pairs at the switches
void pairsOf(std::size_t const vehicle, std::vector<std::size_t> &items)
{
	if (vehicle % 5 == 0)
	{
		items.push_back(vehicle);
	}
	if (vehicle % 35 == 0)
	{
		items.push_back(vehicle + 100000);
	}
}

void gather(std::size_t const first, std::size_t const last, std::vector<std::size_t> &items)
{
	for (auto vehicle{first}; vehicle < last; ++vehicle)
	{
		pairsOf(vehicle, items);
	}
}

// the vehicles of vehicle_table::report_derailments(): derailed or not, told of or not. telling of one can derail another one or
// put it back on the rails, as the events of a scenery could
struct table
{
	struct vehicle
	{
		bool derailed{false};
		bool told{false};
		int reaches{0}; // the vehicle telling of this one reaches, so many places away; 0: none
	};
	std::vector<vehicle> vehicles;
	std::vector<std::size_t> reports;

	bool untold(std::size_t const index) const
	{
		return vehicles[index].derailed != vehicles[index].told;
	}
	// true: told
	bool tell(std::size_t const index)
	{
		auto &vehicle{vehicles[index]};
		if (false == vehicle.derailed)
		{
			vehicle.told = false;
			return false;
		}
		if (vehicle.told)
		{
			return false;
		}
		vehicle.told = true;
		reports.push_back(index);
		if (auto const other{static_cast<std::ptrdiff_t>(index) + vehicle.reaches}; vehicle.reaches != 0 && other >= 0 && other < static_cast<std::ptrdiff_t>(vehicles.size()))
		{
			vehicles[static_cast<std::size_t>(other)].derailed = false == vehicles[static_cast<std::size_t>(other)].derailed;
		}
		return true;
	}
};

table randomTable(std::mt19937 &random, std::size_t const count) // NOSONAR(cpp:S2245) made-up tables, not security: they must repeat from the seed
{
	table result;
	result.vehicles.resize(count);
	std::uniform_int_distribution chance{0, 99};
	std::uniform_int_distribution reach{-40, 40};
	for (auto &vehicle : result.vehicles)
	{
		vehicle.derailed = chance(random) < 4;
		vehicle.told = chance(random) < 3;
		vehicle.reaches = chance(random) < 50 ? reach(random) : 0;
	}
	return result;
}

} // namespace

TEST_CASE("parallel checks: the list put together from the parts is the one of one loop over the table")
{
	multithreading_on const multithreading;
	worker_pool pool;
	for (std::size_t const count : {std::size_t{0}, std::size_t{1}, std::size_t{63}, std::size_t{64}, std::size_t{65}, std::size_t{1000}, std::size_t{1500}})
	{
		std::vector<std::size_t> loop;
		gather(0, count, loop);
		for (std::size_t const threads : {std::size_t{1}, std::size_t{2}, std::size_t{5}, worker_pool::capacity()})
		{
			CAPTURE(count);
			CAPTURE(threads);
			// what the list held before goes
			std::vector<std::size_t> items{1, 2, 3};
			parallel_checks::InOrder(items, count, threads, pool, gather);
			CHECK(items == loop);
		}
	}
}

TEST_CASE("parallel checks: each vehicle is checked once")
{
	multithreading_on const multithreading;
	worker_pool pool;
	for (std::size_t const count : {std::size_t{0}, std::size_t{1}, std::size_t{100}, std::size_t{1500}})
	{
		CAPTURE(count);
		std::vector<std::atomic<int>> calls(count);
		parallel_checks::Each(count, worker_pool::capacity(), pool, [&calls](std::size_t const vehicle) { calls[vehicle].fetch_add(1, std::memory_order_relaxed); });
		CHECK(std::ranges::all_of(calls, [](std::atomic<int> const &made) { return made.load() == 1; }));
	}
}

TEST_CASE("parallel checks: only the flagged vehicles are visited while none tells of anything")
{
	std::vector<std::size_t> visited;
	auto const silent{[&visited](std::size_t const vehicle) {
		visited.push_back(vehicle);
		return false;
	}};
	parallel_checks::VisitFlagged({}, 20, silent);
	CHECK(visited.empty());
	parallel_checks::VisitFlagged({3, 8, 15}, 20, silent);
	CHECK(visited == std::vector<std::size_t>{3, 8, 15});
}

TEST_CASE("parallel checks: after a vehicle told of, every one after it is visited")
{
	std::vector<std::size_t> visited;
	parallel_checks::VisitFlagged({3, 5, 8}, 10, [&visited](std::size_t const vehicle) {
		visited.push_back(vehicle);
		return vehicle == 5;
	});
	CHECK(visited == std::vector<std::size_t>{3, 5, 6, 7, 8, 9});
}

TEST_CASE("parallel checks: the derailments told are those one loop over the table tells, whatever telling does to the others")
{
	multithreading_on const multithreading;
	worker_pool pool;
	std::mt19937 random{20261215}; // NOSONAR(cpp:S2245) made-up tables, not security: they must repeat from the seed
	std::size_t told{0};
	for (int round = 0; round < 500; ++round)
	{
		auto const start{randomTable(random, 700)};
		auto loop{start};
		for (std::size_t index = 0; index < loop.vehicles.size(); ++index)
		{
			loop.tell(index);
		}
		auto checked{start};
		std::vector<std::uint32_t> flagged;
		parallel_checks::InOrder(flagged, checked.vehicles.size(), worker_pool::capacity(), pool, [&checked](std::size_t const first, std::size_t const last, std::vector<std::uint32_t> &places) {
			for (auto index{first}; index < last; ++index)
			{
				if (checked.untold(index))
				{
					places.push_back(static_cast<std::uint32_t>(index));
				}
			}
		});
		parallel_checks::VisitFlagged(flagged, checked.vehicles.size(), [&checked](std::size_t const index) { return checked.tell(index); });
		REQUIRE(checked.reports == loop.reports);
		REQUIRE(std::ranges::equal(checked.vehicles, loop.vehicles, [](auto const &one, auto const &other) { return one.derailed == other.derailed && one.told == other.told; }));
		told += loop.reports.size();
	}
	// and there was something to tell in them
	CHECK(told > 500);
}
