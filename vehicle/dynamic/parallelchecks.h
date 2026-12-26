/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "utilities/workerpool.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

// physics.parallelchecks: the checks vehicle_table::update() makes of every vehicle of the table, to find the few which have
// something to do (a pair at a switch or a crossing, a derailment to tell, a buffer stop ahead), on the threads of worker_pool.
// a check only reads the world and changes nothing but its own vehicle, so the parts of the table can be checked in any order;
// what comes of the checks is put together in the order of the table, as one loop over it gives it
namespace parallel_checks
{

// the vehicles a thread takes at a time, and the vehicles worth one more thread: a check reads a little of each vehicle, most of
// its time waiting for the memory, so waking a thread pays off only for a few hundred of them
inline constexpr std::size_t vehiclesPerPart{64};
inline constexpr std::size_t vehiclesPerThread{256};

// the items gather(first, last, items) adds for the vehicles from first to last (last not among them), for all the vehicles
// below count, in their order: the list one loop over them makes. with one thread it is that loop
template <typename Item, typename Gather>
void InOrder(std::vector<Item> &items, std::size_t const count, std::size_t const threads, worker_pool &pool, Gather const &gather)
{
	items.clear();
	if (threads <= 1)
	{
		gather(std::size_t{0}, count, items);
		return;
	}
	// a list for each part, put together in the order of the parts once all of them are done
	std::vector<std::vector<Item>> lists((count + vehiclesPerPart - 1) / vehiclesPerPart);
	pool.run(lists.size(), threads, [&gather, &lists, count](std::size_t const part) {
		gather(part * vehiclesPerPart, std::min(count, (part + 1) * vehiclesPerPart), lists[part]);
	});
	for (auto const &list : lists)
	{
		items.insert(items.end(), list.begin(), list.end());
	}
}

// check(index) for each vehicle below count, in no order
template <typename Check>
void Each(std::size_t const count, std::size_t const threads, worker_pool &pool, Check const &check)
{
	auto const parts{(count + vehiclesPerPart - 1) / vehiclesPerPart};
	pool.run(parts, threads, [&check, count](std::size_t const part) {
		auto const last{std::min(count, (part + 1) * vehiclesPerPart)};
		for (auto index{part * vehiclesPerPart}; index < last; ++index)
		{
			check(index);
		}
	});
}

// visit(index) for the vehicles flagged by a check, in the order of the table, given that for the others it would do nothing.
// once a visit tells it did something (returns true), it goes on through every vehicle after that one, flagged or not: what the
// visit did can reach the vehicles checked before it, as when they were visited one after another
template <typename Visit>
void VisitFlagged(std::vector<std::uint32_t> const &flagged, std::size_t const count, Visit const &visit)
{
	for (auto const place : flagged)
	{
		if (false == visit(static_cast<std::size_t>(place)))
		{
			continue;
		}
		for (auto index{static_cast<std::size_t>(place) + 1}; index < count; ++index)
		{
			visit(index);
		}
		return;
	}
}

} // namespace parallel_checks
