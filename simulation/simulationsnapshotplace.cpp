/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "simulation/simulationsnapshotplace.h"

#include <algorithm>
#include <cmath>
#include <string_view>
#include <utility>

namespace simulation::snapshot {

namespace {

bool close(std::vector<double> const &First, std::vector<double> const &Second)
{
	return std::ranges::equal(First, Second, [](double const One, double const Other) { return std::abs(One - Other) <= place_tolerance; });
}

// the numbers of the key. returns: none if there are none, or one of them isn't finite
std::optional<std::vector<double>> finite_numbers(record const &Entry, std::string_view const Key)
{
	auto const text{Entry.text(Key)};
	auto numbers{text_numbers(text)};
	// one which can't be read is left out, and those after it would be other ones
	if (std::cmp_not_equal(numbers.size(), std::ranges::count(text, ',') + 1) || false == std::ranges::all_of(numbers, [](double const Number) { return std::isfinite(Number); }))
	{
		Entry.refuse(Key, "it isn't a list of numbers");
		return std::nullopt;
	}
	return numbers;
}

} // namespace

void set_place(record &Entry, thing_place const &Place)
{
	Entry.set("kind", Place.kind).set("points", numbers_text(Place.points));
	if (false == Place.sizes.empty())
		Entry.set("sizes", numbers_text(Place.sizes));
}

std::optional<thing_place> read_place(record const &Entry)
{
	auto points{finite_numbers(Entry, "points")};
	if (false == points.has_value())
		return std::nullopt;
	if (points->size() % 3 != 0)
	{
		Entry.refuse("points", "a point has three numbers");
		return std::nullopt;
	}
	std::vector<double> sizes;
	if (Entry.has("sizes"))
	{
		auto numbers{finite_numbers(Entry, "sizes")};
		if (false == numbers.has_value())
			return std::nullopt;
		sizes = std::move(*numbers);
	}
	return thing_place{Entry.text("kind"), std::move(*points), std::move(sizes)};
}

bool same_place(thing_place const &First, thing_place const &Second)
{
	return First.kind == Second.kind && close(First.points, Second.points) && close(First.sizes, Second.sizes);
}

void place_index::add(std::size_t const Thing, thing_place Place)
{
	if (Place.points.empty())
		return;
	auto const first{Place.points.front()};
	m_things.emplace(first, std::pair{std::move(Place), Thing});
}

place_index::match place_index::find(thing_place const &Place) const
{
	match result;
	if (Place.points.empty())
		return result;
	auto const last{m_things.upper_bound(Place.points.front() + place_tolerance)};
	for (auto thing{m_things.lower_bound(Place.points.front() - place_tolerance)}; thing != last; ++thing)
	{
		auto const &[place, index]{thing->second};
		if (false == same_place(place, Place))
			continue;
		if (result.count == 0)
			result.thing = index;
		++result.count;
	}
	return result;
}

} // namespace simulation::snapshot
