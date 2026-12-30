/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>
#include <cstddef>
#include <initializer_list>
#include <optional>

// the ways through a crossroads of roads (tt_Cross) and the ends they join, by number: no track is touched, nothing is drawn.
// the ends are numbered 0 to 3, as the roads joined to them have it: 0 and 1 the ends of the first path of the crossroads, 2 and 3
// those of the second one. a way has a code, 1 to 6, below 0 for the way driven the other way round; of three roads there are three
// ways, and the end 3 lies where the end 0 is
namespace cross_ways
{

// the most ways a crossroads can have
constexpr int mostWays{6};

constexpr int Count(int const Roads)
{
	return Roads == 4 ? mostWays : 3;
}

// the end the way of the code leads to, -1 for none. the way starts at End( Roads, -Code )
constexpr int End(int const Roads, int const Code)
{
	constexpr std::array<int, 2 * mostWays + 1> four{3, 0, 2, 1, 2, 0, -1, 1, 3, 2, 0, 3, 1};
	constexpr std::array<int, 2 * mostWays + 1> three{3, 0, 2, 1, 2, 0, -1, 1, 0, 2, 0, 3, 1};
	if (Code < -mostWays || Code > mostWays)
	{
		return -1;
	}
	auto const index{static_cast<std::size_t>(Code + mostWays)};
	return Roads == 4 ? four[index] : three[index];
}

// the code of the way straight on for a vehicle which gets on at the end Entry
constexpr int Straight(int const Roads, int const Entry)
{
	for (auto const code : {1, -1, 2, -2})
	{
		if (End(Roads, -code) == Entry)
		{
			return code;
		}
	}
	return 1;
}

// the code of the way a vehicle takes which gets on at the end Entry and wishes to go by the way Wish (0: it hasn't picked one).
// a way it's on already, or came by, may be told the other way round. straight on, if the way wished for doesn't touch that end
constexpr int Route(int const Roads, int const Entry, int const Wish)
{
	if (Wish != 0 && Wish >= -Count(Roads) && Wish <= Count(Roads))
	{
		for (auto const code : {Wish, -Wish})
		{
			if (End(Roads, -code) == Entry)
			{
				return code;
			}
		}
	}
	return Straight(Roads, Entry);
}

// a vehicle on a crossroads as one going by a way of it sees it
struct Place
{
	double along; // [m] from the start of that way
	int sense; // 1: the way the vehicle is on runs along that one, -1: against it
};

// the place on the way Way, Length [m] long, of a vehicle Position [m] along the way Other, Otherlength [m] long: the two part at one
// end or meet at one. none where they only cross each other
constexpr std::optional<Place> PlaceOn(int const Roads, int const Way, double const Length, int const Other, double const Position, double const Otherlength)
{
	for (auto const code : {Other, -Other})
	{
		auto const travelled{code > 0 ? Position : Otherlength - Position};
		if (code == Way || End(Roads, -code) == End(Roads, -Way))
		{
			return Place{travelled, code > 0 ? 1 : -1};
		}
		if (End(Roads, code) == End(Roads, Way))
		{
			return Place{Length - (Otherlength - travelled), code > 0 ? 1 : -1};
		}
	}
	return std::nullopt;
}

} // namespace cross_ways
