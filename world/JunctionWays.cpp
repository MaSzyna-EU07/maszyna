/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/JunctionWays.h"

#include <glm/trigonometric.hpp>

namespace junction_ways
{

namespace
{

// a way turning more than this [degrees] isn't straight on
constexpr double sideways{50.0};

Kind kindOf(double const turn)
{
	using enum Kind;
	if (turn > glm::radians(sideways))
	{
		return left;
	}
	return turn < -glm::radians(sideways) ? right : straight;
}

// two ways of the same kind are told apart by which one is more to the left
void tellApart(Kind &left, Kind &right)
{
	if (left == Kind::right)
	{
		left = Kind::straight;
	}
	else if (left == Kind::left)
	{
		right = Kind::straight;
	}
	else
	{
		left = Kind::left;
		right = Kind::right;
	}
}

} // namespace

std::vector<Kind> KindsOf(std::span<double const> const Turns)
{
	using enum Kind;
	if (Turns.size() == 3)
	{
		return {left, straight, right};
	}
	std::vector<Kind> result;
	for (auto const turn : Turns)
	{
		result.emplace_back(kindOf(turn));
	}
	if (result.size() == 2 && result[0] == result[1])
	{
		tellApart(result[0], result[1]);
	}
	return result;
}

} // namespace junction_ways
