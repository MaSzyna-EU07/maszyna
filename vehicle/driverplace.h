/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "utilities/parser.h"

#include <glm/glm.hpp>

#include <format>
#include <optional>
#include <string>

// where the driver of a cab is and looks, as the .mmd gives it right behind the dimensions of the cab: driverNangle:, driverNpos: and
// driverNsitpos:, each optional and in any order (eu07/maszyna#646)
struct driver_place
{
	std::optional<glm::vec2> angle; // pitch and yaw, rad
	std::optional<glm::dvec3> position; // m
	std::optional<glm::dvec3> sitting; // m, that of the position when only that one is given
};

// reads the entries of the cab. Token: the one read last, leaves there the first one which isn't theirs
inline driver_place read_driver_place(cParser &Parser, std::string &Token, int const Cab)
{
	auto const anglelabel{std::format("driver{}angle:", Cab)};
	auto const positionlabel{std::format("driver{}pos:", Cab)};
	auto const sittinglabel{std::format("driver{}sitpos:", Cab)};
	auto const read_point = [&Parser]() {
		glm::dvec3 point{0.0};
		Parser.getTokens(3, false);
		Parser >> point.x >> point.y >> point.z;
		return point;
	};

	driver_place place;
	while (true)
	{
		if (Token == anglelabel)
		{
			glm::vec2 angle{0.f};
			Parser.getTokens(2, false);
			Parser >> angle.y >> angle.x; // the yaw first, both in degrees
			place.angle = glm::radians(angle);
		}
		else if (Token == positionlabel)
		{
			place.position = read_point();
		}
		else if (Token == sittinglabel)
		{
			place.sitting = read_point();
		}
		else
		{
			break;
		}
		Token.clear();
		Parser.getTokens();
		Parser >> Token;
	}
	if (false == place.sitting.has_value())
	{
		place.sitting = place.position;
	}
	return place;
}
