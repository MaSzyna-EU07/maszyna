#include "stdafx.h"
#include "doctest.h"
#include "vehicle.h"
#include "consist.h"

#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

// which vehicle of a unit the black box takes the train protection and the acceleration from: the one the cab is in, not the one with
// the motors

using test::definition;
using test::vehicle;

TEST_CASE("blackbox: only the train protection of the vehicle driven from is on")
{
	vehicle driven{definition::fiz("4e_v1/4e"), 0.0, "driven", 1};
	vehicle next{definition::fiz("4e_v1/4e"), 0.0, "next"};
	driven->Attach(VehicleEnd::rear, VehicleEnd::rear, &next.physics(), test::consist::full_coupling, true, false);
	driven->CabActivisation(true);
	// the supply comes on: the cab signalling asks for an acknowledgement, where the protection is on
	driven->SecuritySystem.update(0.1, 0.0, true, 1);
	next->SecuritySystem.update(0.1, 0.0, true, 0);
	CHECK(driven->SecuritySystem.is_blinking());
	CHECK_FALSE(next->SecuritySystem.is_blinking());
}

TEST_CASE("blackbox: the train protection and the acceleration are of the occupied vehicle")
{
	// read as text: the recorder needs the whole of the simulator to link
	std::ifstream input{(std::filesystem::path{EU07_GAME_DATA} / ".." / "simulation/blackboxrecorder.cpp").lexically_normal(), std::ios::binary};
	REQUIRE(input.is_open());
	std::string const text{std::istreambuf_iterator<char>{input}, std::istreambuf_iterator<char>{}};
	for (auto const *wrong : {"Controlling.SecuritySystem", "controlling->SecuritySystem", "controlling->AccS()"})
	{
		CAPTURE(wrong);
		CHECK(text.find(wrong) == std::string::npos);
	}
	for (auto const *right : {"Occupied.SecuritySystem.is_blinking()", "occupied->SecuritySystem", "occupied->AccS()"})
	{
		CAPTURE(right);
		CHECK(text.find(right) != std::string::npos);
	}
}
