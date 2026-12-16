#include "stdafx.h"
#include "doctest.h"
#include "logcapture.h"
#include "vehicle.h"

#include <algorithm>
#include <string_view>

// a word where the .fiz has a number in a list of numbers (LoadMinOffset, DoorPermitList, SpeedButtons): the vehicle
// loads, the word is logged as bad data and a default stands in for it, rather than the exception of std::stoi /
// std::stof / std::stod ending the simulator. the numbers keep loading as they did

using test::definition;
using test::vehicle;

namespace {

bool logged(std::vector<std::string> const &Lines, std::string_view const Text)
{
	return std::ranges::any_of(Lines, [&](std::string_view const Line) { return Line.find(Text) != std::string_view::npos; });
}

} // namespace

TEST_CASE("fiz bad numbers: a word in LoadMinOffset keeps the offset of the load before it")
{
	test::log_capture const log;
	vehicle wagon{definition::load("wagon").set("Load", "LoadAccepted", "coal,sand,gravel").set("Load", "LoadMinOffset", "0.5,lots")};

	REQUIRE(wagon->LoadAttributes.size() == 3);
	CHECK(wagon->LoadAttributes[0].offset_min == doctest::Approx(0.5f));
	CHECK(wagon->LoadAttributes[1].offset_min == doctest::Approx(0.5f));
	// the last offset of the list goes on for the rest of the loads, as with a list that ends early
	CHECK(wagon->LoadAttributes[2].offset_min == doctest::Approx(0.5f));
	CHECK(logged(log.lines(), R"(Bad data: LoadMinOffset "lots")"));
}

TEST_CASE("fiz bad numbers: the offsets of LoadMinOffset load as they did")
{
	test::log_capture const log;
	vehicle wagon{definition::load("wagon").set("Load", "LoadAccepted", "coal,sand").set("Load", "LoadMinOffset", "0.25,-0.1")};

	REQUIRE(wagon->LoadAttributes.size() == 2);
	CHECK(wagon->LoadAttributes[0].offset_min == doctest::Approx(0.25f));
	CHECK(wagon->LoadAttributes[1].offset_min == doctest::Approx(-0.1f));
	CHECK_FALSE(logged(log.lines(), "Bad data"));
}

TEST_CASE("fiz bad numbers: a word in DoorPermitList is a preset that permits no doors")
{
	test::log_capture const log;
	vehicle wagon{definition::load("wagon").set("Doors", "DoorPermitList", "1|both|3").set("Doors", "DoorPermitListDefault", 3)};

	REQUIRE(wagon->Doors.permit_presets.size() == 3);
	CHECK(wagon->Doors.permit_presets[0] == 1);
	CHECK(wagon->Doors.permit_presets[1] == 0);
	CHECK(wagon->Doors.permit_presets[2] == 3);
	CHECK(wagon->Doors.permit_preset == 2);
	CHECK(logged(log.lines(), R"(Bad data: DoorPermitList "both")"));
}

TEST_CASE("fiz bad numbers: a word in SpeedButtons leaves that button its default speed")
{
	// the speeds of the buttons are the vehicle's own (no accessor): the vehicle loads, and the word is logged
	test::log_capture const log;
	vehicle wagon{definition::load("wagon").set("SpeedControl", "SpeedButtons", "35|fast|55")};

	CHECK(wagon->Mass() > 0.0);
	CHECK(logged(log.lines(), R"(Bad data: SpeedButtons "fast")"));
	CHECK(logged(log.lines(), "40 used instead"));
}
