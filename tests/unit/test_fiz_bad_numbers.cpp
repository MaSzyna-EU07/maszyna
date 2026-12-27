#include "stdafx.h"
#include "doctest.h"
#include "logcapture.h"
#include "vehicle.h"
#include "physics/components/inverterfrequency.h"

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

// a size of a list beyond its table: the positions stay within what the table holds, and the sizes of the game's own vehicles
// (at most 16 lights, 50 positions of the controller, 64 rows of RList) load as they are
TEST_CASE("fiz bad numbers: the positions of the lights and of the compressors stay within their tables")
{
	for (auto const size : {-3, 40, 2000000000})
	{
		CAPTURE(size);
		vehicle wagon{definition::load("wagon").set("LightsList", "Size", size).set("LightsList", "Default", size).set("CompressorList", "Size", size).set("CompressorList", "Default", size)};
		CHECK(wagon->LightsPosNo >= 0);
		CHECK(wagon->LightsPosNo <= 18);
		// the default position is taken when the vehicle is set up, with any position there is
		CHECK(wagon->LightsPos() >= 0);
		CHECK(wagon->LightsPos() <= 18);
		CHECK(wagon->air.compressor.config.listPositions >= 0);
		CHECK(wagon->air.compressor.config.listPositions <= 8);
		CHECK(wagon->air.compressor.config.listDefaultPosition >= 0);
		CHECK(wagon->air.compressor.config.listDefaultPosition <= 8);
	}
	vehicle wagon{definition::load("wagon").set("LightsList", "Size", 16).set("LightsList", "Default", 4)};
	CHECK(wagon->LightsPosNo == 16);
	CHECK(wagon->LightsPos() == 4);
}

TEST_CASE("fiz bad numbers: the positions of the controller stay within RList")
{
	for (auto const &[given, taken] : {std::pair{-1, 0}, std::pair{50, 50}, std::pair{5000, 63}})
	{
		CAPTURE(given);
		vehicle wagon{definition::load("wagon").set("Cntrl", "MCPN", given)};
		CHECK(wagon->MainCtrlPosNo == taken);
	}
}

TEST_CASE("fiz bad numbers: the positions of the controller of a diesel stay within its table")
{
	for (auto const &[given, taken] : {std::pair{24, 24}, std::pair{32, 32}, std::pair{50, 32}})
	{
		CAPTURE(given);
		vehicle loco{definition::load("diesel_electric").set("Cntrl", "MCPN", given)};
		CHECK(loco->MainCtrlPosNo == taken);
	}
}

TEST_CASE("fiz bad numbers: a size which is cut is told in the log")
{
	test::log_capture const log;
	vehicle wagon{definition::load("wagon").set("LightsList", "Size", 40)};
	CHECK(logged(log.lines(), "Bad data: LightsList Size 40"));
	CHECK(logged(log.lines(), "18 used instead"));
}

TEST_CASE("fiz bad numbers: a transmission without both numbers of teeth stays 1:1")
{
	for (auto const *trans : {"79", "(p5)"})
	{
		CAPTURE(trans);
		test::log_capture const log;
		vehicle loco{definition::load("diesel_electric").set("Engine", "Trans", trans)};
		CHECK(loco->Transmision.Ratio == doctest::Approx(1.0));
		CHECK(logged(log.lines(), "Wrong transmition definition"));
	}
	vehicle loco{definition::load("diesel_electric").set("Engine", "Trans", "18:79")};
	CHECK(loco->Transmision.Ratio == doctest::Approx(79.0 / 18.0));
}

TEST_CASE("fiz bad numbers: the sizes of the tables of the inverters are checked")
{
	for (auto const *section : {"ffList", "ffBrakeList"})
	{
		CAPTURE(section);
		test::log_capture const log;
		vehicle wagon{definition::load("wagon").set(section, "Size", 40)};
		CHECK(logged(log.lines(), std::string{"Bad data: "} + section + " Size 40"));
		CHECK(logged(log.lines(), "33 used instead"));
	}
}

TEST_CASE("fiz: the frequency of the inverters goes by the rows of its table")
{
	using physics::inverter_frequency;
	TFFSchemeTable table;
	table[0] = {0.0, 1.0};
	table[1] = {40.0, 1.0};
	table[2] = {74.0, 2.3};
	CHECK(inverter_frequency(table, 3, 20.0) == doctest::Approx(1.0));
	CHECK(inverter_frequency(table, 3, 57.0) == doctest::Approx(1.65));
	CHECK(inverter_frequency(table, 3, 74.0) == doctest::Approx(2.3));
	// above the last row, down to the empty one after it
	CHECK(inverter_frequency(table, 3, 74.5) == doctest::Approx(1.15));
	CHECK(inverter_frequency(table, 3, 75.0) == doctest::Approx(0.0));
	// the same with a full table
	for (std::size_t row = 0; row < table.size(); ++row)
		table[row] = {static_cast<double>(row), 2.0};
	CHECK(inverter_frequency(table, 33, 31.5) == doctest::Approx(2.0));
	CHECK(inverter_frequency(table, 33, 33.0) == doctest::Approx(0.0));
	CHECK(inverter_frequency(table, 40, 33.0) == doctest::Approx(0.0));
}
