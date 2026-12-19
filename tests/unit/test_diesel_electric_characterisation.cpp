#include "stdafx.h"

#include <array>
#include <cmath>
#include <cstdint>
#include <format>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "doctest.h"
#include "drive.h"

// what the engine of a diesel-electric does over a whole run (physics/components/diesel.cpp: the revolutions of its governor,
// the force from its generator): started up, notched up, the second controller up and down, notched down and coasting. once a
// second the revolutions, the power, the current, the voltage and the force are rounded and joined into a text, which is kept
// as a hash

using test::definition;
using test::vehicle;

namespace {

test::track const level{0.15, 0.0};
char const *const st44_file{"docs/st44_v2/st44.fiz.inc"};

std::uint64_t fnv(std::string const &Text)
{
	std::uint64_t hash{14695981039346656037ull};
	for (auto const c : Text)
	{
		hash ^= static_cast<unsigned char>(c);
		hash *= 1099511628211ull;
	}
	return hash;
}

void sample(std::string &Log, physics::Vehicle const &Loco)
{
	Log += std::format("{} {} {} {} {} {};", std::llround(60.0 * Loco.enrot), std::llround(Loco.EnginePower), std::llround(Loco.Im), std::llround(Loco.EngineVoltage), std::llround(Loco.Ft() / 10.0),
	                   std::llround(Loco.Vel * 10.0));
}

void driveSampled(test::driven const &Driven, std::string &Log, int const Seconds)
{
	for (int second = 0; second < Seconds; ++second)
	{
		test::drive(Driven, level, 1.0);
		sample(Log, Driven.controlling);
	}
}

struct cycle_result
{
	bool ready{false};
	std::size_t length{0};
	std::uint64_t hash{0};
	std::string log;
};

cycle_result runCycle(definition const &Definition)
{
	vehicle loco{Definition, 0.0, "diesel", 1};
	auto const driven{test::driving(loco)};
	auto &cab{driven.cab};
	auto &controlling{driven.controlling};
	std::string log;
	cycle_result result;
	// started up a second at a time, with the engine seen cranking and firing
	for (int second = 0; second < 300 && false == result.ready; ++second)
	{
		result.ready = test::start_up(driven, level, 1.0);
		sample(log, controlling);
	}
	test::release_brakes(cab);
	driveSampled(driven, log, 5);
	for (int i = 0; i < 3 && cab.DirActive <= 0; ++i)
	{
		cab.DirectionForward();
	}
	driveSampled(driven, log, 20);
	// the first position, waiting there for the line contactors, then up a notch a second to full power
	controlling.IncMainCtrl(1);
	for (int i = 0; i < 90 && false == controlling.lineContactors.IsClosed(); ++i)
	{
		driveSampled(driven, log, 1);
	}
	for (int i = 0; i < 40 && false == controlling.IsMainCtrlMaxPowerPos(); ++i)
	{
		controlling.IncMainCtrl(1);
		driveSampled(driven, log, 1);
	}
	driveSampled(driven, log, 60);
	for (int i = 0; i < 20 && controlling.IncScndCtrl(1); ++i)
	{
		driveSampled(driven, log, 2);
	}
	driveSampled(driven, log, 10);
	for (int i = 0; i < 20 && controlling.DecScndCtrl(1); ++i)
	{
		driveSampled(driven, log, 1);
	}
	for (int i = 0; i < 40 && controlling.DecMainCtrl(1); ++i)
	{
		driveSampled(driven, log, 2);
	}
	driveSampled(driven, log, 20);
	// the engine stopped: its revolutions go down
	controlling.MainSwitch(false);
	driveSampled(driven, log, 30);
	result.length = log.size();
	result.hash = fnv(log);
	result.log = log;
	return result;
}

nlohmann::ordered_json generatorRows()
{
	auto rows{nlohmann::ordered_json::array()};
	std::ifstream file{std::string{EU07_UNIT_TESTS_DATA} + "/sm31/degenui_table.txt"};
	REQUIRE(file.is_open());
	std::string line;
	while (std::getline(file, line))
	{
		std::istringstream row{line};
		std::array<double, 3> point{};
		if (row >> point[0] >> point[1] >> point[2])
		{
			rows.push_back(nlohmann::ordered_json::array({static_cast<int>(point[0]), point[1], point[2]}));
		}
	}
	return rows;
}

void report(char const *const Name, cycle_result const &Result)
{
	MESSAGE(Name, ": ready ", Result.ready, ", ", Result.length, " characters, hash ", Result.hash, ", the run: ", Result.log);
}

} // namespace

TEST_CASE("diesel-electric run: the book's SM31 by its table of positions, the revolutions by the ramp")
{
	auto const result{runCycle(definition::load("sm31_book"))};
	report("sm31 ramp", result);
	CHECK(result.ready);
	CHECK(result.length == 4224);
	CHECK(result.hash == 15403870702352304584ull);
}

TEST_CASE("diesel-electric run: the book's SM31 by its table of positions, governed")
{
	auto const result{runCycle(definition::load("sm31_book").set("Engine", "DieselTorqueModel", "Yes"))};
	report("sm31 governed", result);
	CHECK(result.ready);
	CHECK(result.length == 4219);
	CHECK(result.hash == 12168350997515571450ull);
}

TEST_CASE("diesel-electric run: the SM31 with the characteristic of its generator and the load regulator, governed")
{
	auto const result{runCycle(definition::load("sm31_book")
	                               .set("DEGenUI", "rows", generatorRows())
	                               .set("Engine", "GenExcitationTime", 0.35)
	                               .set("Engine", "LoadRegulatorTime", 9)
	                               .set("Engine", "DieselTorqueModel", "Yes"))};
	report("sm31 balanced", result);
	CHECK(result.ready);
	CHECK(result.length == 4118);
	CHECK(result.hash == 13800001013802298335ull);
}

TEST_CASE("diesel-electric run: the ST44 with the main circuit of its own")
{
	auto const result{runCycle(definition::source(st44_file))};
	report("st44", result);
	CHECK(result.ready);
	CHECK(result.length == 4695);
	CHECK(result.hash == 1028033130438417650ull);
}
