/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the load of the processor and the disk the train of the loading screen shows (utilities/machineload.h)

#include "stdafx.h"
#include "doctest.h"
#include "utilities/machineload.h"

#include <chrono>
#include <optional>

using namespace std::chrono_literals;

TEST_CASE("the load is that of the time between two samples")
{
	MachineLoad load;
	MachineLoad::Clock::time_point const start{1h};
	load.Take(start, MachineLoad::ProcessorTime{100, 1000}, 5'000'000);
	CHECK(load.Processor() == doctest::Approx(0.f));
	CHECK(load.DiskHistory().empty());

	load.Take(start + 500ms, MachineLoad::ProcessorTime{175, 1100}, 105'000'000);
	CHECK(load.Processor() == doctest::Approx(0.75f));
	REQUIRE(load.DiskHistory().size() == 1);
	CHECK(load.DiskHistory().back() == doctest::Approx(200.f));
}

TEST_CASE("counters which stand still or go back give no load")
{
	MachineLoad load;
	MachineLoad::Clock::time_point const start{1h};
	load.Take(start, MachineLoad::ProcessorTime{100, 1000}, 5'000'000);
	load.Take(start + 1s, MachineLoad::ProcessorTime{100, 1000}, 4'000'000);
	CHECK(load.Processor() == doctest::Approx(0.f));
	CHECK(load.DiskHistory().empty());
	load.Take(start + 2s, MachineLoad::ProcessorTime{90, 1100}, 4'000'000);
	CHECK(load.Processor() == doctest::Approx(0.f));
}

TEST_CASE("a system which tells nothing gives no load")
{
	MachineLoad load;
	MachineLoad::Clock::time_point const start{1h};
	load.Take(start, std::nullopt, std::nullopt);
	load.Take(start + 1s, std::nullopt, std::nullopt);
	CHECK(load.Processor() == doctest::Approx(0.f));
	CHECK(load.DiskHistory().empty());
}

TEST_CASE("only the last samples of the disk are kept")
{
	MachineLoad load;
	MachineLoad::Clock::time_point const start{1h};
	for (std::size_t sample{0}; sample < MachineLoad::historySize + 10; ++sample)
		load.Take(start + sample * 1s, std::nullopt, sample * sample * 1'000'000);
	REQUIRE(load.DiskHistory().size() == MachineLoad::historySize);
	CHECK(load.DiskHistory().back() == doctest::Approx(2.f * static_cast<float>(MachineLoad::historySize + 9) - 1.f));
}

TEST_CASE("the time of the processors is read out of /proc/stat")
{
	auto const time{ProcessorTimeOfProcStat("cpu  10 1 9 70 10 0 0 0 5 0\ncpu0 10 1 9 70 10 0 0 0 5 0\n")};
	REQUIRE(time.has_value());
	CHECK(time->busy == 20);
	CHECK(time->total == 100);
	CHECK_FALSE(ProcessorTimeOfProcStat("").has_value());
	CHECK_FALSE(ProcessorTimeOfProcStat("intr 1 2 3").has_value());
}
