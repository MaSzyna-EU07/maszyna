#include "stdafx.h"
#include "doctest.h"

#include "scratch.h"
#include "simulation/simulationautosave.h"

#include <chrono>
#include <filesystem>
#include <string>

// the games saved by themselves (simulation/simulationautosave.cpp)

namespace {

namespace snapshot = simulation::snapshot;

// how many times the game is saved in so many half seconds of play
int saves(snapshot::autosave_clock &Clock, int const Frames, int const Minutes, bool const Allowed = true)
{
	auto count{0};
	for (auto frame{0}; frame < Frames; ++frame)
	{
		if (Clock.pass(0.5, Minutes, Allowed))
			++count;
	}
	return count;
}

constexpr int minute{120}; // half seconds

} // namespace

TEST_CASE("autosave: each five minutes of play")
{
	snapshot::autosave_clock clock;
	CHECK(saves(clock, 5 * minute - 1, 5) == 0);
	CHECK(saves(clock, 1, 5) == 1);
	CHECK(saves(clock, 5 * minute - 1, 5) == 0);
	CHECK(saves(clock, 1, 5) == 1);
	CHECK(saves(clock, 15 * minute, 5) == 3);
	CHECK(clock.played() == doctest::Approx(25.0 * 60.0));
}

TEST_CASE("autosave: the pause and a frame which hung aren't time played")
{
	snapshot::autosave_clock clock;
	CHECK(saves(clock, 4 * minute, 5) == 0);
	// the pause gives no time
	for (auto frame{0}; frame < 10 * minute; ++frame)
		CHECK_FALSE(clock.pass(0.0, 5, true));
	CHECK_FALSE(clock.pass(3600.0, 5, true));
	CHECK_FALSE(clock.pass(-3600.0, 5, true));
	CHECK(clock.played() == doctest::Approx(4.0 * 60.0 + 1.0));
	CHECK(saves(clock, minute, 5) == 1);
}

TEST_CASE("autosave: off with 0, and counted anew once it's on")
{
	snapshot::autosave_clock clock;
	CHECK(saves(clock, 30 * minute, 0) == 0);
	CHECK(saves(clock, 5 * minute - 1, 5) == 0);
	CHECK(saves(clock, 1, 5) == 1);
}

TEST_CASE("autosave: one which has to wait comes once, as soon as it may")
{
	snapshot::autosave_clock clock;
	CHECK(saves(clock, 20 * minute, 5, false) == 0);
	CHECK(saves(clock, 1, 5) == 1);
	CHECK(saves(clock, 5 * minute - 1, 5) == 0);
	CHECK(saves(clock, 1, 5) == 1);
}

TEST_CASE("autosave: a free file first, then the oldest of the three")
{
	test::scratch_folder const folder{"autosave"};
	auto const place = [&folder] { return snapshot::autosave_file(folder.root().generic_string()); };
	auto const write = [&folder](std::string const &Name, int const Minutesago) {
		auto const file{folder.write(Name, "snapshot 5")};
		std::filesystem::last_write_time(file, std::filesystem::file_time_type::clock::now() - std::chrono::minutes{Minutesago});
	};
	CHECK(place() == folder.path("autosave_1.snapshot"));
	write("autosave_1.snapshot", 15);
	CHECK(place() == folder.path("autosave_2.snapshot"));
	write("autosave_2.snapshot", 10);
	// older than any of them, but the player's own
	write("td_2026-12-26_10-42-00.snapshot", 500);
	CHECK(place() == folder.path("autosave_3.snapshot"));
	write("autosave_3.snapshot", 5);
	CHECK(place() == folder.path("autosave_1.snapshot"));
	write("autosave_1.snapshot", 0);
	CHECK(place() == folder.path("autosave_2.snapshot"));
	write("autosave_2.snapshot", 0);
	CHECK(place() == folder.path("autosave_3.snapshot"));
	// one the player deleted or gave a name of its own
	std::filesystem::rename(folder.path("autosave_1.snapshot"), folder.path("mine.snapshot"));
	CHECK(place() == folder.path("autosave_1.snapshot"));
	CHECK(snapshot::autosave_file(folder.path("missing")) == folder.path("missing") + "/autosave_1.snapshot");
}

TEST_CASE("autosave: its files are told by their names")
{
	CHECK(snapshot::is_autosave("autosave_1.snapshot"));
	CHECK(snapshot::is_autosave("snapshots/autosave_3.snapshot"));
	CHECK(snapshot::is_autosave("C:\\games\\autosave_2.snapshot"));
	CHECK_FALSE(snapshot::is_autosave("autosave_4.snapshot"));
	CHECK_FALSE(snapshot::is_autosave("snapshots/autosave_1.snapshot.tmp"));
	CHECK_FALSE(snapshot::is_autosave("snapshots/autosave_2026-12-26_10-42-00.snapshot"));
	CHECK_FALSE(snapshot::is_autosave("autosave_1.snapshot/td.snapshot"));
	CHECK_FALSE(snapshot::is_autosave(""));
}
