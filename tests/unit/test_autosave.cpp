#include "stdafx.h"
#include "doctest.h"

#include "scratch.h"
#include "simulation/simulationautosave.h"
#include "simulation/simulationsnapshotwriter.h"
#include "utilities/Globals.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <filesystem>
#include <numeric>
#include <string>
#include <thread>
#include <vector>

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
	auto const place = [&folder] {
		auto const file{snapshot::autosave_file(folder.root().generic_string())};
		// claimed till it's written
		CHECK(std::filesystem::exists(file + ".tmp"));
		snapshot::give_up_claim(file);
		return file;
	};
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
	// one which can't be claimed is given for the writing to tell why
	CHECK(snapshot::autosave_file(folder.path("missing")) == folder.path("missing") + "/autosave_1.snapshot");
}

TEST_CASE("autosave: one another game writes at the moment is passed over")
{
	test::scratch_folder const folder{"autosave_claimed"};
	auto const place = [&folder] { return snapshot::autosave_file(folder.root().generic_string()); };
	auto const first{place()};
	auto const second{place()};
	auto const third{place()};
	CHECK(first == folder.path("autosave_1.snapshot"));
	CHECK(second == folder.path("autosave_2.snapshot"));
	CHECK(third == folder.path("autosave_3.snapshot"));
	CHECK(place().empty());
	snapshot::give_up_claim(second);
	CHECK(place() == second);
	// the claim of a game which was cut off
	std::filesystem::last_write_time(third + ".tmp", std::filesystem::file_time_type::clock::now() - snapshot::leftover_age - std::chrono::minutes{1});
	CHECK(place() == third);
	CHECK(place().empty());
}

TEST_CASE("autosave: games saving at the same time leave whole files")
{
	test::scratch_folder const folder{"autosave_together"};
	constexpr auto games{4};
	constexpr auto rounds{15};
	std::array<int, games> saved{};
	{
		std::vector<std::thread> threads;
		for (auto game{0}; game < games; ++game)
		{
			threads.emplace_back([&folder, &saved, game] {
				for (auto round{0}; round < rounds; ++round)
				{
					auto const file{snapshot::autosave_file(folder.root().generic_string())};
					if (file.empty())
						continue;
					// a size of its own for each game, so that two mixed in one file would show
					auto const cells{200 * (game + 1)};
					snapshot::document document;
					document.add("snapshot", "5").set("timer", game).set("entries", cells + 1);
					for (auto cell{0}; cell < cells; ++cell)
						document.add("memcell", "cell" + std::to_string(cell)).set("value1", game);
					if (snapshot::write_file(file, document).empty())
						++saved[game];
				}
			});
		}
		for (auto &thread : threads)
			thread.join();
	}
	CHECK(std::accumulate(saved.begin(), saved.end(), 0) > 0);
	for (auto const *name : {"autosave_1.snapshot", "autosave_2.snapshot", "autosave_3.snapshot"})
	{
		CAPTURE(name);
		if (false == std::filesystem::exists(folder.path(name)))
			continue;
		auto const document{snapshot::load(folder.path(name))};
		CHECK(document.problems.empty());
		REQUIRE(document.header() != nullptr);
		auto const game{document.header()->value("timer", -1)};
		CHECK(std::ranges::all_of(document.of("memcell"), [game](snapshot::record const *Cell) { return Cell->value("value1", -1) == game; }));
	}
	for (auto const &entry : std::filesystem::directory_iterator{folder.root()})
		CHECK(entry.path().extension() == ".snapshot");
}

TEST_CASE("autosave: only in a run of a player")
{
	global_settings settings;
	snapshot::command_line requests;
	CHECK(settings.autosave_minutes == 5);
	CHECK(snapshot::saves_itself(settings, requests));
	// a saved game loaded from the command line is played as any other
	requests.load = "a.snapshot";
	CHECK(snapshot::saves_itself(settings, requests));
	requests.saves.emplace_back(10.0, "b.snapshot");
	CHECK_FALSE(snapshot::saves_itself(settings, requests));
	requests.saves.clear();
	settings.test.enabled = true;
	CHECK_FALSE(snapshot::saves_itself(settings, requests));
	settings.test.enabled = false;
	settings.test.build_caches = true;
	CHECK_FALSE(snapshot::saves_itself(settings, requests));
	settings.test.build_caches = false;
	settings.editor_session = true;
	CHECK_FALSE(snapshot::saves_itself(settings, requests));
	settings.editor_session = false;
	settings.autosave_minutes = 0;
	CHECK_FALSE(snapshot::saves_itself(settings, requests));
}

TEST_CASE("autosave: the one the player asked for goes first, and none while another is written")
{
	using enum snapshot::save_kind;
	CHECK(snapshot::next_save(false, false, false) == none);
	CHECK(snapshot::next_save(false, true, false) == by_player);
	CHECK(snapshot::next_save(false, false, true) == by_itself);
	CHECK(snapshot::next_save(false, true, true) == by_player);
	CHECK(snapshot::next_save(true, false, true) == none);
	CHECK(snapshot::next_save(true, true, false) == none);
	CHECK(snapshot::next_save(true, true, true) == none);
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
