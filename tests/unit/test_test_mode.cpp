#include "stdafx.h"
#include "doctest.h"

#include "simulation/simulationtestrules.h"
#include "utilities/Globals.h"

#include <array>
#include <exception>
#include <memory>
#include <new>
#include <stdexcept>
#include <string>
#include <vector>

// the test mode of the simulator (eu07 --test, eu07/maszyna#541): its exit codes, command line and end conditions

namespace {

using simulation::test_result;

simulation::test_command_line parse(std::vector<char const *> Arguments)
{
	Arguments.insert(Arguments.begin(), "eu07");
	return simulation::parse_test_command_line(Arguments);
}

// a frame of the default 0.03 s
simulation::test_frame frame(bool const Atrest, std::optional<double> const Reported = std::nullopt, std::string_view const Reason = {})
{
	return simulation::test_frame{0.03, Reported, Reason, Atrest};
}

// runs frames until the test ends or Seconds of simulation time go by
std::optional<simulation::test_verdict> run(simulation::test_progress &Progress, simulation::test_limits const &Limits, double const Seconds,
                                            simulation::test_frame const &Frame)
{
	while (Progress.time < Seconds)
	{
		if (auto verdict{simulation::evaluate_frame(Progress, Frame, Limits)})
			return verdict;
	}
	return std::nullopt;
}

} // namespace

TEST_CASE("test mode: the exit codes keep clear of the ones of a killed or aborted process")
{
	using enum simulation::test_result;
	std::array const results{pass, fail, signal_passed_at_danger, timeout, standstill, error,
	                         derailment, run_again};
	for (auto const result : results)
	{
		auto const code{static_cast<int>(result)};
		CAPTURE(code);
		CHECK(code != 1); // TerminateProcess, most programs' failure
		CHECK(code != 3); // abort() on Windows
		CHECK(code < 126); // shells, signals on Linux
		CHECK(simulation::to_string(result) != "unknown");
	}
	// the codes are public: scripts and CI read them
	CHECK(static_cast<int>(pass) == 0);
	CHECK(static_cast<int>(fail) == 10);
	CHECK(static_cast<int>(signal_passed_at_danger) == 11);
	CHECK(static_cast<int>(timeout) == 12);
	CHECK(static_cast<int>(standstill) == 13);
	CHECK(static_cast<int>(error) == 14);
	CHECK(static_cast<int>(derailment) == 15);
	CHECK(static_cast<int>(run_again) == 16);
	CHECK(simulation::to_string(derailment) == "derailment");
}

TEST_CASE("test mode: seconds on the command line are a number, not negative")
{
	CHECK(simulation::parse_seconds("240").value_or(-1.0) == doctest::Approx(240.0));
	CHECK(simulation::parse_seconds("0.5").value_or(-1.0) == doctest::Approx(0.5));
	CHECK(simulation::parse_seconds("0").value_or(-1.0) == doctest::Approx(0.0));
	CHECK_FALSE(simulation::parse_seconds("").has_value());
	CHECK_FALSE(simulation::parse_seconds("-1").has_value());
	CHECK_FALSE(simulation::parse_seconds("60s").has_value());
	CHECK_FALSE(simulation::parse_seconds("abc").has_value());
	CHECK_FALSE(simulation::parse_seconds("inf").has_value());
	CHECK_FALSE(simulation::parse_seconds("nan").has_value());
}

TEST_CASE("test mode: the command line")
{
	SUBCASE("without --test there is no test")
	{
		auto const commandline{parse({"-s", "td.scn", "-v", "ep07-424"})};
		CHECK_FALSE(commandline.enabled);
		CHECK(commandline.error.empty());
	}
	SUBCASE("--test and its limits, in any order")
	{
		auto const commandline{parse({"--test-wall-timeout", "900", "-s", "td.scn", "--test", "--test-timeout", "240"})};
		CHECK(commandline.enabled);
		CHECK(commandline.timeout.value_or(-1.0) == doctest::Approx(240.0));
		CHECK(commandline.wall_timeout.value_or(-1.0) == doctest::Approx(900.0));
		CHECK(commandline.error.empty());
	}
	SUBCASE("a limit not given stays unset")
	{
		auto const commandline{parse({"--test", "-s", "td.scn"})};
		CHECK_FALSE(commandline.timeout.has_value());
		CHECK_FALSE(commandline.wall_timeout.has_value());
	}
	SUBCASE("a limit which isn't a number is an error, not a limit turned off")
	{
		auto const commandline{parse({"--test", "-s", "td.scn", "--test-timeout", "4m"})};
		CHECK(commandline.enabled);
		CHECK_FALSE(commandline.timeout.has_value());
		CHECK(commandline.error == "--test-timeout needs a number of seconds");
	}
	SUBCASE("a limit without its value is an error")
	{
		auto const commandline{parse({"--test", "-s", "td.scn", "--test-wall-timeout"})};
		CHECK(commandline.error == "--test-wall-timeout needs a number of seconds");
	}
	SUBCASE("the first error is the one told")
	{
		auto const commandline{parse({"--test", "--test-timeout", "x", "--test-wall-timeout", "y"})};
		CHECK(commandline.error == "--test-timeout needs a number of seconds");
	}
	SUBCASE("values of other options aren't taken for options")
	{
		auto const commandline{parse({"-s", "--test", "-ini", "--test-timeout", "-v", "--test-wall-timeout", "-seed", "--test"})};
		CHECK_FALSE(commandline.enabled);
		CHECK(commandline.error.empty());
	}
	SUBCASE("-edit takes no option for its scenery, which is optional")
	{
		// a scenery after -edit or none: the option after it is read either way
		CHECK(parse({"-edit", "--test", "-s", "td.scn"}).enabled);
		CHECK(parse({"-edit", "td.scn", "--test"}).enabled);
		// -edit leaves -s alone, which takes --test for its scenery, as the simulator reads it
		CHECK_FALSE(parse({"-edit", "-s", "--test"}).enabled);
	}
}

TEST_CASE("test mode: --test-no-assets (eu07/maszyna#507)")
{
	SUBCASE("not given, the assets are loaded")
	{
		auto const commandline{parse({"--test", "-s", "td.scn"})};
		CHECK_FALSE(commandline.no_assets);
		CHECK(commandline.error.empty());
	}
	SUBCASE("given with --test, before or after it")
	{
		CHECK(parse({"--test", "-s", "td.scn", "--test-no-assets"}).no_assets);
		auto const before{parse({"--test-no-assets", "-s", "td.scn", "--test", "--test-timeout", "60"})};
		CHECK(before.enabled);
		CHECK(before.no_assets);
		CHECK(before.timeout.value_or(-1.0) == doctest::Approx(60.0));
		CHECK(before.error.empty());
	}
	SUBCASE("without --test it is an error: a game can't do without its assets")
	{
		auto const commandline{parse({"-s", "td.scn", "--test-no-assets"})};
		CHECK_FALSE(commandline.enabled);
		CHECK(commandline.error == "--test-no-assets needs --test");
	}
	SUBCASE("an error of a limit is told first")
	{
		CHECK(parse({"--test-no-assets", "--test-timeout", "x"}).error == "--test-timeout needs a number of seconds");
	}
	SUBCASE("the value of another option isn't taken for it")
	{
		auto const commandline{parse({"--test", "-s", "--test-no-assets"})};
		CHECK_FALSE(commandline.no_assets);
		CHECK(commandline.error.empty());
	}
}

TEST_CASE("test mode: --build-caches")
{
	SUBCASE("a run of the test mode with its scenario")
	{
		auto const commandline{parse({"-ini", "build.ini", "--build-caches", "td.scn"})};
		CHECK(commandline.enabled);
		CHECK(commandline.build_caches == "td.scn");
		CHECK(commandline.error.empty());
	}
	SUBCASE("without the scenario it is an error")
	{
		auto const commandline{parse({"--build-caches"})};
		CHECK(commandline.enabled);
		CHECK(commandline.build_caches.empty());
		CHECK(commandline.error == "--build-caches needs a scenario file");
	}
	SUBCASE("the caches hold the terrain, so not without the assets")
	{
		CHECK(parse({"--test-no-assets", "--build-caches", "td.scn"}).error == "--build-caches loads the assets, it can't go with --test-no-assets");
	}
	SUBCASE("its value isn't taken for an option, nor is it the value of another")
	{
		auto const scenario{parse({"--build-caches", "--test"})};
		CHECK(scenario.build_caches == "--test");
		CHECK(scenario.error.empty());
		CHECK(parse({"-s", "--build-caches", "--test"}).build_caches.empty());
	}
	SUBCASE("the binary terrain file found trusted, with --build-caches only")
	{
		auto const kept{parse({"--build-caches", "td.scn", "--keep-binary-terrain"})};
		CHECK(kept.keep_binary_terrain);
		CHECK(kept.error.empty());
		CHECK_FALSE(parse({"--build-caches", "td.scn"}).keep_binary_terrain);
		CHECK(parse({"--test", "--keep-binary-terrain"}).error == "--keep-binary-terrain needs --build-caches");
	}
	SUBCASE("the player's settings in place of those of the game folder, with --build-caches only")
	{
		auto const player{parse({"--build-caches", "td.scn", "--player-settings"})};
		CHECK(player.player_settings);
		CHECK(player.error.empty());
		CHECK_FALSE(parse({"--build-caches", "td.scn"}).player_settings);
		CHECK(parse({"--test", "--player-settings"}).error == "--player-settings needs --build-caches");
	}
	SUBCASE("the unchanged shared segments taken over, with --build-caches only; without it the caches are made whole")
	{
		auto const reused{parse({"--build-caches", "td.scn", "--reuse-segments"})};
		CHECK(reused.reuse_segments);
		CHECK(reused.error.empty());
		CHECK_FALSE(parse({"--build-caches", "td.scn"}).reuse_segments);
		CHECK(parse({"--test", "--reuse-segments"}).error == "--reuse-segments needs --build-caches");
	}
	SUBCASE("the pass writing the packages of the source only, with --build-caches only")
	{
		auto const pass{parse({"--build-caches", "td.scn", "--world-source-only"})};
		CHECK(pass.world_source_only);
		CHECK(pass.error.empty());
		CHECK_FALSE(parse({"--build-caches", "td.scn"}).world_source_only);
		CHECK(parse({"--test", "--world-source-only"}).error == "--world-source-only needs --build-caches");
	}
	SUBCASE("the pass writing the reach of the cells of the catenary on the planet only, with --build-caches only")
	{
		CHECK(parse({"--build-caches", "td.scn", "--world-reach-only"}).world_reach_only);
		CHECK_FALSE(parse({"--build-caches", "td.scn"}).world_reach_only);
		CHECK(parse({"--test", "--world-reach-only"}).error == "--world-reach-only needs --build-caches");
	}
}

TEST_CASE("test mode: the settings of --build-caches keep world.terrain as the settings files give it")
{
	auto const settings{std::make_unique<global_settings>()};
	settings->test.build_caches = true;
	for (bool const terrain : {false, true})
	{
		CAPTURE(terrain);
		settings->world_terrain = terrain;
		settings->world_binary = false;
		settings->world_source = true;
		settings->world_source_read = true;
		settings->test.no_assets = true;
		simulation::apply_cache_build_settings(*settings);
		CHECK(settings->world_terrain == terrain);
		// the caches are those of world.binary, recorded from the files with the assets
		CHECK(settings->world_binary);
		CHECK_FALSE(settings->world_source);
		CHECK_FALSE(settings->world_source_read);
		CHECK_FALSE(settings->test.no_assets);
	}
	// a run which doesn't build the caches keeps all of them
	settings->test.build_caches = false;
	settings->world_binary = false;
	simulation::apply_cache_build_settings(*settings);
	CHECK_FALSE(settings->world_binary);
}

TEST_CASE("test mode: --build-caches with world.terrain writes the packages of the source in a pass without it")
{
	// the tape of a load with world.terrain keeps the shapes off it, and a world.source load, which reads the packages, is made without
	// world.terrain: the packages split from that tape left out the runs with shapes, and those written were refused as out of date
	auto const settings{std::make_unique<global_settings>()};
	settings->test.build_caches = true;
	settings->world_terrain = true;
	simulation::apply_cache_build_settings(*settings);
	CHECK(settings->world_terrain);
	CHECK(simulation::source_pass_wanted(*settings));
	SUBCASE("the pass loads without world.terrain, and logs to files of its own")
	{
		settings->test.world_source_only = true;
		settings->MultipleLogs = false;
		simulation::apply_cache_build_settings(*settings);
		CHECK_FALSE(settings->world_terrain);
		CHECK(settings->MultipleLogs);
		CHECK_FALSE(simulation::source_pass_wanted(*settings));
	}
	SUBCASE("without world.terrain the run writes the packages itself")
	{
		settings->world_terrain = false;
		CHECK_FALSE(simulation::source_pass_wanted(*settings));
	}
	SUBCASE("a run which doesn't build the caches has no pass")
	{
		settings->test.build_caches = false;
		CHECK_FALSE(simulation::source_pass_wanted(*settings));
	}
	SUBCASE("the pass gets the command line of the run")
	{
		std::vector<std::string> const run{"--player-settings", "-ini", "C:/Games/MaSzyna/extra.ini", "--build-caches", "td.scn", "--reuse-segments"};
		auto const arguments{simulation::source_pass_arguments(run)};
		std::vector<std::string> const expected{"--player-settings", "-ini", "C:/Games/MaSzyna/extra.ini", "--build-caches", "td.scn", "--reuse-segments", "--world-source-only"};
		CHECK(arguments == expected);
		std::vector<char const *> argv{"eu07.exe"};
		for (auto const &argument : arguments)
			argv.push_back(argument.c_str());
		auto const commandline{simulation::parse_test_command_line(argv)};
		CHECK(commandline.build_caches == "td.scn");
		CHECK(commandline.world_source_only);
		CHECK(commandline.reuse_segments);
		CHECK(commandline.player_settings);
		CHECK(commandline.error.empty());
	}
}

TEST_CASE("test mode: --build-caches goes on to a pass for the reach of the cells of the catenary on the planet")
{
	auto const settings{std::make_unique<global_settings>()};
	settings->test.build_caches = true;
	settings->world_terrain = true;
	simulation::apply_cache_build_settings(*settings);
	CHECK(simulation::ReachPassWanted(*settings));
	CHECK_FALSE(settings->world_planet);
	SUBCASE("the pass reads the packages on the planet, records nothing, and starts no pass")
	{
		settings->test.world_reach_only = true;
		simulation::apply_cache_build_settings(*settings);
		CHECK(settings->world_planet);
		CHECK(settings->world_source);
		CHECK_FALSE(settings->world_binary);
		CHECK_FALSE(settings->world_terrain);
		CHECK(settings->MultipleLogs);
		CHECK_FALSE(simulation::ReachPassWanted(*settings));
		CHECK_FALSE(simulation::source_pass_wanted(*settings));
		CHECK_FALSE(simulation::RemovesFoundBinaryTerrain(*settings));
	}
	SUBCASE("the pass writing the packages leaves it to the run which started it")
	{
		settings->test.world_source_only = true;
		CHECK_FALSE(simulation::ReachPassWanted(*settings));
	}
	SUBCASE("a scenery in the coordinates of the planet doesn't stream, and a run which doesn't build the caches has no pass")
	{
		settings->world_planet_ecef = true;
		CHECK_FALSE(simulation::ReachPassWanted(*settings));
		settings->world_planet_ecef = false;
		settings->test.build_caches = false;
		CHECK_FALSE(simulation::ReachPassWanted(*settings));
	}
	SUBCASE("the pass gets the command line of the run")
	{
		std::vector<std::string> const run{"-ini", "extra.ini", "--build-caches", "td.scn"};
		std::vector<std::string> const expected{"-ini", "extra.ini", "--build-caches", "td.scn", "--world-reach-only"};
		CHECK(simulation::ReachPassArguments(run) == expected);
	}
}

TEST_CASE("test mode: the pass writing the packages of the source keeps no shapes on the planet only")
{
	// read from its text on the planet, the terrain of Lk2 held in the sections ran the pass out of memory, while the packages are
	// made of its tape and no binary terrain file is written there
	auto const settings{std::make_unique<global_settings>()};
	settings->test.build_caches = true;
	settings->test.world_source_only = true;
	CHECK(simulation::SourcePassLeavesShapesOut(*settings, true));
	SUBCASE("on the plane the pass may write the binary terrain file of the scenery, made of its shapes")
	{
		CHECK_FALSE(simulation::SourcePassLeavesShapesOut(*settings, false));
	}
	SUBCASE("the run with world.terrain, which makes the cache of the shapes of them")
	{
		settings->test.world_source_only = false;
		CHECK_FALSE(simulation::SourcePassLeavesShapesOut(*settings, true));
	}
	SUBCASE("a game start or a --test run")
	{
		settings->test.build_caches = false;
		settings->test.world_source_only = false;
		CHECK_FALSE(simulation::SourcePassLeavesShapesOut(*settings, true));
	}
}

TEST_CASE("test mode: the command line of --build-caches the editor starts after a save")
{
	std::vector<std::string> const settings{"C:/Games/MaSzyna/extra.ini", "C:/Users/a/AppData/Local/MaSzyna/cache/eu07_source_compile.ini"};
	SUBCASE("the player's settings, the settings files in their order, the scenario, and the player's binary terrain file trusted")
	{
		std::vector<std::string> const expected{"--player-settings", "-ini", settings[0], "-ini", settings[1], "--build-caches", "td.scn", "--reuse-segments", "--keep-binary-terrain"};
		CHECK(simulation::cache_build_arguments("td.scn", settings) == expected);
	}
	SUBCASE("with no settings files")
	{
		std::vector<std::string> const expected{"--player-settings", "--build-caches", "td.scn", "--reuse-segments", "--keep-binary-terrain"};
		CHECK(simulation::cache_build_arguments("td.scn", {}) == expected);
	}
	SUBCASE("what the parser of the game makes of it")
	{
		auto const arguments{simulation::cache_build_arguments("td.scn", settings)};
		std::vector<char const *> argv{"eu07.exe"};
		for (auto const &argument : arguments)
			argv.push_back(argument.c_str());
		auto const commandline{simulation::parse_test_command_line(argv)};
		CHECK(commandline.build_caches == "td.scn");
		CHECK(commandline.keep_binary_terrain);
		CHECK(commandline.reuse_segments);
		CHECK(commandline.player_settings);
		CHECK(commandline.error.empty());
		// the binary terrain file there is the player's own: it isn't removed before the load
		auto const run{std::make_unique<global_settings>()};
		run->test.build_caches = false == commandline.build_caches.empty();
		run->test.keep_binary_terrain = commandline.keep_binary_terrain;
		CHECK_FALSE(simulation::RemovesFoundBinaryTerrain(*run));
	}
}

TEST_CASE("test mode: --build-caches removes the binary terrain file it finds, unless it is trusted")
{
	auto const settings{std::make_unique<global_settings>()};
	settings->test.build_caches = true;
	CHECK(simulation::RemovesFoundBinaryTerrain(*settings));
	SUBCASE("trusted by --keep-binary-terrain")
	{
		settings->test.keep_binary_terrain = true;
		CHECK_FALSE(simulation::RemovesFoundBinaryTerrain(*settings));
	}
	SUBCASE("a game start or a --test run never removes it")
	{
		settings->test.build_caches = false;
		CHECK_FALSE(simulation::RemovesFoundBinaryTerrain(*settings));
	}
	SUBCASE("a load which writes no binary terrain file leaves the one there")
	{
		SUBCASE("file.binary.terrain no")
		{
			settings->file_binary_terrain = false;
		}
		SUBCASE("world.planet")
		{
			settings->world_planet = true;
		}
		SUBCASE("world.terrain, whose pass without it removes and writes the file")
		{
			settings->world_terrain = true;
			CHECK(simulation::source_pass_wanted(*settings));
		}
		CHECK_FALSE(simulation::RemovesFoundBinaryTerrain(*settings));
	}
	SUBCASE("the pass of world.terrain removes it, as it writes the file")
	{
		settings->world_terrain = true;
		settings->test.world_source_only = true;
		simulation::apply_cache_build_settings(*settings);
		CHECK(simulation::RemovesFoundBinaryTerrain(*settings));
	}
	SUBCASE("the release tool's two runs: the first one removes the file, the one after 16 keeps the file the first one wrote")
	{
		auto const first{parse({"--build-caches", "td.scn"})};
		settings->test.keep_binary_terrain = first.keep_binary_terrain;
		CHECK(simulation::RemovesFoundBinaryTerrain(*settings));
		auto const second{parse({"--build-caches", "td.scn", "--keep-binary-terrain"})};
		settings->test.keep_binary_terrain = second.keep_binary_terrain;
		CHECK_FALSE(simulation::RemovesFoundBinaryTerrain(*settings));
	}
}

TEST_CASE("test mode: what the editor does once a run of --build-caches it started ended")
{
	using enum simulation::CacheBuildNext;
	SUBCASE("the run wrote the binary terrain file: the same scenario once more, then no more")
	{
		CHECK(simulation::NextCacheBuild(test_result::run_again, false, false) == runAgain);
		// two runs in a row which wrote the file don't go on in a loop
		CHECK(simulation::NextCacheBuild(test_result::run_again, true, false) == done);
		CHECK(simulation::NextCacheBuild(test_result::run_again, true, true) == runPending);
	}
	SUBCASE("a save made while it ran waits for the run again of the scenario before it")
	{
		CHECK(simulation::NextCacheBuild(test_result::run_again, false, true) == runAgain);
		CHECK(simulation::NextCacheBuild(test_result::pass, false, true) == runPending);
		CHECK(simulation::NextCacheBuild(test_result::error, true, true) == runPending);
	}
	SUBCASE("a pass or an error with nothing waiting ends it")
	{
		CHECK(simulation::NextCacheBuild(test_result::pass, false, false) == done);
		CHECK(simulation::NextCacheBuild(test_result::error, false, false) == done);
	}
}

TEST_CASE("test mode: the verdict of --build-caches")
{
	std::vector<std::string> const written{"scenery/td.logic.eu07", "scenery/source/td/drogi.eu07"};
	std::vector<std::string> const none;
	SUBCASE("what it wrote, when nothing failed")
	{
		auto const verdict{simulation::cache_build_verdict(written, none)};
		CHECK(verdict.result == test_result::pass);
		CHECK(verdict.reason == "caches built: scenery/td.logic.eu07, scenery/source/td/drogi.eu07");
	}
	SUBCASE("a failure is an error, whatever was written")
	{
		std::vector<std::string> const failures{"a couldn't be written: disk full", "b couldn't be written: denied"};
		auto const verdict{simulation::cache_build_verdict(written, failures)};
		CHECK(verdict.result == test_result::error);
		CHECK(verdict.reason == "the caches weren't built: a couldn't be written: disk full; b couldn't be written: denied");
	}
	SUBCASE("nothing written is an error")
	{
		auto const verdict{simulation::cache_build_verdict(none, none)};
		CHECK(verdict.result == test_result::error);
		CHECK(verdict.reason == "no cache was written");
	}
	SUBCASE("the binary terrain file the caches stand for, which the package carries with them")
	{
		auto const verdict{simulation::cache_build_verdict(written, none, "scenery/td.unbounded.sbt")};
		CHECK(verdict.result == test_result::pass);
		CHECK(verdict.reason == "caches built: scenery/td.logic.eu07, scenery/source/td/drogi.eu07; for a load with the binary terrain file scenery/td.unbounded.sbt, kept");
	}
	SUBCASE("the binary terrain file written by the run: another run builds the caches")
	{
		auto const verdict{simulation::cache_build_verdict(none, none, "scenery/td.unbounded.sbt", true)};
		CHECK(verdict.result == test_result::run_again);
		CHECK(static_cast<int>(verdict.result) == 16);
		CHECK(simulation::to_string(verdict.result) == "run again");
		CHECK(verdict.reason == "binary terrain file written: scenery/td.unbounded.sbt; the caches stand for a load with it, run --build-caches again with --keep-binary-terrain to build them");
		std::vector<std::string> const failures{"a couldn't be written: disk full"};
		CHECK(simulation::cache_build_verdict(none, failures, "scenery/td.unbounded.sbt", true).result == test_result::error);
	}
}

TEST_CASE("test mode: test.noassets counts in the test mode only")
{
	global_settings::test_settings settings;
	SUBCASE("off by default, in the test mode too")
	{
		CHECK_FALSE(settings.skip_assets());
		settings.enabled = true;
		CHECK_FALSE(settings.skip_assets());
	}
	SUBCASE("set in eu07.ini of a game started without --test, it changes nothing")
	{
		settings.no_assets = true;
		CHECK_FALSE(settings.skip_assets());
	}
	SUBCASE("set for a test run, the assets are left out")
	{
		settings.enabled = true;
		settings.no_assets = true;
		CHECK(settings.skip_assets());
	}
}

TEST_CASE("test mode: the road vehicles are left out without the assets, unless test.roadtraffic")
{
	global_settings::test_settings settings;
	SUBCASE("a game started without --test has them")
	{
		settings.no_assets = true;
		CHECK_FALSE(settings.skip_road_traffic());
	}
	SUBCASE("a test run with the assets has them")
	{
		settings.enabled = true;
		CHECK_FALSE(settings.skip_road_traffic());
	}
	SUBCASE("a test run without the assets leaves them out")
	{
		settings.enabled = true;
		settings.no_assets = true;
		CHECK(settings.skip_road_traffic());
		SUBCASE("test.roadtraffic yes keeps them")
		{
			settings.road_traffic = true;
			CHECK_FALSE(settings.skip_road_traffic());
		}
	}
}

TEST_CASE("test mode: the length of a frame (test.step)")
{
	SUBCASE("not set, the default")
	{
		CHECK(simulation::test_frame_step(0.0) == doctest::Approx(simulation::default_test_frame_step));
		CHECK(simulation::test_frame_step(-1.0) == doctest::Approx(simulation::default_test_frame_step));
	}
	SUBCASE("set, as set")
	{
		CHECK(simulation::test_frame_step(0.05) == doctest::Approx(0.05));
		CHECK(simulation::test_frame_step(0.1) == doctest::Approx(0.1));
	}
	SUBCASE("kept between a physics step and the most physics steps of a frame")
	{
		CHECK(simulation::test_frame_step(0.001) == doctest::Approx(0.01));
		CHECK(simulation::test_frame_step(1.0) == doctest::Approx(simulation::longest_test_frame_step));
	}
}

TEST_CASE("test mode: the real time limit")
{
	SUBCASE("given, it is the limit, 0 turns it off")
	{
		CHECK(simulation::wall_clock_limit(120.0, 3600.0) == doctest::Approx(120.0));
		CHECK(simulation::wall_clock_limit(0.0, 3600.0) == doctest::Approx(0.0));
	}
	SUBCASE("not given, it is the simulation time limit and time for the loading")
	{
		CHECK(simulation::wall_clock_limit(std::nullopt, 240.0) == doctest::Approx(240.0 + simulation::wall_timeout_loading_allowance));
		CHECK(simulation::wall_clock_limit(std::nullopt, 3600.0) == doctest::Approx(3600.0 + simulation::wall_timeout_loading_allowance));
	}
	SUBCASE("no simulation time limit, no real time limit unless given")
	{
		CHECK(simulation::wall_clock_limit(std::nullopt, 0.0) == doctest::Approx(0.0));
		CHECK(simulation::wall_clock_limit(300.0, 0.0) == doctest::Approx(300.0));
	}
}

TEST_CASE("test mode: the end conditions")
{
	simulation::test_limits limits;
	simulation::test_progress progress;

	SUBCASE("nothing happens, nothing ends")
	{
		CHECK_FALSE(simulation::evaluate_frame(progress, frame(false), limits).has_value());
		CHECK(progress.time == doctest::Approx(0.03));
		CHECK(progress.resttime == doctest::Approx(0.0));
	}
	SUBCASE("a cell nobody wrote to says nothing")
	{
		CHECK_FALSE(simulation::evaluate_frame(progress, frame(false, -1.0), limits).has_value());
		CHECK_FALSE(simulation::evaluate_frame(progress, frame(false, 2.0), limits).has_value());
		CHECK_FALSE(progress.passrequested);
	}
	SUBCASE("0 fails at once, with the text of the cell")
	{
		auto const verdict{simulation::evaluate_frame(progress, frame(false, 0.0, "wrong_track"), limits)};
		REQUIRE(verdict.has_value());
		CHECK(verdict->result == test_result::fail);
		CHECK(verdict->reason == "__test.result set to 0 (wrong_track)");
	}
	SUBCASE("1 passes once the tested trains have stood for a second")
	{
		CHECK_FALSE(simulation::evaluate_frame(progress, frame(false, 1.0), limits).has_value());
		CHECK(progress.passrequested);
		// still moving: the pass waits
		CHECK_FALSE(run(progress, limits, 30.0, frame(false, 1.0)).has_value());
		auto const stoppedat{progress.time};
		auto const verdict{run(progress, limits, 60.0, frame(true, 1.0))};
		REQUIRE(verdict.has_value());
		CHECK(verdict->result == test_result::pass);
		CHECK(progress.time - stoppedat == doctest::Approx(simulation::pass_settle_time).epsilon(0.05));
	}
	SUBCASE("the pass stays requested when the cell changes back")
	{
		CHECK_FALSE(simulation::evaluate_frame(progress, frame(false, 1.0), limits).has_value());
		auto const verdict{run(progress, limits, 60.0, frame(true, -1.0))};
		REQUIRE(verdict.has_value());
		CHECK(verdict->result == test_result::pass);
	}
	SUBCASE("1 with test.no_movement_before_pass no passes at once")
	{
		limits.no_movement_before_pass = false;
		auto const verdict{simulation::evaluate_frame(progress, frame(false, 1.0, "reached_the_stop"), limits)};
		REQUIRE(verdict.has_value());
		CHECK(verdict->result == test_result::pass);
		CHECK(verdict->reason == "__test.result set to 1 (reached_the_stop)");
	}
	SUBCASE("standing still without a result ends after test.standstill")
	{
		limits.standstill = 120.0;
		auto const verdict{run(progress, limits, 1000.0, frame(true))};
		REQUIRE(verdict.has_value());
		CHECK(verdict->result == test_result::standstill);
		CHECK(progress.time == doctest::Approx(120.0).epsilon(0.001));
	}
	SUBCASE("a move starts the standstill over")
	{
		limits.standstill = 120.0;
		CHECK_FALSE(run(progress, limits, 100.0, frame(true)).has_value());
		CHECK_FALSE(simulation::evaluate_frame(progress, frame(false), limits).has_value());
		CHECK(progress.resttime == doctest::Approx(0.0));
		CHECK_FALSE(run(progress, limits, 200.0, frame(true)).has_value());
	}
	SUBCASE("test.pass_on_standstill makes the standstill a pass")
	{
		limits.standstill = 10.0;
		limits.pass_on_standstill = true;
		auto const verdict{run(progress, limits, 1000.0, frame(true))};
		REQUIRE(verdict.has_value());
		CHECK(verdict->result == test_result::pass);
	}
	SUBCASE("test.standstill 0 never ends the test")
	{
		limits.standstill = 0.0;
		limits.timeout = 0.0;
		CHECK_FALSE(run(progress, limits, 5000.0, frame(true)).has_value());
	}
	SUBCASE("no result by test.timeout")
	{
		limits.timeout = 240.0;
		auto const verdict{run(progress, limits, 1000.0, frame(false))};
		REQUIRE(verdict.has_value());
		CHECK(verdict->result == test_result::timeout);
		CHECK(verdict->reason == "no result after 240 s");
		CHECK(progress.time == doctest::Approx(240.0).epsilon(0.001));
	}
	SUBCASE("a result in the last frame wins over the timeout")
	{
		limits.timeout = 0.03;
		auto const verdict{simulation::evaluate_frame(progress, frame(false, 0.0), limits)};
		REQUIRE(verdict.has_value());
		CHECK(verdict->result == test_result::fail);
	}
}

TEST_CASE("test mode: what ended a run the simulator didn't end")
{
	SUBCASE("an exception says what it was")
	{
		CHECK(simulation::describe_exception(std::make_exception_ptr(std::runtime_error("no scenery"))) == "critical error: no scenery");
		// e.g. std::stof on a token of a scenery which isn't a number
		CHECK(simulation::describe_exception(std::make_exception_ptr(std::invalid_argument("stof"))) == "critical error: stof");
		CHECK(simulation::describe_exception(std::make_exception_ptr(std::bad_alloc())).starts_with("critical error: "));
	}
	SUBCASE("something thrown which isn't a std::exception")
	{
		CHECK(simulation::describe_exception(std::make_exception_ptr(42)) == "critical error: an exception of unknown type");
	}
	SUBCASE("terminated without an exception")
	{
		CHECK(simulation::describe_exception(nullptr) == "the simulator was terminated");
	}
}

TEST_CASE("test mode: a derailment")
{
	simulation::test_limits limits;
	simulation::test_progress progress;
	auto const first{"autotest_x derailed (buckle) on track tdo_n222 at 46 km/h"};
	auto const second{"autotest_x_w1 derailed (pulled_off) on track tdo_n222 at 31 km/h"};

	SUBCASE("off by default: a tested train derailing doesn't end the test, the verdict tells it")
	{
		CHECK_FALSE(limits.fail_on_derailment);
		CHECK_FALSE(simulation::evaluate_derailment(progress, true, first, limits).has_value());
		CHECK(progress.derailments == 1);
		auto const verdict{run(progress, limits, 4000.0, frame(false))};
		REQUIRE(verdict.has_value());
		CHECK(verdict->result == test_result::timeout);
		CHECK(simulation::verdict_reason(*verdict, progress) == "no result after 3600 s [derailed: autotest_x derailed (buckle) on track tdo_n222 at 46 km/h]");
	}
	SUBCASE("the verdict counts the ones after the first")
	{
		simulation::evaluate_derailment(progress, true, first, limits);
		simulation::evaluate_derailment(progress, true, second, limits);
		simulation::evaluate_derailment(progress, true, second, limits);
		CHECK(simulation::verdict_reason({test_result::pass, "__test.result set to 1 and the tested trains stopped"}, progress) ==
		      "__test.result set to 1 and the tested trains stopped [derailed: autotest_x derailed (buckle) on track tdo_n222 at 46 km/h, and 2 more]");
	}
	SUBCASE("test.fail_on_derailment ends the test at once, with the derailment as the reason")
	{
		limits.fail_on_derailment = true;
		auto const verdict{simulation::evaluate_derailment(progress, true, first, limits)};
		REQUIRE(verdict.has_value());
		CHECK(verdict->result == test_result::derailment);
		CHECK(verdict->reason == first);
		CHECK(simulation::verdict_reason(*verdict, progress) == first);
	}
	SUBCASE("another train doesn't count, either way")
	{
		CHECK_FALSE(simulation::evaluate_derailment(progress, false, first, limits).has_value());
		limits.fail_on_derailment = true;
		CHECK_FALSE(simulation::evaluate_derailment(progress, false, first, limits).has_value());
		CHECK(progress.derailments == 0);
		CHECK(simulation::verdict_reason({test_result::timeout, "no result after 60 s"}, progress) == "no result after 60 s");
	}
	SUBCASE("a verdict without a derailment keeps its reason")
	{
		CHECK(simulation::verdict_reason({test_result::fail, "__test.result set to 0"}, progress) == "__test.result set to 0");
	}
}
