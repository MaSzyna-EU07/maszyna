/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <exception>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

struct global_settings;

// the rules of the test mode (eu07 --test, eu07/maszyna#541) which need nothing of the running simulation: the exit
// codes, the command line, the end conditions and the real time limit. kept apart so the unit tests can check them
namespace simulation {

// exit codes of a test run; public, scripts and CI read them. none of them is a code a process commonly ends with
// when it goes wrong on its own: 1 (killed with TerminateProcess, or a plain failure of most programs), 3 (abort()
// on Windows), 126-127 (a shell that can't run the program) or 128 + a signal number (killed, on Linux)
enum class test_result : int {
	pass = 0, // __test.result set to 1, then the tested trains came to rest (or test.pass_on_standstill)
	fail = 10, // __test.result set to 0
	signal_passed_at_danger = 11, // a train went past a stop signal (SetVelocity 0 0), unless test.fail_if_stop_overran no
	timeout = 12, // test.timeout seconds of simulation time, or test.wall_timeout seconds of real time went by
	standstill = 13, // the tested trains stood still for test.standstill seconds without a result
	error = 14, // the run could not start (a bad command line, the scenery failed to load) or the simulator threw
	derailment = 15, // a vehicle of the tested trains derailed, with test.fail_on_derailment
	run_again = 16, // --build-caches wrote the binary terrain file (.sbt) of the scenario, the caches are built by another run with it
};

std::string_view to_string(test_result Result);

// how a test ended, and why
struct test_verdict {
	test_result result{test_result::error};
	std::string reason;
};

// the test mode options of the command line
struct test_command_line {
	bool enabled{false}; // --test
	std::optional<double> timeout; // --test-timeout <seconds of simulation time>
	std::optional<double> wall_timeout; // --test-wall-timeout <seconds of real time>
	bool no_assets{false}; // --test-no-assets: no models, textures nor sounds (eu07/maszyna#507); with --test only
	// --build-caches <scenario>: a run of the test mode which loads the scenario only to write the caches of the world format
	// (docs/world-format-eu07.md, section 10), for the release packages, and ends with what became of them
	std::string build_caches;
	// --keep-binary-terrain, with --build-caches: the binary terrain file the run finds is trusted, and the caches are built for a load
	// with it. without it the run removes that file before the load and writes its own. given to the run after one which wrote the file
	// (exit code 16), and by the editor when it compiles a scenery after a save (docs/world-format-eu07.md, section 10, E2): that file
	// is the player's own, written by their game
	bool keep_binary_terrain{false};
	// --reuse-segments, with --build-caches: the shared segments of the logic cache written before which are as they were are taken
	// over rather than made again (docs/world-format-eu07.md, section 10, E2). the editor asks for it when it compiles a scenery after
	// a save; without it the caches are made whole, as for the release packages
	bool reuse_segments{false};
	// --player-settings, with --build-caches: the player's eu07.ini is read in place of that of the game folder, as a start outside the
	// test mode reads it, so that the editor's compiler loads with the settings the next game load has (they are in the hash of the caches)
	bool player_settings{false};
	// --world-source-only, with --build-caches: the pass of a run with world.terrain which writes the packages of the source only, from a
	// load without world.terrain as a world.source load reads them (source_pass_arguments()); the run starts it itself
	bool world_source_only{false};
	// --world-reach-only, with --build-caches: the pass which loads the packages just written onto the planet and writes the reach of the
	// cells of the catenary there only (world/tractionreach.h, ReachPassArguments()); the run starts it itself
	bool world_reach_only{false};
	std::string error; // what's wrong with them; empty if nothing
};

// seconds given on the command line: a number, not negative. nothing for anything else
std::optional<double> parse_seconds(std::string_view Text);

// picks the test mode options out of a command line (the first argument is the program). the values of the other
// options are skipped, so a scenery named like an option isn't taken for one; options it doesn't know are left alone
test_command_line parse_test_command_line(std::span<char const *const> Arguments);

// what ended a test run that the simulator didn't end itself: the exception caught (or being handled when the
// program was terminated), or nothing
std::string describe_exception(std::exception_ptr const &Exception);

// time allowed for loading the scenery, on top of the simulation time, when the real time limit isn't given [s]
inline constexpr double wall_timeout_loading_allowance{600.0};

// the real time limit of a test run [s], 0 = none: the one given, else the simulation time limit plus time for the
// loading, so a simulation that runs at least as fast as real time is never cut short. no simulation time limit
// (test.timeout 0) means none in real time either, unless given
double wall_clock_limit(std::optional<double> Given, double Simulationtimeout);

// the simulation time of a frame of a test run [s]: 3 physics steps of 10 ms
inline constexpr double default_test_frame_step{0.03};
// the longest frame a test run may have [s]: the simulation makes up to 20 physics steps of 10 ms in a frame
inline constexpr double longest_test_frame_step{0.2};

// the simulation time of a frame of a test run [s] for test.step Configured: the default for 0 (or less), else Configured
// kept between one physics step (10 ms) and longest_test_frame_step
double test_frame_step(double Configured);

// the limits and switches the end conditions go by
struct test_limits {
	double timeout{3600.0}; // [s] of simulation time; 0 = never
	double standstill{300.0}; // [s] of the tested trains standing without a result; 0 = never
	bool pass_on_standstill{false};
	bool no_movement_before_pass{true};
	bool fail_on_derailment{false};
};

// what a frame of the simulation brought
struct test_frame {
	double deltatime{0.0}; // [s] of simulation time
	std::optional<double> reported; // value of the result cell, if there is one
	std::string_view reason; // text of the result cell
	bool atrest{false}; // every vehicle of the tested trains stands (test.vehicle; every vehicle without it)
};

// the state of a test between frames
struct test_progress {
	double time{0.0}; // simulation time since the start [s]
	double resttime{0.0}; // how long the tested trains have been standing [s]
	bool passrequested{false}; // __test.result was set to 1, the pass waits for the tested trains to stop
	int derailments{0}; // of the vehicles of the tested trains, the test going on
	std::string firstderailment; // the first of them, as derailment::describe() tells it
};

// how long the tested trains have to stand before a requested pass is granted [s]
inline constexpr double pass_settle_time{1.0};

// checks the end conditions after a frame and moves the progress on. returns the verdict once the test is over
std::optional<test_verdict> evaluate_frame(test_progress &Progress, test_frame const &Frame, test_limits const &Limits);

// a vehicle derailed, as Description tells it ("<vehicle> derailed (<cause>) on track <track> at <speed> km/h"). one of
// the tested trains (Tested) ends the test with test.fail_on_derailment; without it the test goes on, and the
// derailment is kept for the verdict. another train doesn't count
std::optional<test_verdict> evaluate_derailment(test_progress &Progress, bool Tested, std::string_view Description, test_limits const &Limits);

// the reason the verdict line gives: that of the verdict, and when the test went on after a tested train derailed
// " [derailed: <the first>]" (", and N more" inside the brackets for more of them) at its end
std::string verdict_reason(test_verdict const &Verdict, test_progress const &Progress);

// how a run of --build-caches ended: a pass with the files and folders it wrote, and the binary terrain file of the scenery they stand
// for (Binaryterrain, empty if none), which the package carries with them; an error with what failed, or with nothing written; run
// again when the run wrote the binary terrain file (Terrainwritten), which leaves the caches to another run, as those recorded
// without it would be out of date with it there. the binary terrain file stays either way
test_verdict cache_build_verdict(std::span<std::string const> Written, std::span<std::string const> Failures, std::string_view Binaryterrain = {}, bool Terrainwritten = false);
// whether a run of --build-caches removes the binary terrain file it finds before the load, so that the caches stand for a file the run
// wrote itself: it does unless --keep-binary-terrain trusts the one there, and only where its load writes one (file.binary.terrain, not
// on the planet, and not with world.terrain, whose pass without it removes and writes the file)
bool RemovesFoundBinaryTerrain(global_settings const &Settings);
// the arguments of a run of --build-caches for the scenario (after the program), as the editor starts it after a save: the player's
// eu07.ini in place of that of the game folder (--player-settings), the settings files read on top of it (-ini, in their order), the
// unchanged shared segments of the logic cache taken over (--reuse-segments), and --keep-binary-terrain, as the binary terrain file
// there is the player's own
std::vector<std::string> cache_build_arguments(std::string_view Scenario, std::span<std::string const> Settingsfiles);
// what the editor does once a run of --build-caches it started ended with the result
enum class CacheBuildNext {
	runAgain,   // the same scenario once more: the run wrote the binary terrain file, the next one builds the caches with it
	runPending, // the scenario of a save made while the run went on
	done
};
// again: the run that ended was itself run again, so it isn't run a third time. pending: a save was made while it went on
CacheBuildNext NextCacheBuild(test_result result, bool again, bool pending);
// the settings of a run of --build-caches (test.build_caches), over those of the test mode (apply_test_mode_settings()): the caches of
// world.binary, recorded from the files with the assets
void apply_cache_build_settings(global_settings &Settings);
// whether a run of --build-caches, its settings applied (apply_cache_build_settings()), writes the packages of the source in a pass of
// their own: with world.terrain, whose tape keeps the shapes off it, the packages come from a load without it, as a world.source
// load, which reads them, is made without it
bool source_pass_wanted(global_settings const &Settings);
// the arguments of that pass (after the program): those of the run (Arguments, after the program) and --world-source-only
std::vector<std::string> source_pass_arguments(std::span<std::string const> Arguments);
// whether a run of --build-caches which wrote the packages of the source goes on to the pass for the planet, whatever world.planet says.
// not with world.planet.ecef, whose loads don't stream the surroundings and so don't read what it writes
bool ReachPassWanted(global_settings const &Settings);
// the arguments of that pass (after the program): those of the run (Arguments, after the program) and --world-reach-only
std::vector<std::string> ReachPassArguments(std::span<std::string const> Arguments);
// whether the region keeps none of the shapes of the scenery as it loads (scene::basic_region::LeaveShapesOut()): in that pass
// (--world-source-only) of a scenery going onto the planet (Onplanet), nothing written holds them. the packages are made of the tape,
// and no binary terrain file is written on the planet, while the terrain of a large scenery read from its text doesn't fit in memory
// beside the packages being made
bool SourcePassLeavesShapesOut(global_settings const &Settings, bool Onplanet);

} // namespace simulation
