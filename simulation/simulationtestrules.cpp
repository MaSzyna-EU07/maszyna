/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "simulation/simulationtestrules.h"

#include "simulation/simulationsnapshot.h"
#include "utilities/Globals.h"

#include <charconv>
#include <cmath>
#include <format>

namespace {

// the cell holds what the scenery wrote, so the values are whole numbers; the margin only keeps a stray fraction out
bool holds(double const Value, double const Expected)
{
	return std::abs(Value - Expected) < 1e-6;
}

// the text of the result cell, as said after the result
std::string reason_suffix(std::string_view const Reason)
{
	return Reason.empty() ? std::string() : std::format(" ({})", Reason);
}


// a number of seconds given to Option, at Index of Arguments; the index is moved past the value
std::optional<double> option_seconds(std::span<char const *const> const Arguments, std::size_t &Index)
{
	if (Index + 1 >= Arguments.size())
		return std::nullopt;
	++Index;
	return simulation::parse_seconds(Arguments[Index]);
}

// the texts one after another, Separator between them
std::string joined(std::span<std::string const> const Texts, std::string_view const Separator)
{
	std::string result;
	for (auto const &text : Texts)
	{
		if (false == result.empty())
			result += Separator;
		result += text;
	}
	return result;
}

} // namespace

namespace simulation {

std::string_view to_string(test_result const Result)
{
	using enum test_result;
	switch (Result)
	{
	case pass: return "pass";
	case fail: return "fail";
	case signal_passed_at_danger: return "signal passed at danger";
	case timeout: return "timeout";
	case standstill: return "standstill";
	case error: return "error";
	case derailment: return "derailment";
	case run_again: return "run again";
	}
	return "unknown";
}

std::optional<double> parse_seconds(std::string_view const Text)
{
	auto const *const last{Text.data() + Text.size()};
	double value{0.0};
	if (auto const [parsed, status]{std::from_chars(Text.data(), last, value)}; status != std::errc{} || parsed != last || false == std::isfinite(value) || value < 0.0)
		return std::nullopt;
	return value;
}

namespace {

// the first option given without the option it goes with, empty if none
std::string combinationError(test_command_line const &Options)
{
	// a game started without the test mode loads the assets, it can't do without them
	if (Options.no_assets && false == Options.enabled)
		return "--test-no-assets needs --test";
	// a binary terrain file found is removed before the load, or trusted, by a run of --build-caches only
	if (Options.keep_binary_terrain && Options.build_caches.empty())
		return "--keep-binary-terrain needs --build-caches";
	if (Options.player_settings && Options.build_caches.empty())
		return "--player-settings needs --build-caches";
	if (Options.reuse_segments && Options.build_caches.empty())
		return "--reuse-segments needs --build-caches";
	if (Options.world_source_only && Options.build_caches.empty())
		return "--world-source-only needs --build-caches";
	if (Options.world_reach_only && Options.build_caches.empty())
		return "--world-reach-only needs --build-caches";
	// the terrain is a part of what the caches hold, and the run without the assets leaves it out
	if (Options.no_assets && false == Options.build_caches.empty())
		return "--build-caches loads the assets, it can't go with --test-no-assets";
	return {};
}

// the seconds a timeout option takes; without a number the error is set, a typo would otherwise turn the limit off
void readTimeout(test_command_line &Result, std::span<char const *const> const Arguments, std::size_t &Index, std::string_view const Option)
{
	auto const seconds{option_seconds(Arguments, Index)};
	if (false == seconds.has_value())
	{
		if (Result.error.empty())
			Result.error = std::format("{} needs a number of seconds", Option);
		return;
	}
	if (Option == "--test-timeout")
		Result.timeout = seconds;
	else
		Result.wall_timeout = seconds;
}

// a run of the test mode: no window, nothing drawn, and the exit code says how it went
void readBuildCaches(test_command_line &Result, std::span<char const *const> const Arguments, std::size_t &Index)
{
	Result.enabled = true;
	if (Index + 1 < Arguments.size())
		Result.build_caches = Arguments[++Index];
	if (Result.build_caches.empty() && Result.error.empty())
		Result.error = "--build-caches needs a scenario file";
}

} // namespace

test_command_line parse_test_command_line(std::span<char const *const> const Arguments)
{
	test_command_line result;
	std::size_t i{1};
	while (i < Arguments.size())
	{
		if (std::string_view const option{Arguments[i]}; option == "--test")
		{
			result.enabled = true;
		}
		else if (option == "--test-no-assets")
		{
			result.no_assets = true;
		}
		else if (option == "--test-timeout" || option == "--test-wall-timeout")
		{
			readTimeout(result, Arguments, i, option);
		}
		else if (option == "--keep-binary-terrain")
		{
			result.keep_binary_terrain = true;
		}
		else if (option == "--player-settings")
		{
			result.player_settings = true;
		}
		else if (option == "--reuse-segments")
		{
			result.reuse_segments = true;
		}
		else if (option == "--world-source-only")
		{
			result.world_source_only = true;
		}
		else if (option == "--world-reach-only")
		{
			result.world_reach_only = true;
		}
		else if (option == "--build-caches")
		{
			readBuildCaches(result, Arguments, i);
		}
		else
		{
			// the values of the other options, see eu07_application::init_settings()
			i += static_cast<std::size_t>(snapshot::option_value_count(option));
		}
		++i;
	}
	if (result.error.empty())
		result.error = combinationError(result);
	return result;
}

std::string describe_exception(std::exception_ptr const &Exception)
{
	if (nullptr == Exception)
		return "the simulator was terminated";
	try
	{
		std::rethrow_exception(Exception);
	}
	catch (std::exception const &Error)
	{
		return std::format("critical error: {}", Error.what());
	}
	catch (...)
	{
		return "critical error: an exception of unknown type";
	}
}

double test_frame_step(double const Configured)
{
	if (false == (Configured > 0.0))
		return default_test_frame_step;
	return std::clamp(Configured, 0.01, longest_test_frame_step);
}

double wall_clock_limit(std::optional<double> const Given, double const Simulationtimeout)
{
	return Given.value_or(Simulationtimeout > 0.0 ? Simulationtimeout + wall_timeout_loading_allowance : 0.0);
}

std::optional<test_verdict> evaluate_frame(test_progress &Progress, test_frame const &Frame, test_limits const &Limits)
{
	using enum test_result;

	Progress.time += Frame.deltatime;

	if (Frame.reported.has_value())
	{
		auto const value{*Frame.reported};
		if (holds(value, 0.0))
			return test_verdict{fail, std::format("__test.result set to 0{}", reason_suffix(Frame.reason))};
		if (holds(value, 1.0))
		{
			if (false == Limits.no_movement_before_pass)
				return test_verdict{pass, std::format("__test.result set to 1{}", reason_suffix(Frame.reason))};
			Progress.passrequested = true;
		}
	}

	Progress.resttime = Frame.atrest ? Progress.resttime + Frame.deltatime : 0.0;

	if (Progress.passrequested && Progress.resttime >= pass_settle_time)
		return test_verdict{pass, "__test.result set to 1 and the tested trains stopped"};
	if (Limits.standstill > 0.0 && Progress.resttime >= Limits.standstill)
		return test_verdict{Limits.pass_on_standstill ? pass : standstill, std::format("the tested trains stood still for {:.0f} s", Limits.standstill)};
	if (Limits.timeout > 0.0 && Progress.time >= Limits.timeout)
		return test_verdict{timeout, std::format("no result after {:.0f} s", Limits.timeout)};
	return std::nullopt;
}

std::optional<test_verdict> evaluate_derailment(test_progress &Progress, bool const Tested, std::string_view const Description, test_limits const &Limits)
{
	if (false == Tested)
		return std::nullopt;
	if (Limits.fail_on_derailment)
		return test_verdict{test_result::derailment, std::string(Description)};
	if (Progress.derailments++ == 0)
		Progress.firstderailment = Description;
	return std::nullopt;
}

std::string verdict_reason(test_verdict const &Verdict, test_progress const &Progress)
{
	if (Verdict.result == test_result::derailment || Progress.derailments <= 0)
		return Verdict.reason;
	return std::format("{} [derailed: {}{}]", Verdict.reason, Progress.firstderailment,
	                   Progress.derailments > 1 ? std::format(", and {} more", Progress.derailments - 1) : std::string());
}

test_verdict cache_build_verdict(std::span<std::string const> const Written, std::span<std::string const> const Failures, std::string_view const Binaryterrain, bool const Terrainwritten)
{
	using enum test_result;
	if (false == Failures.empty())
		return test_verdict{error, std::format("the caches weren't built: {}", joined(Failures, "; "))};
	if (Terrainwritten)
		return test_verdict{run_again, std::format("binary terrain file written: {}; the caches stand for a load with it, run --build-caches again with --keep-binary-terrain to build them", Binaryterrain)};
	if (Written.empty())
		return test_verdict{error, "no cache was written"};
	if (Binaryterrain.empty())
		return test_verdict{pass, std::format("caches built: {}", joined(Written, ", "))};
	return test_verdict{pass, std::format("caches built: {}; for a load with the binary terrain file {}, kept", joined(Written, ", "), Binaryterrain)};
}

bool RemovesFoundBinaryTerrain(global_settings const &Settings)
{
	return Settings.test.build_caches && false == Settings.test.keep_binary_terrain && Settings.file_binary_terrain && false == Settings.world_terrain
	       && false == Settings.world_planet;
}

CacheBuildNext NextCacheBuild(test_result const result, bool const again, bool const pending)
{
	using enum CacheBuildNext;
	if (result == test_result::run_again && false == again)
		return runAgain;
	if (pending)
		return runPending;
	return done;
}

std::vector<std::string> cache_build_arguments(std::string_view const Scenario, std::span<std::string const> const Settingsfiles)
{
	std::vector<std::string> arguments{"--player-settings"};
	for (auto const &file : Settingsfiles)
	{
		arguments.emplace_back("-ini");
		arguments.emplace_back(file);
	}
	arguments.emplace_back("--build-caches");
	arguments.emplace_back(Scenario);
	arguments.emplace_back("--reuse-segments");
	arguments.emplace_back("--keep-binary-terrain");
	return arguments;
}

void apply_cache_build_settings(global_settings &Settings)
{
	if (false == Settings.test.build_caches)
		return;
	// the caches are those of world.binary, recorded from the files with the assets: the maps aren't read from their packages
	// (world.source, world.source.read), and the terrain isn't left out (test.noassets)
	Settings.world_binary = true;
	Settings.world_source = false;
	Settings.world_source_read = false;
	Settings.test.no_assets = false;
	// world.terrain stays as the settings give it: with it the cache of the shapes is written beside the logic cache, the same as a
	// player's game writes, as the null renderer describes the textures the shapes follow as the others read them
	if (Settings.test.world_source_only)
	{
		// the pass which writes the packages of the source: loaded without world.terrain, as a world.source load reads them, and
		// logged to files of its own, as the run which started it has log.txt open
		Settings.world_terrain = false;
		Settings.MultipleLogs = true;
	}
	if (Settings.test.world_reach_only)
	{
		// the pass for the planet: the packages just written, read as a game on the planet reads them, with every model made
		// (simulation::stream_surroundings()), and nothing recorded
		Settings.world_binary = false;
		Settings.world_source = true;
		Settings.world_terrain = false;
		Settings.world_planet = true;
		Settings.MultipleLogs = true;
	}
}

bool source_pass_wanted(global_settings const &Settings)
{
	return Settings.test.build_caches && false == Settings.test.world_source_only && Settings.world_terrain;
}

std::vector<std::string> source_pass_arguments(std::span<std::string const> const Arguments)
{
	std::vector<std::string> arguments{Arguments.begin(), Arguments.end()};
	arguments.emplace_back("--world-source-only");
	return arguments;
}

bool ReachPassWanted(global_settings const &Settings)
{
	return Settings.test.build_caches && false == Settings.test.world_source_only && false == Settings.test.world_reach_only && false == Settings.world_planet_ecef;
}

std::vector<std::string> ReachPassArguments(std::span<std::string const> const Arguments)
{
	std::vector<std::string> arguments{Arguments.begin(), Arguments.end()};
	arguments.emplace_back("--world-reach-only");
	return arguments;
}

bool SourcePassLeavesShapesOut(global_settings const &Settings, bool const Onplanet)
{
	return Settings.test.build_caches && Settings.test.world_source_only && Onplanet;
}

} // namespace simulation
