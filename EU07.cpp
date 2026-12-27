/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/
/*
MaSzyna EU07 locomotive simulator
Copyright (C) 2001-2004  Marcin Wozniak, Maciej Czapkiewicz and others
*/
/*
Authors:
MarcinW, McZapkie, Shaxbee, ABu, nbmx, youBy, Ra, winger, mamut, Q424,
Stele, firleju, szociu, hunter, ZiomalCl, OLI_EU and others
*/

#include "stdafx.h"

#include "application/application.h"
#include "application/modelview.h"
#include "network/mp_options.h"
#include "network/server/serverprogram.h"
#include "simulation/simulationtest.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/crashdump.h"
#include "utilities/sessionstate.h"
#include "utilities/crashsignals.h"
#include "utilities/physicslog.h"
#include "version_info.h"
#include "world/worldsource.h"
#include "world/scenarioindex.h"
#include "world/worldsourceeditor.h"
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <format>
#include <fstream>
#include <new>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>
#ifdef _WIN32
#include <cstdio>
#else
#include <sys/resource.h>
#endif
#ifdef __APPLE__
#include <CoreFoundation/CoreFoundation.h>
#include <array>
#include <climits>
#include <cstdint>
#include <dlfcn.h>
#include <filesystem>
#include <mach-o/dyld.h>
#endif

#ifdef _MSC_VER
#ifdef EU07_CPU_PREFLIGHT
// checks the processor before the C runtime starts, see utilities/cpu_preflight.cpp
#pragma comment(linker, "/subsystem:windows /ENTRY:eu07_preflight_entry")
#else
#pragma comment(linker, "/subsystem:windows /ENTRY:mainCRTStartup")
#endif
#endif

int export_e3d_standalone(std::string const &in, std::string const &out, int flags, bool dynamic);
int export_btf_standalone(std::string in, std::string out);
namespace eu07m {
int run_command_line(int Argc, char *Argv[]);
}
int generate_nodebank_previews(int Argc, char *Argv[]);
int generate_vehicle_minis(int Argc, char *Argv[]);

namespace
{

// the log is written by a thread of its own, which the closing of the application stops and waits for. on the ways
// out that skip the closing (a failed start, an exception) what was logged last would be lost with the process
void finish_log()
{
	StopLogService();
	if (auto const logservice{Global.threads.find("LogService")};
	    logservice != Global.threads.end() && logservice->second.joinable() && logservice->second.get_id() != std::this_thread::get_id())
		logservice->second.join();
}

// ends a test run with its verdict on the standard output and in the exit code. a test the simulator didn't end
// (a failed start, an exception) ends with the error and Reason
[[noreturn]] void end_test_run(std::string_view const Reason)
{
	simulation::test().conclude(simulation::test_result::error, Reason);
	// the last two seconds of the physics logs, which the runner of the tests reads
	PhysicsLogs.stop();
	finish_log();
	fflush(stdout);
	fflush(stderr);
	// skip destructors, there are ordering errors which causes segfaults
	std::_Exit(simulation::test().exit_code());
}

// a test run (--test): whatever stops it, it ends with its verdict. any other run never gets here and ends as
// it always has
[[noreturn]] void run_test(int argc, char *argv[])
{
	// for what doesn't reach the catch below: an exception leaving a noexcept function, or on Linux one leaving
	// a thread (on Windows the handler is the main thread's only)
	std::set_terminate([] { end_test_run(simulation::describe_exception(std::current_exception())); });
	try
	{
		if (Application.init(argc, argv) == 0)
		{
			Application.run();
			Application.exit();
		}
	}
	catch (...)
	{
		end_test_run(simulation::describe_exception(std::current_exception()));
	}
	end_test_run("the simulator stopped before the test ended");
}

// the physics logs used to keep a file open for every vehicle with a driver, and on a scenery with some five hundred
// of them they took all the files the C library of Windows lets a process have open by default (512): the files
// opened after them, the shaders of the map among them, couldn't be read. they keep none open now (physicslog.h),
// but the limit is raised to the most either system allows still, for whatever else opens many files at once
void raise_open_files_limit()
{
#ifdef _WIN32
	_setmaxstdio(8192);
#else
	rlimit limit{};
	if (getrlimit(RLIMIT_NOFILE, &limit) == 0 && limit.rlim_cur < limit.rlim_max)
	{
		limit.rlim_cur = limit.rlim_max;
		setrlimit(RLIMIT_NOFILE, &limit);
	}
#endif
}

// what the end of a start leaves for the starter; true when the start failed
bool endOfStart(int const initResult)
{
	// the start ended as the player asked (a window closed before the scenery): no start to recover from
	if (initResult > 0)
		crashdump::EndSession();
	if (initResult >= 0)
		return false;
	// a start that failed gets a report too: the starter offers the safe mode for it, and the report says how far it got
	crashdump::ReportFatal("start_failed", std::format("the start failed with {}", initResult));
	return true;
}

#ifdef __APPLE__
// a downloaded .app started where it was unpacked runs from a copy the system made elsewhere (app translocation): the .app
// the player put into the game folder is the original. the function is the system's own, without a header, so it is looked for
std::filesystem::path untranslocated(std::filesystem::path const &Bundle)
{
	using originalPathFor = CFURLRef (*)(CFURLRef, CFErrorRef *);
	auto const text{Bundle.string()};
	if (text.find("/AppTranslocation/") == std::string::npos)
	{
		return Bundle;
	}
	auto *const security{dlopen("/System/Library/Frameworks/Security.framework/Security", RTLD_LAZY)};
	if (security == nullptr)
	{
		return Bundle;
	}
	auto const originalPath{reinterpret_cast<originalPathFor>(dlsym(security, "SecTranslocateCreateOriginalPathForURL"))};
	auto const translocated{CFURLCreateFromFileSystemRepresentation(nullptr, reinterpret_cast<UInt8 const *>(text.c_str()), static_cast<CFIndex>(text.size()), true)};
	auto const original{((originalPath != nullptr) && (translocated != nullptr)) ? originalPath(translocated, nullptr) : nullptr};
	std::array<char, PATH_MAX> buffer{};
	auto const found{(original != nullptr) && CFURLGetFileSystemRepresentation(original, true, reinterpret_cast<UInt8 *>(buffer.data()), buffer.size())};
	if (original != nullptr)
	{
		CFRelease(original);
	}
	if (translocated != nullptr)
	{
		CFRelease(translocated);
	}
	return found ? std::filesystem::path{buffer.data()} : Bundle;
}

// the game reads its data from the folder it works in: started as MaSzyna.app (from the Finder, which gives it /),
// that is the game folder the .app is in
void enterFolderOfBundle()
{
	std::uint32_t size{0};
	_NSGetExecutablePath(nullptr, &size);
	std::string path(size, '\0');
	if (_NSGetExecutablePath(path.data(), &size) != 0)
	{
		return;
	}
	// the path as started, not resolved: a MaSzyna.app linked into the game folder stays in it
	auto const executable{std::filesystem::absolute(path.c_str()).lexically_normal()};
	std::error_code error;
	auto const contents{executable.parent_path().parent_path()};
	auto const bundle{contents.parent_path()};
	if ((executable.parent_path().filename() == "MacOS") && (contents.filename() == "Contents") && (bundle.extension() == ".app"))
	{
		std::filesystem::current_path(untranslocated(bundle).parent_path(), error);
	}
}
#endif

// the stored files of the world source no index of a scenario lists removed from the folder of the sceneries; the exit code
int pruneStoredFiles(std::string_view const sceneryFolder)
{
	std::size_t removed{0};
	auto const failure{world_source_editor::PruneStoredFiles(std::format("{}/", sceneryFolder), removed)};
	if (failure.empty())
		std::printf("%s\n", std::format("{} stored files removed", removed).c_str());
	else
		std::fprintf(stderr, "%s\n", std::format("the stored files can't be pruned: {}", failure).c_str());
	fflush(stdout);
	fflush(stderr);
	return failure.empty() ? 0 : 1;
}

// the text of a scenario of the scenery folder (Scenario: relative to it) to the file Target: of its file, or of its stored scenario
// when the file isn't there (world_source::StoreScenario()), for a starter which writes its copy of the scenario from it
int writeScenarioText(std::string_view const sceneryFolder, std::string_view const scenario, std::string_view const target)
{
	auto const folder{std::format("{}/", sceneryFolder)};
	auto const file{folder + std::string{scenario}};
	std::string bytes;
	if (false == world_source::ScenarioText(folder, scenario, [](std::string const &path) { return path; }, bytes))
	{
		// the target is left as it was: an empty file there would win over the stored scenario
		std::fprintf(stderr, "%s\n", std::format("the text of the scenario \"{}\" can't be read", file).c_str());
		fflush(stderr);
		return 1;
	}
	std::ofstream output{std::string{target}, std::ios_base::binary | std::ios_base::trunc};
	auto const written{output.is_open() && output.write(bytes.data(), static_cast<std::streamsize>(bytes.size())).good()};
	if (false == written)
		std::fprintf(stderr, "%s\n", std::format(R"(the text of the scenario "{}" can't be written to "{}")", file, target).c_str());
	fflush(stderr);
	return written ? 0 : 1;
}

// the index of a scenario of the scenery folder (Scenario: relative to it) in its text form to the file Target, from the file of the index
// of either form (scenario_index::Read()), for a starter which reads the index without the reader of the binary form
int writeScenarioIndex(std::string_view const sceneryFolder, std::string_view const scenario, std::string_view const target)
{
	auto const file{scenario_index::FileName(std::format("{}/", sceneryFolder), scenario)};
	scenario_index::Index index;
	if (auto const failure{scenario_index::Read(file, index)}; false == failure.empty())
	{
		// the target is left as it was
		std::fprintf(stderr, "%s\n", std::format("the index \"{}\" can't be read: {}", file, failure).c_str());
		fflush(stderr);
		return 1;
	}
	// the statements of the scenario and the files of its trainsets put back from the files, or from their stored files
	auto const text{scenario_index::StarterText(index, scenario_index::SceneryFiles(std::format("{}/", sceneryFolder), [](std::string const &path) { return path; }))};
	std::ofstream output{std::string{target}, std::ios_base::binary | std::ios_base::trunc};
	auto const written{output.is_open() && output.write(text.data(), static_cast<std::streamsize>(text.size())).good()};
	if (false == written)
		std::fprintf(stderr, "%s\n", std::format(R"(the index "{}" can't be written to "{}")", file, target).c_str());
	fflush(stderr);
	return written ? 0 : 1;
}

// the text of a terrain file converted to the binary form: -btf -s <text file> [-o <binary file>]
int convertTerrain(std::span<char const *const> const arguments)
{
	std::string in;
	std::string out;
	for (std::size_t i = 2; i + 1 < arguments.size(); i += 2)
	{
		std::string const option(arguments[i]);
		if (option == "-s")
		{
			in = arguments[i + 1];
		}
		else if (option == "-o")
		{
			out = arguments[i + 1];
		}
	}
	return export_btf_standalone(in, out);
}

// a run of the program as a tool of the command line, which starts no simulator. returns: the exit code of the export of an e3d, which
// ends as a run of the simulator does; nothing when the command line asks for no tool. the other tools end the program here
std::optional<int> runTool(int argc, char **argv)
{
	// the server of the multiplayer sessions: --host <address of the interface> [options], in network/mp_options.h
	if (std::vector<std::string> const arguments(argv + std::min(argc, 1), argv + argc); network::WantsServer(arguments))
	{
		auto const result{network::mp_server::RunServerProgram(arguments)};
		fflush(stdout);
		fflush(stderr);
		std::_Exit(result);
	}
	// quick short-circuit for standalone e3d export
	if (argc == 6 && std::string(argv[1]) == "-e3d")
	{
		std::string in(argv[2]);
		std::string out(argv[3]);
		int flags = std::stoi(std::string(argv[4]));
		int dynamic = std::stoi(std::string(argv[5]));
		return export_e3d_standalone(in, out, flags, dynamic);
	}
	// standalone conversion, listing and checking of EU07M models: -eu07m convert|dump|validate ...
	if (argc >= 2 && std::string(argv[1]) == "-eu07m")
	{
		auto const result{eu07m::run_command_line(argc, argv)};
		fflush(stdout);
		fflush(stderr);
		std::_Exit(result);
	}
	// standalone generation of preview images of the node bank models: -generate-nodebank-previews [options]
	if (argc >= 2 && std::string(argv[1]) == "-generate-nodebank-previews")
	{
		auto const result{generate_nodebank_previews(argc, argv)};
		fflush(stdout);
		fflush(stderr);
		std::_Exit(result);
	}
	// standalone generation of the miniatures of the vehicles: -generate-vehicle-minis [options]
	if (argc >= 2 && std::string_view{argv[1]} == "-generate-vehicle-minis")
	{
		auto const result{generate_vehicle_minis(argc, argv)};
		fflush(stdout);
		fflush(stderr);
		std::_Exit(result);
	}
	// standalone conversion of text terrain file to binary format: -btf -s <text file> [-o <binary file>]
	if (argc >= 4 && std::string(argv[1]) == "-btf")
	{
		auto const result{convertTerrain(std::span<char const *const>(argv, static_cast<std::size_t>(argc)))};
		fflush(stdout);
		fflush(stderr);
		std::_Exit(result);
	}
	// the models (.t3d, .e3d, .ng3d) opened in the game by a double click, for the user who runs it; taken back by -unregister-models
	if (argc == 2 && (std::string_view{argv[1]} == "-register-models" || std::string_view{argv[1]} == "-unregister-models"))
	{
		std::_Exit(model_view::RegisterModels(L"Software\\Classes", std::string_view{argv[1]} == "-register-models"));
	}
	// the stored files of the world source no index of a scenario lists removed, a step of the converter: -prune-stored-files <scenery folder>
	if (argc == 3 && std::string_view{argv[1]} == "-prune-stored-files")
	{
		std::_Exit(pruneStoredFiles(argv[2]));
	}
	// the text of a scenario, from its stored scenario when its file isn't there: -scenario-text <scenery folder> <scenario> <target file>
	if (argc == 5 && std::string_view{argv[1]} == "-scenario-text")
	{
		std::_Exit(writeScenarioText(argv[2], argv[3], argv[4]));
	}
	// the index of a scenario in its text form, from its file of either form: -scenario-index <scenery folder> <scenario> <target file>
	if (argc == 5 && std::string_view{argv[1]} == "-scenario-index")
	{
		std::_Exit(writeScenarioIndex(argv[2], argv[3], argv[4]));
	}
	return std::nullopt;
}

#ifdef _WIN32
// a box with the error the simulator ends with. started by the starter (EU07_LAUNCHER), the starter tells of it, as of a crash; a test run
// has nobody to close it, as the crash report knows (utilities/crashdump.cpp): no box waits for a click
void tellOfError(char const *Error)
{
	if (std::getenv("EU07_LAUNCHER") == nullptr && false == Global.test.enabled)
	{
		std::string msg = "Simulator crash occurred :(\n";
		msg += Error;
		MessageBoxA(nullptr, msg.c_str(), "Simulator crashed :(", MB_ICONERROR);
	}
}
#endif

// the simulator, from its start to its end. returns: the exit code
int runSimulator(int argc, char **argv)
{
	int exitcode{0};
	// below 0 when the start failed (see eu07_application::init())
	int initresult{0};
	try
	{
		initresult = Application.init(argc, argv);
		if (initresult == 0)
		{
			Application.run();
			Application.exit();
		}
	}
	// an exception that ends the simulator is a crash, whether in the start or later: it says what it was in the
	// log and ends with an error code
	catch (std::bad_alloc const &Error)
	{
		ErrorLog("Critical error, memory allocation failure: " + std::string(Error.what()));
		crashdump::ReportFatal("out_of_memory", Error.what());
#ifdef _WIN32
		tellOfError("The simulator ran out of memory.");
#endif
		exitcode = 1;
	}
#ifdef _WIN32
	catch (std::runtime_error const &Error)
	{
		ErrorLog("Critical error: " + std::string(Error.what()));
		// the report says what and when; where it was thrown is gone with the stack, the log tells more
		crashdump::ReportFatal("exception", Error.what());
		tellOfError(Error.what());
		exitcode = 1;
	}
#else
	// elsewhere one not caught here ends the simulator through std::terminate, with no word in the log. on
	// Windows it is left to the crash report (utilities/crashdump.cpp), whose dump shows where it was thrown
	catch (std::exception const &Error)
	{
		ErrorLog("Critical error: " + std::string(Error.what()));
		exitcode = 1;
	}
#endif
	// the last two seconds of the physics logs, also after an error caught above; Application.exit() stops them
	// otherwise, and a second stop only writes what came since
	PhysicsLogs.stop();
	// after a failed start or an error caught above the log thread still runs, and what it hasn't written yet
	// (why the start failed) would go with the process. after Application.exit() it has stopped already
	finish_log();
	if (endOfStart(initresult))
		exitcode = 1;
	return exitcode;
}

} // namespace

int main(int argc, char *argv[])
{
#ifdef __APPLE__
	enterFolderOfBundle();
#endif
	raise_open_files_limit();
	crashdump_install();
	// on Linux, where no dump is written, the stack of a crash in the log and on the standard error
	crash_signals::install(VERSION_INFO);
	// init start timestamp
	Global.startTimestamp = std::chrono::steady_clock::now();

	// a start that failed ends with an error code, so whoever started the simulator (the starter) can tell it
	// from a closing; how the simulator ends after a start that worked stays as it was
	int exitcode{0};

	if (auto const result{runTool(argc, argv)}; result.has_value())
	{
		exitcode = *result;
	}
	// unattended test run of a scenery, which says its result in the exit code (eu07/maszyna#541)
	else if (simulation::parse_test_command_line(std::span<char const *const>(argv, static_cast<std::size_t>(argc))).enabled)
	{
		run_test(argc, argv);
	}
	else
	{
		exitcode = runSimulator(argc, argv);
	}
#ifndef _WIN32
	fflush(stdout);
	fflush(stderr);
#endif
	std::_Exit(exitcode); // skip destructors, there are ordering errors which causes segfaults
}
