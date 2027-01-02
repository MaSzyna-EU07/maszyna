// stand-ins for the services of the engine: the settings, the log, the clocks and the relay of the commands. what goes to the log and
// the commands posted go to the journal of the test

#include "stdafx.h"
#include "engine.h"
#include "kept_text.h"

#include "input/command.h"
#include "model/Model3d.h"
#include "rendering/renderer.h"
#include "scene/sceneterrain.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/Timer.h"
#include "utilities/utilities.h"
#include "world/worldcache.h"

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <format>
#include <fstream>
#include <utility>

namespace {

void setVariable(char const *Name, std::string const &Value)
{
#ifdef _WIN32
	_putenv_s(Name, Value.c_str());
#else
	setenv(Name, Value.c_str(), 1);
#endif
}

} // namespace

std::vector<std::string> &test::journal()
{
	static std::vector<std::string> lines;
	return lines;
}

void test::note(std::string Line)
{
	journal().push_back(std::move(Line));
}

std::string test::takeJournal()
{
	std::string text;
	for (auto const &line : journal())
	{
		text += "  " + line + "\n";
	}
	journal().clear();
	return text;
}

std::string test::takeSortedJournal()
{
	if (false == dumping())
	{
		std::ranges::sort(journal());
	}
	return takeJournal();
}

test::Clock &test::clock()
{
	static Clock clock;
	return clock;
}

test::Profile::Profile()
{
	// the tests run in several processes at once (tests/unit/run_tests.cmake), so each has a folder of its own
	namespace fs = std::filesystem;
	auto stamp{std::chrono::steady_clock::now().time_since_epoch().count()};
	fs::path folder;
	do
	{
		folder = fs::path{EU07_ENGINE_TESTS_SCRATCH} / std::format("profile_{}", stamp++);
	} while (false == fs::create_directories(folder));
	m_folder = folder.string();
	for (auto const *variable : {"APPDATA", "XDG_CONFIG_HOME", "HOME"})
	{
		setVariable(variable, m_folder);
	}
	fs::create_directories(folder / "MaSzyna");
}

test::Profile::~Profile()
{
	std::error_code failed;
	std::filesystem::remove_all(m_folder, failed);
}

test::UserFile::UserFile(std::string_view const Name, std::string_view const Text)
{
	auto const path{user_config_path(std::string{Name})};
	std::filesystem::create_directories(path.parent_path());
	std::ofstream{path, std::ios::binary | std::ios::trunc} << Text;
	m_path = path.string();
}

test::UserFile::~UserFile()
{
	std::error_code failed;
	std::filesystem::remove(m_path, failed);
}

// the settings and the clocks ------------------------------------------------------------------------------------------------

std::atomic<GlobalSession *> global_settings_detail::instance{nullptr}; // NOSONAR(cpp:S5421): set once, when the settings are made, so it can't be const

GlobalSession &global_settings_detail::make()
{
	static global_settings settings;
	instance.store(&settings, std::memory_order_release); // NOSONAR(cpp:S8417): release publishes the made settings to the acquire load of GetGlobalSettings()
	return settings;
}

namespace Timer {

subsystem_stopwatches subsystem; // NOSONAR(cpp:S5421) the engine's extern global, utilities/Timer.h
double GetTime() { return test::clock().now; }
double GetRenderTime() { return test::clock().drawnnow; }
double GetDeltaTime() { return test::clock().frame; }
double GetDeltaRenderTime() { return test::clock().drawn; }

} // namespace Timer

// the log ------------------------------------------------------------------------------------------------------------------

void WriteLog(char const *str, logtype const, bool const isError)
{
	test::note(std::format("{}: {}", isError ? "error" : "log", str));
}
void WriteLog(std::string const &str, logtype const Type) { WriteLog(str.c_str(), Type, false); }
void ErrorLog(std::string const &str, logtype const Type) { WriteLog(str.c_str(), Type, true); }
// no test turns the log off
bool LogMuted() { return false; }

// the commands -------------------------------------------------------------------------------------------------------------

void command_relay::post(user_command const Command, double const Param1, double const Param2, int const Action, std::uint16_t const Recipient, glm::vec3 const, std::string const *Payload) const
{
	auto const name{Command == user_command::none ? "none" : simulation::Commands_descriptions[static_cast<std::size_t>(Command)].name};
	test::note(std::format("{} {} {} action {} to {}{}", name, test::number(Param1), test::number(Param2), Action, Recipient, Payload != nullptr && false == Payload->empty() ? " in " + *Payload : std::string{}));
}

// what the core library links against and these tests never get to --------------------------------------------------------------

std::uint32_t scene::terrain_file::checksum(char const *Data, std::size_t const Size)
{
	return world_cache::crc32({reinterpret_cast<std::byte const *>(Data), Size});
}
