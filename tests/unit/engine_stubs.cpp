// stand-ins for the parts of the engine which the core library (eu07_core) links against, but which the
// unit tests don't exercise. when a change makes the library use something new from the engine and the
// test build fails to link, either move the real source into the library (CORE_SOURCES in the main
// CMakeLists.txt, if it stands on its own) or add a stub here.

#include "stdafx.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "input/command.h"
#include "scene/scenenodegroups.h"
#include "scene/scenelayers.h"

#include <cstdlib>
#include <iostream>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

// settings ---------------------------------------------------------------------------------------

global_settings &GetGlobalSettings() {
	// defaults, as before reading eu07.ini
	static global_settings settings;
	return settings;
}

// logs: quiet, unless EU07_UNIT_TESTS_LOG is set --------------------------------------------------

namespace {
bool log_enabled() {
	static bool const enabled{std::getenv("EU07_UNIT_TESTS_LOG") != nullptr};
	return enabled;
}

// the lines kept for a test that checks what goes to the log, from any thread; see unit_tests_log_capture()
std::mutex &captured_mutex() {
	static std::mutex mutex;
	return mutex;
}

std::optional<std::vector<std::string>> &captured_lines() {
	static std::optional<std::vector<std::string>> lines;
	return lines;
}
} // namespace

// for the tests: keeps every line logged from now on (true), or stops keeping them and forgets them (false)
void unit_tests_log_capture(bool const Enabled) {
	std::scoped_lock lock{captured_mutex()};
	captured_lines() = Enabled ? std::make_optional<std::vector<std::string>>() : std::nullopt;
}

// for the tests: the lines kept so far
std::vector<std::string> unit_tests_logged_lines() {
	std::scoped_lock lock{captured_mutex()};
	return captured_lines().value_or(std::vector<std::string>{});
}

void WriteLog(const char *str, logtype const, bool const isError) {
	if (str != nullptr) {
		std::scoped_lock lock{captured_mutex()};
		if (captured_lines().has_value()) {
			captured_lines()->emplace_back(str);
		}
	}
	if (log_enabled() && str != nullptr) {
		(isError ? std::cerr : std::cout) << str << "\n";
	}
}

void WriteLog(const std::string &str, logtype const Type) {
	WriteLog(str.c_str(), Type, false);
}

void ErrorLog(const std::string &str, logtype const Type) {
	WriteLog(str.c_str(), Type, true);
}

// scenery structure, which the parser reports include directives to --------------------------------
// the declarations come from the engine's headers, the stubs can't change them (hence the NOSONARs)

namespace scene {

node_groups Groups; // NOSONAR the engine's extern global, scene/scenenodegroups.h
node_layers Layers; // NOSONAR the engine's extern global, scene/scenelayers.h

group_handle node_groups::create(bool const) { // NOSONAR signature from scene/scenenodegroups.h
	return null_handle;
}

group_handle node_groups::close() { // NOSONAR signature from scene/scenenodegroups.h
	return null_handle;
}

layer_handle node_layers::open(std::string const &, include_site) { // NOSONAR signature from scene/scenelayers.h
	return null_handle;
}

layer_handle node_layers::close() { // NOSONAR signature from scene/scenelayers.h
	return null_handle;
}

void node_layers::instance_begin(std::string const &, source_span const &) { // NOSONAR signature from scene/scenelayers.h
	// no layers in the tests, so nothing to keep track of
}

// basic_node has no key function for the Itanium C++ ABI (tooltip() is declared plain but defined inline), so
// GCC and Clang emit its vtable wherever scenenode.h is used, here too, and the vtable wants radius_().
// the same as the game's, in scene/scenenode.cpp
float basic_node::radius_() const {
	return 0.f;
}

} // namespace scene

// commands ---------------------------------------------------------------------------------------
// the real table is in input/command.cpp, with the whole input of the game: here only as long as it, for the messages of the
// network, which check the number of a command against it (test_network_message.cpp)

namespace simulation {

commanddescription_sequence Commands_descriptions(static_cast<std::size_t>(user_command::repaircoupler) + 1);

} // namespace simulation
