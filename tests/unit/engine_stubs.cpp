// stand-ins for the parts of the engine which the core library (eu07_core) links against, but which the
// unit tests don't exercise. when a change makes the library use something new from the engine and the
// test build fails to link, either move the real source into the library (CORE_SOURCES in the main
// CMakeLists.txt, if it stands on its own) or add a stub here.

#include "stdafx.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "tools/package/packageevents.h"
#include "utilities/Timer.h"
#include "input/command.h"
#include "model/Model3d.h"
#include "scene/scenenodegroups.h"
#include "scene/sceneterrain.h"
#include "world/worldcache.h"

#include <cstdlib>
#include <iostream>
#include <mutex>
#include <optional>
#include <string>
#include <vector>
#include "world/worldload.h"

// settings ---------------------------------------------------------------------------------------

std::atomic<GlobalSession *> global_settings_detail::instance{nullptr}; // NOSONAR(cpp:S5421): set once, when the settings are made, so it can't be const

GlobalSession &global_settings_detail::make() {
	// defaults, as before reading eu07.ini
	static global_settings settings;
	instance.store(&settings, std::memory_order_release); // NOSONAR(cpp:S8417): release publishes the made settings to the acquire load of GetGlobalSettings()
	return settings;
}

// timers of the debug panel, which the physics counts its switching in ---------------------------------

namespace Timer {
subsystem_stopwatches subsystem; // NOSONAR the engine's extern global, utilities/Timer.h
}

// the commands the keyboard posts (input/keyboardinput.cpp), which the tests of its bindings don't press -----------------

void command_relay::post(user_command const, double const, double const, int const, uint16_t, glm::vec3, std::string const *) const { // NOSONAR signature from input/command.h
	// nothing to post them to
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

// how the lines LogRecorded() logs again were logged, kept with the lines: 'E' by ErrorLog(), '!' by WriteLog() as an error,
// '-' by WriteLog()
std::string &captured_kinds() {
	static std::string kinds;
	return kinds;
}

void capture_kind(char const Kind) {
	std::scoped_lock lock{captured_mutex()};
	if (captured_lines().has_value()) {
		captured_kinds() += Kind;
	}
}

} // namespace

// for the tests: keeps every line logged from now on (true), or stops keeping them and forgets them (false)
void unit_tests_log_capture(bool const Enabled) {
	std::scoped_lock lock{captured_mutex()};
	captured_lines() = Enabled ? std::make_optional<std::vector<std::string>>() : std::nullopt;
	captured_kinds().clear();
}

// for the tests: the kinds of the lines of LogRecorded() kept so far (captured_kinds())
std::string unit_tests_logged_kinds() {
	std::scoped_lock lock{captured_mutex()};
	return captured_kinds();
}

// for the tests: the lines kept so far
std::vector<std::string> unit_tests_logged_lines() {
	std::scoped_lock lock{captured_mutex()};
	return captured_lines().value_or(std::vector<std::string>{});
}

namespace {
// set on a thread which reads again what was read once already (world/worldsourcechecks.cpp)
bool &logMuted() {
	thread_local bool muted{false};
	return muted;
}
} // namespace

void SetLogMuted(bool const Muted) {
	logMuted() = Muted;
}

bool LogMuted() {
	return logMuted();
}

void WriteLog(const char *str, logtype const, bool const isError) {
	if (logMuted())
		return;
	if (str != nullptr) {
		// what eu07-package's check of an event statement reads of the parser (tools/package/packageevents.h)
		package_tool::NoteLogLine(str, isError);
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

// the log's own overloads, which LogRecorded() calls (utilities/LogRecording.cpp)
void WriteLog(std::string_view const str, logtype const Type, bool const isError) {
	capture_kind(isError ? '!' : '-');
	WriteLog(std::string{str}.c_str(), Type, isError);
}

void ErrorLog(std::string_view const str, logtype const Type) {
	capture_kind('E');
	WriteLog(std::string{str}.c_str(), Type, true);
}

// scenery groups, which the parser reports the templates to (the layers are the game's, scene/scenelayers.cpp) ---
// the declarations come from the engine's headers, the stubs can't change them (hence the NOSONARs)

namespace scene {

node_groups Groups; // NOSONAR the engine's extern global, scene/scenenodegroups.h

group_handle node_groups::create(bool const) { // NOSONAR signature from scene/scenenodegroups.h
	return null_handle;
}

group_handle node_groups::close() { // NOSONAR signature from scene/scenenodegroups.h
	return null_handle;
}

#ifndef EU07_TRACK_TESTS // whose nodes are the game's: scene/scenenode.cpp is a part of eu07_track_tests
// basic_node has no key function for the Itanium C++ ABI (tooltip() is declared plain but defined inline), so
// GCC and Clang emit its vtable wherever scenenode.h is used, here too, and the vtable wants radius_().
// the same as the game's, in scene/scenenode.cpp
float basic_node::radius_() const {
	return 0.f;
}
#endif

// the checksum of the slices of the packs of the heightmap terrain (scene/heightmapterrain.cpp): the CRC-32 of zlib, as the game's
std::uint32_t terrain_file::checksum(char const *Data, std::size_t const Size) {
	return world_cache::crc32({reinterpret_cast<std::byte const *>(Data), Size});
}

} // namespace scene

// the bounds of the lod bands of a model (model/Model3d.cpp), which the culling of the instances asks for: the tests have no models
std::vector<float> const &TModel3d::lod_bounds() {
	return m_lodbounds;
}

// the text way of a load from records (world/worldload.h) needs the serializer, which the tests don't have
void world_load::MakeText(Context &, std::string const &, Origin const &) {
	// no serializer to give the text to
}
void world_load::TemplateGroup(bool) {
	// no serializer to group for
}
// and so do the readers of the types: every record goes the text way, but for those of a test which gives readers of its own
namespace test {
world_load::Reader (*readerOf)(std::uint32_t){nullptr}; // NOSONAR(cpp:S5421) set by the test which gives readers of its own
} // namespace test
world_load::Reader world_load::ReaderOf(std::uint32_t const Tag) {
	return test::readerOf != nullptr ? test::readerOf(Tag) : nullptr;
}
