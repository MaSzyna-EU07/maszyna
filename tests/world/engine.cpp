// stand-ins for the services of the engine: the settings, the log and the timer. what goes to the log goes to the journal of the test

#include "stdafx.h"
#include "engine.h"

#include "rendering/renderer.h"
#include "scene/scenelayers.h"
#include "scene/scenenodegroups.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/Timer.h"

#include <format>
#include <utility>

std::atomic<GlobalSession *> global_settings_detail::instance{nullptr}; // NOSONAR(cpp:S5421): set once, when the settings are made, so it can't be const

GlobalSession &global_settings_detail::make()
{
	static global_settings settings;
	instance.store(&settings, std::memory_order_release); // NOSONAR(cpp:S8417): release publishes the made settings to the acquire load of GetGlobalSettings()
	return settings;
}

std::vector<std::string> &test::journal()
{
	static std::vector<std::string> lines;
	return lines;
}

void test::note(std::string Line)
{
	journal().push_back(std::move(Line));
}

std::string test::take_journal(std::string const &Indent)
{
	std::string text;
	for (auto const &line : journal())
	{
		text += Indent + line + "\n";
	}
	journal().clear();
	return text;
}

double &test::simulation_time()
{
	static double seconds{0.0};
	return seconds;
}

void test::reset_engine()
{
	journal().clear();
	simulation_time() = 0.0;
	Global.random_engine.seed(1);
	Global.local_random_engine.seed(1);
	Global.random_seed = 1;
}

// the timer ----------------------------------------------------------------------------------------------------------------

namespace Timer {

subsystem_stopwatches subsystem; // NOSONAR(cpp:S5421) the engine's extern global, utilities/Timer.h
double GetTime() { return test::simulation_time(); }

} // namespace Timer

// the log ------------------------------------------------------------------------------------------------------------------

void WriteLog(char const *Text, logtype const, bool const isError)
{
	test::note(std::format("{}: {}", isError ? "error" : "log", Text));
}
void WriteLog(std::string const &Text, logtype const Type) { WriteLog(Text.c_str(), Type, false); }
void ErrorLog(std::string const &Text, logtype const Type) { WriteLog(Text.c_str(), Type, true); }
void Error(std::string const &Text, bool const) { WriteLog(Text.c_str(), logtype::generic, true); }
void WriteLog(std::string_view const Text, logtype const Type, bool const isError) { WriteLog(std::string{Text}.c_str(), Type, isError); }
void ErrorLog(std::string_view const Text, logtype const Type) { WriteLog(std::string{Text}.c_str(), Type, true); }
// no test turns the log off
bool LogMuted() { return false; }

// the scene and its drawing: none, but for what a test puts there -------------------------------------------------------------

std::unique_ptr<gfx_renderer> GfxRenderer; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const

namespace scene {

node_groups Groups; // NOSONAR(cpp:S5421) the engine's extern global, scene/scenenodegroups.h
node_layers Layers; // NOSONAR(cpp:S5421) the engine's extern global, scene/scenelayers.h

// the parser tells of the include directives it goes through; nobody keeps them here
group_handle node_groups::create(bool const) { return null_handle; } // NOSONAR(cpp:S5817) signature from scene/scenenodegroups.h
group_handle node_groups::close() { return null_handle; } // NOSONAR(cpp:S5817) signature from scene/scenenodegroups.h
layer_handle node_layers::open(std::string const &, include_site) { return null_handle; } // NOSONAR(cpp:S5817) signature from scene/scenelayers.h
layer_handle node_layers::close() { return null_handle; } // NOSONAR(cpp:S5817) signature from scene/scenelayers.h
void node_layers::instance_begin(std::string const &, source_span const &) { /* nobody keeps them here */ } // NOSONAR(cpp:S5817) signature from scene/scenelayers.h

} // namespace scene
