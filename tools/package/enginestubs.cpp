/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// what the reader and the writer of the packages in the core library (eu07_core) reach of the engine, which eu07-package doesn't run:
// the settings at their defaults, the log to the error output, no scenery to report the includes to. as the stand-ins of the unit
// tests (tests/unit/engine_stubs.cpp); when a change of the library makes the program fail to link, add the stand-in here

#include "stdafx.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "scene/scenelayers.h"
#include "scene/scenenodegroups.h"
#include "tools/package/packageevents.h"
#include "audio/sound.h"
#include "input/command.h"
#include "model/AnimModel.h"
#include "rendering/renderer.h"
#include "simulation/simulation.h"
#include "simulation/simulationtime.h"
#include "utilities/Timer.h"
#include "vehicle/AirCoupler.h"
#include "vehicle/DynObj.h"
#include "world/EvLaunch.h"
#include "world/MemCell.h"
#include "world/Track.h"
#include "world/TrkFoll.h"
#include "world/Traction.h"
#include "world/TractionPower.h"
#include "world/catenary_scene.h"
#include "world/catenary_suspension.h"

#include <iostream>

std::atomic<global_settings *> global_settings_detail::instance{nullptr}; // NOSONAR(cpp:S5421): set once, when the settings are made, so it can't be const

global_settings &global_settings_detail::make() {
	// the defaults, as before reading eu07.ini: a package is made and read with them (world_source::MapSettings())
	static global_settings settings;
	instance.store(&settings, std::memory_order_release); // NOSONAR(cpp:S8417): release publishes the made settings to the acquire load of GetGlobalSettings()
	return settings;
}

namespace {
// set on a thread which reads again what was read once already (world/worldsourcechecks.cpp)
thread_local bool logMuted{false};
} // namespace

void SetLogMuted(bool const Muted) {
	logMuted = Muted;
}

bool LogMuted() {
	return logMuted;
}

// the lines of the log: the errors go to the error output (a package that can't be read says why), the rest nowhere
void WriteLog(const char *str, logtype const, bool const isError) {
	if (str == nullptr || logMuted)
		return;
	// the parser of the events says here what it makes of a statement (package_tool::CheckEvent())
	package_tool::NoteLogLine(str, isError);
	if (isError)
		std::cerr << str << '\n';
}

void WriteLog(const std::string &str, logtype const Type) {
	WriteLog(str.c_str(), Type, false);
}

void ErrorLog(const std::string &str, logtype const Type) {
	WriteLog(str.c_str(), Type, true);
}

// the scenery the parser reports its include directives to: none here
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
	// no layers here, so nothing to keep track of
}

// basic_node has no key function for the Itanium C++ ABI, so GCC and Clang emit its vtable wherever scenenode.h is used, here too,
// and the vtable wants radius_(); the same as the game's, in scene/scenenode.cpp
float basic_node::radius_() const {
	return 0.f;
}

} // namespace scene

// what the events reach which the unit tests have already, of the game's own or stood in for (tools/package/eventstubs.cpp has the rest)
namespace Timer {
subsystem_stopwatches subsystem; // NOSONAR the engine's extern global, utilities/Timer.h

double GetTime() {
	return 0.0;
}
} // namespace Timer

bool catenary_disconnector_switch(std::string const &, int) {
	return false;
}

char const *catenary::disconnector_state_name(int) {
	return "";
}

namespace simulation {
scenario_time Time;              // NOSONAR the engine's extern global, simulation/simulation.h
instance_table Instances;        // NOSONAR the engine's extern global, simulation/simulation.h
path_table Paths;                // NOSONAR the engine's extern global, simulation/simulation.h
traction_table Traction;         // NOSONAR the engine's extern global, simulation/simulation.h
vehicle_table Vehicles;          // NOSONAR the engine's extern global, simulation/simulation.h
powergridsource_table Powergrid; // NOSONAR the engine's extern global, simulation/simulation.h
} // namespace simulation

std::unique_ptr<gfx_renderer> GfxRenderer; // NOSONAR the engine's extern global, rendering/renderer.h

sound_source::sound_source(sound_placement const, float const) {
	// no sound without the simulation
}
sound_source::~sound_source() = default;

void sound_source::play(int const) {
	// no sound without the simulation
}

void command_relay::post(user_command const, double const, double const, int const, uint16_t, glm::vec3, const std::string *) const {
	// no commands without the simulation
}

// the tables of the globals above, empty
path_table::~path_table() = default;
TDynamicObject::~TDynamicObject() = default;
// the parts of a vehicle, which the table of the vehicles never holds here
AirCoupler::~AirCoupler() = default;
TAnim::~TAnim() = default;
TTrackFollower::~TTrackFollower() = default;

void scene::basic_node::export_as_text(std::ostream &) const {
	// nothing is written back here
}

// the parts of the scenery the events act on, never made here
bool TMemCell::Compare(std::string const &, double const, double const, int const, comparison_operator const, comparison_operator const, comparison_operator const,
                       comparison_pass const) const {
	return false;
}

bool TEventLauncher::IsGlobal() const {
	return false;
}
bool TEventLauncher::IsRadioActivated() const {
	return false;
}
bool TEventLauncher::check_activation() {
	return false;
}
bool TEventLauncher::check_activation_key() const {
	return false;
}
bool TEventLauncher::check_conditions() const {
	return false;
}

bool TDynamicObject::is_connected(TDynamicObject const *, CouplingSet const) const {
	return false;
}
