/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// what the game's events (world/Event.cpp) reach of the simulation when they run, which eu07-package never does: it only reads event
// statements with them (tools/package/packageevents.h). none of these is called by make_event() and basic_event::deserialize(); they
// are here for the link. when a change of world/Event.cpp makes the program or the unit tests fail to link, add the stand-in here

#include "stdafx.h"

#include <stdexcept>

#include "audio/sound.h"
#include "input/messaging.h"
#include "model/AnimModel.h"
#include "rendering/renderer.h"
#include "scene/scenenode.h"
#ifdef WITH_LUA
#include "scripting/lua.h"
#endif
#include "simulation/simulation.h"
#include "utilities/Timer.h"
#include "vehicle/AirCoupler.h"
#include "vehicle/Driver.h"
#include "vehicle/DynObj.h"
#include "vehicle/crewchange.h"
#include "widgets/map_objects.h"
#include "world/EvLaunch.h"
#include "world/MemCell.h"
#include "world/Track.h"
#include "world/TrkFoll.h"
#include "world/catenary_scene.h"
#include "world/mtable.h"

// NOSONAR on the globals: the engine's extern globals, of the headers they are declared in
namespace simulation {
event_manager Events;                // NOSONAR simulation/simulation.h
memory_table Memory;                 // NOSONAR simulation/simulation.h
path_table Paths;                    // NOSONAR simulation/simulation.h
instance_table Instances;            // NOSONAR simulation/simulation.h
vehicle_table Vehicles;              // NOSONAR simulation/simulation.h
sound_table Sounds;                  // NOSONAR simulation/simulation.h
#ifdef WITH_LUA
lua Lua; // NOSONAR simulation/simulation.h
#endif

void radio_message(sound_source *, int const) {
	// no radio without the simulation
}
} // namespace simulation

// the tables of the globals above, empty
path_table::~path_table() = default;
TDynamicObject::~TDynamicObject() = default;
// the parts of a vehicle, which the table of the vehicles never holds here
AirCoupler::~AirCoupler() = default;
TAnim::~TAnim() = default;
TTrackFollower::~TTrackFollower() = default;

namespace map {
objects Objects; // NOSONAR widgets/map_objects.h
} // namespace map

namespace Timer {
double GetTime() {
	return 0.0;
}
} // namespace Timer

bool catenary_disconnector_switch(std::string const &, int) {
	return false;
}

namespace multiplayer {
void WyslijEvent(const std::string &, const std::string &) {
	// no network without the simulation
}
} // namespace multiplayer

namespace crew {
void change(request const &, TDynamicObject const *) {
	// no crews without the simulation
}
} // namespace crew

void scene::basic_node::export_as_text(std::ostream &) const {
	// nothing is written back here
}

void sound_source::play(int const) {
	// no sound without the simulation
}

void sound_source::stop(bool const) {
	// no sound without the simulation
}

#ifdef WITH_LUA
lua::lua() = default;
lua::~lua() = default;

void lua::dispatch_event(lua_State *, int, basic_event *, const TDynamicObject *) {
	// no scripts without the simulation
}

void lua::unref(lua_State *, int) {
	// no scripts without the simulation
}

std::string lua::get_error() const {
	return {};
}
#endif

// the parts of the scenery the events act on, never made here
bool TMemCell::Compare(std::string const &, double const, double const, int const, comparison_operator const, comparison_operator const, comparison_operator const,
                       comparison_pass const) const {
	return false;
}
bool TMemCell::IsVelocity() const {
	return false;
}
std::string TMemCell::Values() const {
	return {};
}
void TMemCell::LogValues() const {
	// no cells here
}
void TMemCell::PutCommand(TController *, glm::dvec3 const *) const {
	// no cells here
}
void TMemCell::StopCommandSent() {
	// no cells here
}
void TMemCell::UpdateValues(std::string_view, double const, double const, int const) {
	// no cells here
}
void memory_table::log_all() const {
	// no cells here
}

bool TTrack::Switch(int, float const, float const) {
	return false;
}
bool TTrack::buckle_now(track_buckle::declared const &, std::string const &) {
	return false;
}
bool TTrack::throw_refused(int) const {
	return false;
}
double TTrack::VelocityGet() const {
	return 0.0;
}
void TTrack::VelocitySet(float) {
	// no tracks here
}

bool TAnimModel::play_clip(std::string_view, float, float) {
	return false;
}
bool TAnimModel::set_channel(std::string_view, float) {
	return false;
}
std::shared_ptr<TAnimContainer> TAnimModel::GetContainer(std::string const &) {
	return nullptr;
}
void TAnimModel::LightSet(int const, float const) {
	// no models here
}
void TAnimModel::SkinSet(int const, material_handle const) {
	// no models here
}
void TAnimModel::stop_clips() {
	// no models here
}
void TAnimContainer::EventAssign(basic_event *) {
	// no models here
}
void TAnimContainer::Finish() {
	// no models here
}
void TAnimContainer::SetRotateAnim(glm::vec3, double) {
	// no models here
}
void TAnimContainer::SetTranslateAnim(glm::dvec3, double) {
	// no models here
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

// the vehicles and their drivers, never made here
bool TDynamicObject::is_connected(TDynamicObject const *, CouplingSet const) const {
	return false;
}
bool TController::IsStop() const {
	return false;
}
bool TController::PutCommand(std::string, double, double, glm::dvec3 const *, TStopReason) {
	return false;
}
void TController::PutCommand(std::string const &, double, double, const TLocation &, TStopReason) {
	// no drivers here
}
Mtable::TTrainParameters const &TController::TrainTimetable() const {
	throw std::logic_error("no drivers here");
}
std::string const &TController::TrainName() const {
	static std::string const none;
	return none;
}
double TController::TrackObstacle() const {
	return 0.0;
}
int TController::StationCount() const {
	return 0;
}
int TController::StationIndex() const {
	return 0;
}
std::string Mtable::TTrainParameters::NextStop() const {
	return {};
}
double Mtable::TTrainParameters::seconds_until_departure(double const, double const) const {
	return 0.0;
}
Mtable::TMTableLine const &Mtable::TTrainParameters::TimeTableEntryAhead(int) const {
	throw std::logic_error("no timetables here");
}
