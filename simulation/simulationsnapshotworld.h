/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <glm/glm.hpp>

#include "simulation/simulationsnapshot.h"
#include "simulation/simulationsnapshotcab.h"

#include <chrono>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

class TDynamicObject;
class TTrain;
class TTrack;
class basic_event;
namespace bufferstop {
struct installation;
}

// the simulation snapshot of the running game: taken from the scenery as it is, and put over a scenery just loaded.
// the text of the file is in simulationsnapshot.h; the parts kept by a vehicle and by its driver are with those classes
// (TDynamicObject::snapshot_save() and the like, defined in simulationsnapshotvehicle.cpp and simulationsnapshotdriver.cpp)
namespace simulation::snapshot {

// the state of the simulation as a document
document capture();

// how putting a snapshot over the scenery went
struct apply_summary {
	int entries{0}; // put in place
	int skipped{0}; // of the snapshot, with nothing in the scenery to put them on
	std::vector<std::string> notes; // what went other than the snapshot has it, for the user to know of
	std::vector<std::string> remarks; // what was done on the way, for the log
	bool refused{false}; // the snapshot wasn't used at all
	bool changed{false}; // it was put over a scenery which has changed, but has everything the snapshot needs
};

// puts the state of the document over the scenery, which is expected to be loaded and initialized, with the simulation
// not yet running. what the snapshot doesn't hold stays as the scenery made it. where the scenery isn't what it was when the
// snapshot was taken, it's refused unless each track, vehicle and event it names is there, told by where it stands; Force has it put
// over the scenery all the same
apply_summary apply(document const &Document, bool Force = false);

// writes a snapshot of the simulation to the file. returns: true on success
bool save(std::string const &File);
// writes one to the folder of the snapshots (snapshotsdir of eu07.ini, "snapshots" by default), named after the scenery
// and the time of the simulation, with a number added if that file is there already; for the player, who asks for it
// with a key (the snapshotsave command), and is told on the screen where it went. the state is taken at once, and the file is
// written in the background: poll_saving() tells how it ended
void save_now();
// has the game saved as above in the next poll_saving(), for the windows of the interface, which are drawn in the middle of a frame
void ask_to_save();
// called in each drawn frame, paused or not: saves the game asked for, and tells the player once one is written
void poll_saving();
// the last game saved, for the window of the pause
struct saving_state {
	bool going_on{false}; // asked for, or being written
	bool failed{false}; // the last one couldn't be written
	std::optional<std::chrono::steady_clock::time_point> saved; // when the last one which could be was taken; none in this run yet
	int hour{0}; // of the clock of the simulation then
	int minute{0};
};
saving_state const &saving();
// called in each drawn frame which isn't paused, with its time by the clock of the player [s]: each few minutes (autosave of eu07.ini) the
// game saves itself to one of its three files (simulationautosave.h). not a game Joined over the network, which its server saves
void autosave(double Seconds, bool Joined);
// called when the simulator closes: saves the game to one of these files if it's worth it, and waits for all there is to write. Driving:
// left from the driving, not from the editor over it nor from a game joined over the network
void autosave_at_exit(bool Driving);
// has the game not saved then: the player chose what becomes of it
void leave_unsaved();
// waits for the saved game being written, before the game ends or a new one starts
void finish_saving();

// the snapshots asked for on the command line (parse_command_line()): one to load when the simulation starts, and the
// ones to write when its time comes
void request(command_line const &Requests);
// has a saved game loaded from the launcher, the way --load-snapshot does it: its scenario with its trainsets, its seed and its
// vehicle go to the settings, and the scenario is to load next. returns: false if it can't be, which errors.txt has the reasons of
bool request_saved_game(std::string const &File);
// called when the launcher is back, as the scenario of the saved game couldn't be loaded: another one doesn't get its state nor its trainsets
void forget_saved_game();
// whether the saved game asked for with request_saved_game() wasn't put over its scenery, which isn't what it was: the simulation
// stands at the start of the scenario, paused until the player says what to do (saved_game_answered())
bool saved_game_refused();
// whether it was put over its scenery although that has changed: paused too, until the player has read so
bool saved_game_scenery_changed();
void saved_game_answered();
// has the scenario of the snapshot to be loaded, if there's one and it keeps it, load with the trainsets it was taken with. Named: the
// file given on the command line stays, and the trainsets are put back only if it's the same scenario, not changed since; otherwise the
// scenario is the one of the snapshot, whatever became of its file (put_back_scenario())
void put_back_requested_scenario(bool Named);
// the seed the snapshot to be loaded was taken with, if there's one to load and it tells: the scenery loads the same
// way again only with the seed it was loaded with then
std::optional<std::uint32_t> requested_seed();
// the hours the timetables and the launchers of the scenery were moved by when the snapshot to be loaded was taken, if it tells: they
// have to be moved by the same now, the clock being put back to the time of the snapshot
std::optional<float> requested_time_offset();
// the vehicle the player was in when the snapshot to be loaded was taken, if it tells
std::string requested_player_vehicle();
// where the free camera starts: where it was when the snapshot to be loaded was taken, if it tells, or the first camera of the scenery
free_camera start_camera();
// whether the snapshot to be loaded was taken in a session which loaded the logic of the scenery whole, so this one has to as well
// (world.regions): its header names no regions. false when there's no snapshot to load
bool requested_whole_logic();
// the groups of regions of the logic the session the snapshot to be loaded was taken in loaded after its start, in the order it
// loaded them (world.regions, region_groups_text()); none when there's no snapshot to load or it was taken in a session loaded whole
std::vector<std::vector<std::uint64_t>> requested_region_groups();
// called when the simulation is about to start: loads the snapshot asked for
void start();
// whether the simulation goes on from a snapshot
bool loaded();
// called when the cab of a vehicle the player enters was made: the first one of the vehicle they were in when the snapshot loaded was
// taken gets its lights and its radio as they were, and the dimmer of the headlights goes back to Dimmer, where it was before the cab
// was made. they enter it in the first frame, after the snapshot is put over the scenery
void cab_made(TTrain &Cab, int Dimmer);
// called when the player gets into the cab of the vehicle: whether the AI goes on driving it, as it did when the snapshot loaded was
// taken. only for the first cab the player gets into after that
bool take_ai_driver(std::string_view Vehicle);
// called at the end of each frame of the simulation: writes the snapshots due
void update();
// with physics.fixedstep: while held, update() writes nothing, for the frames of the simulation of a drawn frame but its end
void hold(bool On);
// with physics.fixedstep: the time of the drawn frames not yet run in frames of the simulation at the end of the drawn frame just
// run, which the snapshots taken now keep (frame_leftover())
void frame_leftover_now(double Leftover);
// the leftover the snapshot loaded at the start kept, once, for the first drawn frame after it; none without one
std::optional<double> take_loaded_frame_leftover();

// names of the things of the scenery, as the entries of a snapshot give them (reference())
std::string track_reference(TTrack const *Track);
TTrack *find_track(std::string const &Reference);
// the track the buffer stop stands at the end of, nullptr if none has it (physics/bufferstop.h)
TTrack const *buffer_stop_track(bufferstop::installation const *Stop);
std::string vehicle_reference(TDynamicObject const *Vehicle);
TDynamicObject *find_vehicle(std::string const &Reference);
// an event is named by its name and, among the events sharing that name, its place
int event_sibling(basic_event const *Event);
basic_event *find_event(std::string const &Name, int Sibling);
// the order for the drivers of road vehicles of that name which stands at that place on a lane, nullptr if there's none anymore
basic_event *find_road_order(std::string_view Name, glm::dvec3 const &Location);

} // namespace simulation::snapshot
