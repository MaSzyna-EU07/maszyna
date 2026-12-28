/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "vehicle/blackbox.h"
#include "vehicle/blackboxfile.h"

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

class TDynamicObject;
namespace derailment {
struct notice;
}
class TTrack;
class TMemCell;
class basic_event;
enum class user_command;

namespace simulation {

// the black box of the session (see docs/blackbox_doc.md): written along with the physics logs, in driver mode,
// from the moment the scenario is loaded until the simulator closes or the editor is entered. the tapes of the user's
// vehicles, with the physics logs off, go on after the editor until the simulator closes
class blackbox_recorder {
public:
	// starts the recording once the scenario is ready, if it is to be made, then records what is due.
	// Deltatime: simulation time passed since the last call
	void update(double Deltatime);
	// writes the end of the recording and closes the file. a recording closed isn't started again; its tapes go on
	void close();

	// what happens between the looks, from wherever it happens; the cabs may run on threads of their own.
	// nothing is written unless the recording runs
	void command(TDynamicObject const *Vehicle, user_command Command, int Action, double Param1, double Param2);
	void driver_changed(TDynamicObject const *Vehicle, bool Ai);
	// Event: the one telling the aspect of the signal
	void signal_passed(TDynamicObject const *Vehicle, basic_event const &Event, double Speed1, double Speed2, double Trainspeed, double Overrun, std::uint8_t Flags);
	void vehicle_removed(TDynamicObject const *Vehicle);
	// world.regions: the tracks and the memory cells of a region let go of are about to be deleted. their switches and signals keep
	// their numbers, with nothing more recorded of them
	void scenery_released(std::unordered_set<TTrack const *> const &Tracks, std::unordered_set<TMemCell const *> const &Cells);
	// the vehicle derailed, by any model: the derailment record as it happens
	void derailed(TDynamicObject const *Vehicle, derailment::notice const &Notice);
	// a train at a station of its timetable; the time and the vehicle are filled in here
	void station(TDynamicObject const *Vehicle, blackbox::station_event Station);
	// a train told to sound the horn (W6), at Position
	void horn_requested(TDynamicObject const *Vehicle, double Duration, double Tone, glm::dvec3 const &Position);
	// where the user looks from, every frame; written when it changes, at most twice a second. Owner: the vehicle the
	// camera goes with; the time and its number are filled in here
	void camera(blackbox::camera_state const &Camera, TDynamicObject const *Owner);

private:
	struct coupler_entry {
		TDynamicObject const *other{nullptr};
		int other_side{0};
		int flags{0};
	};
	struct vehicle_entry {
		std::uint32_t id{blackbox::no_vehicle};
		blackbox::vehicle_state last; // as listed last
		bool listed{false};
		std::array<coupler_entry, 2> couplers; // as seen last
		bool couplers_known{false};
		// off the track: 0 not, 1 written as leaving it, 2 written as at rest
		int derailment{0};
		// its derailment written (phase 2), while it's off the rails
		bool derailed{false};
	};
	struct switch_entry {
		TTrack *track{nullptr};
		std::uint32_t index{0};
		int state{-1};
	};
	struct signal_entry {
		TMemCell const *cell{nullptr};
		glm::dvec3 location{0.0};
		float speed1{0.0f};
		float speed2{0.0f};
		std::string command;
		bool known{false};
	};
	// where the user was at the last look
	struct user_entry {
		std::uint32_t vehicle{blackbox::no_vehicle};
		bool in_cab{false};
		std::int8_t cab{0};
		bool known{false};
	};
	// the timetable written last
	struct timetable_entry {
		std::string train;
		TDynamicObject const *vehicle{nullptr}; // the user's vehicle at the last look at the timetable
		int stations{0};
	};
	struct camera_entry {
		blackbox::camera_state given; // as given last
		TDynamicObject const *owner{nullptr};
		blackbox::camera_state written; // as written last
		bool known{false};
		bool wrote{false};
		double due{0.0};
	};
	// how long the looks around take, told in the log when the recording ends
	struct look_times {
		std::chrono::steady_clock::duration total{};
		std::chrono::steady_clock::duration longest{};
		int count{0};
	};

	void open();
	void write_map();
	void write_tracks();
	void write_signals();
	void write_stop_points();
	static std::vector<std::pair<glm::dvec3, float>> stop_point_headings();
	void write_cab();
	// with the physics logs off, the line of the log of the driver the user is with, to its log, physicslog/<vehicle>.dat,
	// as the physics logs would have it. a driver's log is begun at the first line given for that driver, and goes on
	// while the user looks around outside or is in another vehicle of that driver; back with it, after the gap
	void keep_tape_line();
	// the clock, the user's vehicle, the vehicles, the switches and the signals
	void look_around(bool Keyframe);
	void look_at_vehicles(bool Keyframe);
	void look_at_switches();
	void look_at_signals();
	// the couplers of every vehicle against the last look: those coupled at the first look, then the changes
	void look_at_couplers();
	void look_at_coupler(TDynamicObject const &Vehicle, vehicle_entry &Entry, int Side);
	// the vehicles leaving the track and coming to rest off it (physics.derailment new)
	void look_at_derailments();
	// the derailment record of the vehicle as it derailed (phase 2), once
	void write_derailed(TDynamicObject const *Vehicle, derailment::notice const &Notice);
	void write_camera();
	// the timetable of the train the user is in, written again when it is another one; none isn't written
	void look_at_timetable(TDynamicObject const &Vehicle, std::uint32_t Id);
	// what is known of the vehicle, its number given (and the vehicle written) on first sight
	vehicle_entry &entry_of(TDynamicObject const *Vehicle);
	// number of the vehicle, given (and the vehicle written) on first sight
	std::uint32_t vehicle_id(TDynamicObject const *Vehicle);
	// the number of a vehicle still on the scenery, no_vehicle for none or one taken off it
	std::uint32_t known_id(TDynamicObject const *Vehicle);
	// the number of the signal whose aspect the memory cell tells, no_signal for one which isn't on the map
	std::uint32_t signal_of(TMemCell const *Cell) const;

	std::mutex m_mutex;
	blackbox::file_output m_output;
	std::unique_ptr<blackbox::writer> m_writer;
	bool m_started{false}; // tried to start, made or not
	bool m_taping{false}; // the recording was to be made: its tapes are kept from then on, the file made or not, closed or not
	double m_time{0.0};
	double m_cabdue{0.0};
	double m_tapedue{0.0};
	// the names of the logs begun by the recording
	std::set<std::string, std::less<>> m_tapes;
	double m_lookdue{0.0};
	double m_keyframedue{0.0};
	std::unordered_map<TDynamicObject const *, vehicle_entry> m_vehicles;
	// the vehicles of the current look, in their order, with their entries: each looked up once in a look, and emptied
	// when the look ends
	std::vector<std::pair<TDynamicObject *, vehicle_entry *>> m_looked;
	std::uint32_t m_nextvehicle{1};
	std::vector<switch_entry> m_switches;
	std::vector<signal_entry> m_signals;
	user_entry m_user;
	timetable_entry m_timetable;
	camera_entry m_camera;
	look_times m_looktimes;
};

extern blackbox_recorder Blackbox;

} // namespace simulation
