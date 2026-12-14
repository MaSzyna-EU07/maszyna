/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <glm/glm.hpp>

class TTrack;
class TTraction;
class TMemCell;
class TAnimModel;
class TEventLauncher;
class basic_event;
class sound_source;
class TIsolated;

// world.regions: a region of the logic which no vehicle has needed for a while is let go of. its objects are taken out of the
// scenery and deleted, and what the events changed of them is kept (region_state), as a simulation snapshot keeps it; when a
// vehicle comes near again, the region loads from the logic cache as it did the first time and gets its state back. a region is
// let go of only when nothing outside it points at its objects but the joins of the tracks and the wires at its edges, which
// are undone and made again as the first load of a region makes them (docs/world-format-eu07.md, section 13, step 3)
namespace simulation::region_release {

// the objects the statements of a region of the logic made, each kind in the order they were made
struct region_objects {
	std::vector<TTrack *> tracks;
	std::vector<TTraction *> traction;
	std::vector<TMemCell *> cells;
	std::vector<TAnimModel *> models;
	std::vector<sound_source *> sounds;
	std::vector<TEventLauncher *> launchers;
	std::vector<basic_event *> events;

	void append(region_objects const &Other);
	bool empty() const;
};

// the births of the objects of a region in their tables (table_births, utilities/Names.h), each kind in the order of region_objects: the
// objects a region let go of makes anew go back to the places of those in the tables (settle())
struct region_births {
	std::vector<std::uint64_t> tracks;
	std::vector<std::uint64_t> traction;
	std::vector<std::uint64_t> cells;
	std::vector<std::uint64_t> models;
	std::vector<std::uint64_t> sounds;
	std::vector<std::uint64_t> launchers;
	std::vector<std::uint64_t> events;

	void append(region_births const &Other);
};

// what the objects of a scenery loaded by regions count in the fingerprint of a snapshot: the objects by kind, and their names with
// their births summed, so that the order they're counted in doesn't matter. a region let go of keeps that of its objects, and a
// snapshot counts them while they're away as a session with them loaded does
struct region_tally {
	std::uint64_t tracks{0}; // those made on the run left out
	std::uint64_t switches{0};
	std::uint64_t cells{0};
	std::uint64_t events{0};
	std::uint64_t launchers{0};
	std::uint64_t names{0};

	void add(region_tally const &Other);
	void add_track(TTrack const &Track, std::uint64_t Birth);
	void add_cell(TMemCell const &Cell, std::uint64_t Birth);
	void add_event(basic_event const &Event, std::uint64_t Birth);
};

// what a region let go of keeps of its objects, each kind in the order of region_objects: what the events of a scenery change of
// them, as a simulation snapshot keeps it, and whether they're visible
struct region_state {
	struct track {
		int switchstate{-1}; // -1: not a switch
		double velocity{0.0};
		int damage{0};
		bool runthrough{false};
		bool refusaltold{false};
		bool splittold{false};
		bool visible{true};
	};
	struct cell {
		std::string text;
		double value1{0.0};
		double value2{0.0};
		bool sent{false};
		bool visible{true};
	};
	// a part of a model its events moved, where they left it
	struct pose {
		std::string part;
		int kinds{0}; // +1 the rotation, +2 the shift
		glm::vec3 angles{0.0f};
		glm::dvec3 shift{0.0};
	};
	struct model {
		std::vector<std::optional<float>> lights;
		std::vector<pose> poses;
		std::array<int, 4> skins{}; // the replaceable skins 1 to 4, as the texture events set them
		bool visible{true};
	};
	std::vector<track> tracks;
	std::vector<bool> traction; // visible
	std::vector<cell> cells;
	std::vector<model> models;
	std::vector<double> launchers; // their timers
};

// why the objects can't be let go of, for the log: what outside them points at them. empty when nothing does
std::string refusal(region_objects const &Objects);
// the state of the objects, to be kept while they're let go of
region_state keep(region_objects const &Objects);
// the births of the objects in their tables, to be kept while they're let go of
region_births births(region_objects const &Objects);
// what the objects count in the fingerprint of a snapshot, to be kept while they're let go of
region_tally tally(region_objects const &Objects, region_births const &Births);
// puts the objects made anew in place of objects let go of, whose births are given, where those were in their tables. call once
// what the load of a region does by the places in the tables (from the end of a table on) is done
void settle(region_objects const &Objects, region_births const &Births);
// takes the objects out of the scenery and deletes them; their events are deferred to the region, as the events of a region
// not loaded yet are. the isolated sections whose events or memory cell went are returned, to be bound again when the region
// loads anew
std::vector<TIsolated *> release(region_objects const &Objects, std::uint64_t LogicRegion);
// the step of release() for the vehicles gone for good (simulation::left_for_good()), which refusal() lets be: the axles of those on
// the tracks of the objects are taken off them, and their drivers forget the route they scanned if it has the tracks or the events
// of the objects, so nothing they keep points at what's deleted. returns: how many vehicles it took off the tracks
std::size_t detach_gone_vehicles(region_objects const &Objects);
// puts the kept state over the objects the region made when it loaded anew. returns: false if they don't match the state
bool restore(region_state const &State, region_objects const &Objects);

} // namespace simulation::region_release
