/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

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
	struct model {
		std::vector<std::optional<float>> lights;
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
// takes the objects out of the scenery and deletes them; their events are deferred to the region, as the events of a region
// not loaded yet are. the isolated sections whose events or memory cell went are returned, to be bound again when the region
// loads anew
std::vector<TIsolated *> release(region_objects const &Objects, std::uint64_t LogicRegion);
// puts the kept state over the objects the region made when it loaded anew. returns: false if they don't match the state
bool restore(region_state const &State, region_objects const &Objects);

} // namespace simulation::region_release
