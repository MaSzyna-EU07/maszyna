/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "simulation/simulationsnapshot.h"

#include <map>
#include <optional>
#include <string>
#include <string_view>

// the scenario a simulation snapshot was taken in, with the trainsets the player chose before the start. the launcher of the simulator
// keeps those in the memory (global_settings::trainset_overrides), the separate launchers (Starter.exe, StarterNG) write a copy of
// the scenario with them, "$<scenario>.scn", over the one of the start before: without them the scenery loads with other vehicles
namespace simulation::snapshot {

struct scenario_state {
	std::string file; // in the folder of the sceneries
	std::string text; // of the file, its lines ended with LF
	std::map<int, std::string> trainsets; // those chosen in the launcher of the simulator, by the lines of the file they stand in for

	bool operator==(scenario_state const &) const = default;
};

// the entry "scenario" with the lines of the file, each a "line", and an entry "trainset <line of the file>" for each trainset
void set_scenario(document &Document, scenario_state const &State);
// none if the document has no scenario, as one written before it was kept, or if its file isn't a scenario in the folder of the
// sceneries, which is refused (refuse())
std::optional<scenario_state> read_scenario(document const &Document);

// whether the two are one scenario: a copy a launcher made is the same as what it's a copy of
bool same_scenario(std::string_view Left, std::string_view Right);
// the name of the copy of the scenario a launcher makes; that of a copy is its own
std::string scenario_copy(std::string_view File);

// called when the scenario (global_settings::SceneryFile) is about to load: keeps its text, as a launcher may write another copy while
// the simulation runs
void scenario_loading();
// what the snapshots taken in this run have of the scenario
scenario_state const &loaded_scenario();

// has the scenario load as it was for the snapshot: its own file when that is still the same, or else the copy a launcher makes, written
// with the text of the snapshot. sets the file and the trainsets of the settings. returns: what went wrong, empty if nothing did
std::string put_back_scenario(scenario_state const &State);

} // namespace simulation::snapshot
