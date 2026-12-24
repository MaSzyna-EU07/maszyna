/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "model/partmotion.h"
#include "simulation/simulationsnapshot.h"

#include <array>
#include <optional>
#include <string>
#include <vector>

// what the events of a scenery changed of an instance of a model, in a simulation snapshot: the entry "modelstate" of the model, only
// for a model with something changed, so a snapshot of a scenery where nothing was is as it was before this was kept
namespace simulation::snapshot {

struct model_part {
	std::string name; // of the submodel
	part_motion motion;

	bool operator==(model_part const &) const = default;
};

struct model_state {
	std::vector<model_part> parts; // the parts away from their rest or on the move
	std::array<std::optional<std::string>, 4> skins; // the replacable skins 1 to 4 changed, by the names of their materials; an empty name for none

	bool empty() const;
	bool operator==(model_state const &) const = default;
};

// the entry has "parts <count>", for each of them "part<n>" its name and "part<n>motion" its fifteen numbers (part_motion, in the
// order of its members), and "skin<n>" for each skin changed
void set_model_state(record &Entry, model_state const &State);
// the state the entry gives. a part without a name, or whose motion isn't one, is refused (refuse()) and left out
model_state read_model_state(record const &Entry);

} // namespace simulation::snapshot
