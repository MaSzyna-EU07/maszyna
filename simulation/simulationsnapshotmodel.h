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

// a turntable or a traverser: the entry "turntable" of its track, which goes by a model
struct turntable_state {
	bool locked{true}; // joined to the tracks it stands at; let go of to turn otherwise
	double velocity{-1.0}; // the speed limit on it, which the game sets as it's let go of and locked
	// where its track lies: turned by degrees and shifted by metres. it follows the model, but in a part of the scenery not drawn yet only as
	// it's locked
	float angle{0.f};
	glm::dvec3 shift{0.0};
	std::vector<model_part> parts; // of its model, as in model_state

	bool operator==(turntable_state const &) const = default;
};

// the entry has "state" (0 locked, 1 let go of, as the events set them), "velocity", "lies" (the angle and the shift, four numbers) and the
// parts as above
void set_turntable_state(record &Entry, turntable_state const &State);
// returns: empty for an entry without one of them, or with one no turntable has, which is refused (refuse())
std::optional<turntable_state> read_turntable_state(record const &Entry);

} // namespace simulation::snapshot
