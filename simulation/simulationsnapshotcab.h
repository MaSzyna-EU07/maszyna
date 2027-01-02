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
#include "vehicle/cabstate.h"

#include <glm/glm.hpp>

#include <optional>
#include <string_view>

// where the player was in a simulation snapshot: the lights and the radio of the cab and the measurement of the length of
// the train, in the entry "player", and who drove the vehicle;
// without a vehicle, the free camera, in the entry "camera"
namespace simulation::snapshot {

void set_cab(record &Entry, cab_state const &State);
// Now with what the entry gives: a value it hasn't, as in a file written before the cab was kept, or one refused (refuse()) stays
cab_state read_cab(record const &Entry, cab_state Now);
// whether the AI drove the vehicle of the name when the snapshot was taken: its entry "driver" says so. not without one, nor with one
// which doesn't tell
bool driven_by_ai(document const &Document, std::string_view Vehicle);
// whether an AI driver can be made from the entry "driver" alone, for a vehicle the scenery has nobody in: it says that the AI drives,
// with which orders, which of them the driver is on, and with which flags. one with any of them missing or damaged makes none: it would
// be a driver who does something else than the one of the snapshot did
bool makes_ai_driver(record const &Entry);

struct free_camera {
	glm::dvec3 position{0.0}; // [m]
	glm::vec3 angle{0.f}; // pitch, yaw, roll [radians]

	bool operator==(free_camera const &) const = default;
};

void set_free_camera(record &Entry, free_camera const &Camera);
// the free camera of the snapshot. none in one taken with the player in a vehicle or written before the camera was kept, nor when a
// number of it is missing or refused (refuse()): half of a place is none
std::optional<free_camera> read_free_camera(document const &Document);

} // namespace simulation::snapshot
