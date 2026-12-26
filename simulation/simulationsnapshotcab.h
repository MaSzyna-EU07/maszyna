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

// the lights and the radio of the cab of the player in a simulation snapshot, in the entry "player"
namespace simulation::snapshot {

void set_cab(record &Entry, cab_state const &State);
// Now with what the entry gives: a value it hasn't, as in a file written before the cab was kept, or one refused (refuse()) stays
cab_state read_cab(record const &Entry, cab_state Now);

} // namespace simulation::snapshot
