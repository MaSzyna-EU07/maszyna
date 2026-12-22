/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the stand-ins of eventstubs.cpp for what the unit tests have of their own: the scene of the catenary (world/catenary_scene.cpp) with the
// models it puts into the scenery. they are in a file apart, because the linker takes a file of a library only when something in it is
// still missing: the unit tests leave this one out, eu07-package takes it

#include "stdafx.h"

#include "model/AnimModel.h"
#include "simulation/simulation.h"
#include "world/catenary_scene.h"

namespace simulation {
instance_table Instances; // NOSONAR simulation/simulation.h
} // namespace simulation

bool catenary_disconnector_switch(std::string const &, int) {
	return false;
}
