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
#include <string>
#include <vector>

namespace simulation {

// the regions of the logic (docs/world-format-eu07.md, sections 5 and 13, step 3): the tiles of level 10 of the plane body, 8192 m,
// the logic is to be loaded by. what the loaded scenery gives them: the tracks and memory cells of each, the tracks joined across
// their edges, the regions the events reach, and the share of the tracks in the regions around the vehicles. with world.binary, for
// the memory report; empty otherwise
std::string logic_regions_report();
// the regions around the vehicles: the region of each and the eight around it, sorted. what a load by regions starts with
std::vector<std::uint64_t> regions_around_vehicles();

} // simulation
