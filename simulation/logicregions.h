/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <glm/glm.hpp>

#include <cstdint>
#include <string>
#include <vector>

class TDynamicObject;

namespace simulation {

// the regions of the logic (docs/world-format-eu07.md, sections 5 and 13, step 3): the tiles of level 10 of the plane body, 8192 m,
// the logic is to be loaded by. what the loaded scenery gives them: the tracks and memory cells of each, the tracks joined across
// their edges, the regions the events reach, and the share of the tracks in the regions around the vehicles. with world.binary, for
// the memory report; empty otherwise
std::string logic_regions_report();
// the region of the logic a point of the world is in. on a scenery put onto a body (world.planet) that of the point of the scenery the
// placement puts there, as the regions are tiles of its plane; the point's own x and z otherwise
std::uint64_t LogicRegionOf( glm::dvec3 const &Point );
// the regions around the vehicles which keep regions loaded (keeps_regions()): the region of each and the eight around it, sorted.
// what a load by regions starts with, and what it loads as they go
std::vector<std::uint64_t> regions_around_vehicles();
// the same regions around a point of the world as around a vehicle standing there, sorted
std::vector<std::uint64_t> RegionsAround( glm::dvec3 const &Point );
// whether the vehicle keeps the regions around it loaded: it has a driver (AI or the player's), or it moves. a vehicle of a consist
// standing with no driver doesn't: it comes with the region of its track (the first step of the levels of detail of the physics,
// docs/physics-country-scale.md, the level "asleep"). a vehicle gone for good (left_for_good()) doesn't either
bool keeps_regions( TDynamicObject const &Vehicle );
// whether the vehicle left the simulation for good: taken off the tracks (it drove onto a portal, or the snapshot put over the scenery
// has it removed) and not one of the cars a road spawn point puts on the road again. it stays on the list of the vehicles till the
// end (vehicle_table::erase_disabled()), with its axles on the tracks it was last on, and doesn't drive again
bool left_for_good( TDynamicObject const &Vehicle );

} // simulation
