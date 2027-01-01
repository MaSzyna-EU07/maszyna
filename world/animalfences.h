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
#include <span>
#include <string>
#include <string_view>

#include <glm/glm.hpp>

// the fences in the way of the animals the game puts at the tracks (world/deer.cpp): a deer or a wild boar doesn't run through one
namespace animal_fences {

// half of the room an animal takes as it runs, to each side of its way and past the end of it [m]
inline constexpr double Halfroom{0.6};

// whether the model of this name (with its folder, in any case, with either slash) is a fence, a wall, a hedge or a noise screen
bool IsFence(std::string_view Name);

// whether a triangle seen from above (x and z) comes nearer than Halfroom to the way, a row of points: a fence stands upright, so
// its triangles seen from above are lines along it
bool InTheWay(std::span<glm::dvec2 const> Way, std::array<glm::dvec2, 3> const &Triangle);

// the name of the model of a fence of the scenery which stands in the way, empty for none. the points of the way are in the plan
// (world_geometry::plan_point)
std::string Find(std::span<glm::dvec3 const> Way);

} // namespace animal_fences
