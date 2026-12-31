/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "vehicle/derailmotion.h"

#include <vector>

namespace vehicle_dynamic {

// the ground of the scenery within the rectangle (x, z) of the plan (world_geometry::plan_point): its terrain and the other opaque
// geometry of its sections, not the models nor the beds of the tracks
std::vector<derail_motion::mesh_ground::triangle> SceneryGround( glm::dvec2 const &Min, glm::dvec2 const &Max );

} // namespace vehicle_dynamic
