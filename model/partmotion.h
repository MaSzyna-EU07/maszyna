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

// where a part of a model instance the events of the scenery animate is (TAnimContainer): its rotation and its shift, what each goes
// to and how fast. kept in the snapshots of the simulation
struct part_motion {
	int kinds{0}; // what's set on the submodel: +1 the rotation, +2 the shift
	glm::vec3 angles{0.f}; // degrees
	glm::vec3 angles_to{0.f};
	double turn_speed{0.0}; // degrees per second, 0 once it's there. a negative one keeps the whole turns
	glm::dvec3 shift{0.0}; // metres
	glm::dvec3 shift_to{0.0};
	double shift_speed{0.0}; // metres per second, 0 once it's there

	bool operator==(part_motion const &) const = default;
};
