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

#include <optional>
#include <string>
#include <vector>

// where the things without a name of their own stand, in a simulation snapshot. the snapshot names such a thing by its place in the
// table ("#12", reference()), which moves when another one is added to the scenery before it; where it stands stays
namespace simulation::snapshot {

struct thing_place {
	std::string kind; // what else the thing is known by: the kind of the track, the file of the model
	std::vector<double> points; // [m] the coordinates of its points, three for each: both ends of each way of a track, or where it stands
	std::vector<double> sizes; // what doesn't depend on where it is: the lengths of the ways [m], the angles of a model [degrees], the radius

	bool operator==(thing_place const &) const = default;
};

// how far apart the numbers of two places of the same thing can be
inline constexpr double place_tolerance{0.01};

// the entry has "kind", "points" and "sizes", the numbers of each in one text
void set_place(record &Entry, thing_place const &Place);
// the place the entry gives, none if it isn't one: a point without its three numbers, a number which isn't finite
std::optional<thing_place> read_place(record const &Entry);
// whether both are places of the same thing: the same kind, and all the numbers within place_tolerance
bool same_place(thing_place const &First, thing_place const &Second);

} // namespace simulation::snapshot
