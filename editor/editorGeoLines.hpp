/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// The lines of the topographic database (editor/editorGeoData) made whole again. The database keeps a road, a track or a
// power line as a row of short objects, a new one wherever an attribute changes or another line meets it, and a rectangle
// cuts them further. What's laid from them is laid a line at a time, so the objects that are one line are joined here.

#include <string>
#include <string_view>
#include <vector>

#include "editor/editorGeoData.hpp"

namespace geo_data
{

// the value of a detail of an object, empty when it has none of the name
std::string_view DetailOf(Feature const &Of, std::string_view Name);

// the lines joined end to end where exactly two of them meet and they're of one kind and the same details; where three or
// more meet (a junction, a switch) none is joined, so a line ends there. The ends meet when they're the same point to the
// centimetre, as the ends of the objects of the database and of the pieces cut by a rectangle are. A line that closes on
// itself comes as one line whose last point is its first. The same lines given in the same order come out the same
std::vector<Feature> JoinLines(std::vector<Feature> const &Lines);

} // namespace geo_data
