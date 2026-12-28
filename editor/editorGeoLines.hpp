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

#include <numbers>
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
// itself comes as one line whose last point is its first. The same lines given in the same order come out the same.
// MostTurn [rad]: two lines whose directions at the point they meet in differ by more aren't joined. Only the lines given
// are seen, so where a third line of another kind ends at the point (a switch whose legs are of two kinds) the two given
// would be joined into a line that turns back; a limit of the turn keeps those apart. Without one any two are joined
std::vector<Feature> JoinLines(std::vector<Feature> const &Lines, double MostTurn = std::numbers::pi);

// areas as one closed outline: their rings one after another, joined by lines there and back, which neither add to its area nor
// change what's inside it by the even-odd rule. The holes go the other way round than the outer rings
std::vector<glm::dvec2> OneOutline(std::vector<std::vector<std::vector<glm::dvec2>>> const &Areas);

// places along a line the step apart, as near to it as makes them even; the first and the last are half of it from the ends, so
// lines going on from one another keep it. A line shorter than half the step has none
std::vector<glm::dvec2> PlacesAlong(std::vector<glm::dvec2> const &Line, double Step);

// how the rows of an area are turned [rad]: along the longer side of the smallest rectangle round its outer ring
double RowTurn(std::vector<glm::dvec2> const &Ring);

// the rows of an area, its rings each closed: straight lines turned as given, Between them, where they're inside it. They don't
// depend on where the area begins, so the rows of the parts it was cut into go on from one another
std::vector<std::vector<glm::dvec2>> RowsWithin(std::vector<std::vector<glm::dvec2>> const &Rings, double Turn, double Between);

// places of a clump round a point, about the step apart; the first of them is the point itself when it's the only one.
// Turn [rad]: how the clump is turned, so that not all of them look the same
std::vector<glm::dvec2> PlacesRound(glm::dvec2 const &Point, std::size_t Count, double Step, double Turn);

} // namespace geo_data
