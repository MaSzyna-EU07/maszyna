/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// The roadways of the topographic database (the layer SKJZ_L of editor/editorGeoData) as roads to lay: the axis of each
// roadway with what the road tool needs to know of it. The database gives the class of a road and what its surface is made
// of for every roadway, the width of the surface for about half of them, and neither the lanes nor the speed.
// Nothing here knows the scenery: the points stay in PUWG 1992, east and north.

#include <string>
#include <string_view>
#include <vector>

#include <glm/glm.hpp>

#include "editor/editorGeoData.hpp"

namespace road_data
{

struct Road
{
	std::string roadClass; // as the database names it: droga lokalna
	std::string number; // of the road, empty where it has none
	std::string material; // of the surface, as the database names it: masa bitumiczna
	bool paved{true}; // false for bare ground, gravel and crushed stone
	double width{0.0}; // m, of the surface: the database's, or the usual one of the class where it gives none
	bool widthKnown{false}; // the width is the database's
	int lanes{2}; // of both directions together: one where the surface is too narrow for two vehicles to pass
	bool raised{false}; // runs over the ground, on a bridge or a viaduct
	std::vector<glm::dvec2> axis; // east, north
};

// whether a surface of the material is a paved one
bool Paved(std::string_view Material);
// m, the width of the surface of a road of the class where the database gives none: two lanes of 3.5 m for the main and
// faster ones, of 3.0 for a collecting one, 2.75 a local and 2.5 an access one, one lane of 3.5 m for an internal road,
// 3.0 m for any road that isn't paved. These are widths to start from, chosen here; they aren't taken from the rules of
// building roads
double UsualWidth(std::string_view RoadClass, bool IsPaved);

// the roadways joined into roads; one without a class (cut out of a file of another layer) is passed
std::vector<Road> RoadsOf(std::vector<geo_data::Feature> const &Roadways);

} // namespace road_data
