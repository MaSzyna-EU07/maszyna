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
#include <vector>

#include "model/vertex.h"

// the longest step along and across an uneven road, so its surface, its sides and its markings follow its waves alike. with
// markings (Marked) an eighth of the waves (Wave, metres), so no point of one lies off the other by more than about a sixteenth of
// the height of the waves, less than the lift of the markings; but none shorter than 0.125 m, as the surface is split both ways and
// its vertices grow with 1/step²: on waves under 1 m the markings may lie off the surface a little more than their lift. without
// markings a step twice as long is enough, at a quarter of the vertices (most dirt roads have no markings), and none shorter than
// 0.25 m. Rough 0: an even road, 0
double RoadRoughStep(double Rough, double Wave, bool Marked);
// a stripe of the hatching of a painted median, from the edge of one roadway (Start: the two corners of its end there) to the
// other (End), put down in pieces no longer than Step both across the median and across the width of the stripe, so that on an
// uneven road it follows the noise as the surface does. Step 0: in one piece
void RoadHatchStripe(std::vector<world_vertex> &Lines, std::array<world_vertex, 2> const &Start, std::array<world_vertex, 2> const &End, double Step);
