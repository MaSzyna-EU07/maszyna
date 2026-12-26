/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// The overhead power lines of the topographic database (the layer SULN_L of editor/editorGeoData) as lines to lay, with
// where their poles would stand. The database has the lines of the medium, the high and the highest voltage; it has none
// of the low voltage. It draws a line for a map: its points are where the line bends, not where its poles stand, so the
// poles are worked out here, at the bends and evenly between them.
// Nothing here knows the scenery: the points stay in PUWG 1992, east and north.

#include <optional>
#include <string_view>
#include <vector>

#include <glm/glm.hpp>

#include "editor/editorGeoData.hpp"

namespace power_data
{

enum class Voltage
{
	medium, // SN, 15 and 20 kV
	high, // WN, 110 kV
	highest // NN, 220 and 400 kV
};

// the voltage of a kind of line of the database (linia elektroenergetyczna średniego napięcia), none for another kind
std::optional<Voltage> VoltageOf(std::string_view Kind);
// m, a span to start from where nothing better is known: 100 for the medium voltage, 300 for the high, 400 for the highest.
// These are round numbers of the usual order, not taken from a line
double UsualSpan(Voltage Of);

struct Line
{
	Voltage voltage{Voltage::medium};
	std::vector<glm::dvec2> points; // east, north: where it begins, bends and ends
};

// the lines of the database joined end to end; one of a kind which isn't a power line is passed
std::vector<Line> LinesOf(std::vector<geo_data::Feature> const &Lines);

// where the poles of the line stand: at its ends, at each of its points where it turns by more than a degree, and between
// those evenly, no farther apart than Span. A point where the line goes straight on isn't a pole. Empty for a line of
// fewer than two points or a span shorter than a metre
std::vector<glm::dvec2> Poles(Line const &Of, double Span);

} // namespace power_data
