/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "editor/layout/layoutNetwork.hpp"

#include <optional>
#include <vector>

// The heights of the lines taken from their tracks, which another tool put at other heights (onto the terrain, say): the breaks of the grade
// line of a line which follow the heights measured along it.
namespace layout
{

// a height measured on the tracks of a line
struct height_sample
{
	double chainage{0.0}; // m along the line
	double elevation{0.0};

	bool operator==(height_sample const &) const = default;
};

// what the grade line of a line has to keep at one of its ends: the height of the node, and the grade along the line where another line goes
// on from there
struct height_end
{
	double elevation{0.0};
	std::optional<double> grade;
};

// the grade along the samples within the reach of the chainage, by the least squares; none with fewer than two of them apart
std::optional<double> grade_near(std::vector<height_sample> const &Samples, double const Chainage, double const Reach);

// the breaks of the grade line of a line of the length between the ends, with the vertical curves of its class, lying on the samples (by
// their chainage) within a few centimetres: none where no such line keeps the grades of the ends
std::optional<std::vector<grade_break>> follow_samples(std::vector<height_sample> const &Samples, double const Length, height_end const &Start, height_end const &End, norms::line_class const &Class);

// the same for a line too short to follow its samples, as between two turnouts: evenly between its ends where that keeps their grades, else
// one vertical curve or two, as gentle as the line has room for
std::optional<std::vector<grade_break>> between_ends(double Length, height_end const &Start, height_end const &End, norms::line_class const &Class);

} // namespace layout
