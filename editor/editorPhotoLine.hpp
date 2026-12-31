/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "editor/editorPhotoPlan.hpp"
#include "editor/layout/layoutCommands.hpp"

#include <glm/glm.hpp>

#include <optional>
#include <utility>
#include <vector>

// The line of a track seen on the aerial photo, between the turnouts at its ends: the plan of its points (editorPhotoPlan) led on into the
// tangents of these, its curves given radii and transitions which fit in between and go round the turnouts lying on the track, two curves
// the same way with hardly a straight between them made a compound one. The geometry alone, in the plan of the scenery in metres; laying it
// is editorPhotoLay's.
namespace photo_line
{

// an end of the line at a node of a turnout: where it is, and the way the line leaves it
struct entry
{
	glm::dvec2 position{0.0};
	glm::dvec2 out{0.0, 1.0};
};

// the turnouts lying on the track, each from its tip to its end
using stretches = std::vector<std::pair<glm::dvec2, glm::dvec2>>;

struct draft
{
	bool joined{false}; // the two turnouts face each other: nothing but a line from the one to the other
	glm::dvec2 start{0.0};
	glm::dvec2 end{0.0};
	std::vector<layout::vertex> vertices;
	std::vector<double> turns; // radians each of them turns
	std::vector<char> settled; // its curve touches the one beside it, or goes on beyond the end: its radius isn't rounded
};

draft draft_of(photo_plan::plan const &Plan, std::optional<entry> const &First, std::optional<entry> const &Last, stretches const &Turnouts);

// the radii and the transitions of the draft in round numbers, where that moves the line by no more than 4 cm
std::vector<layout::vertex> rounded(draft const &Draft);

// the cants of the curves for the speed in km/h, 60 mm of deficiency left; a compound curve has one all over
void cant(std::vector<layout::vertex> &Vertices, std::vector<char> const &Settled, double Speed);

// a curve with a cant holds one of the turnouts, or comes within 5 m of it
bool canted_at(std::vector<layout::vertex> const &Vertices, std::vector<double> const &Turns, stretches const &Turnouts);

} // namespace photo_line
