/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// Power lines: how a line runs from pole to pole, whatever draws or edits it: which fixing of the next pole each conductor goes
// on to, where the conductors of a pole changed go with it, how high they have to be over the ground and where a line of
// towers needs a tension tower.

#include "world/powerline_catalog.h"
#include "world/powerline_line.h"

#include <optional>
#include <vector>

#include <glm/glm.hpp>

namespace powerline
{

// a pole a line goes over: its fixings in the axes of the scenery, in the order of its model
struct RunPole
{
	LatticePole const *tower{nullptr}; // its entry in the catalogue, when it's a tower
	std::vector<glm::dvec3> fixings;
};

// a conductor of a span: from its fixing on one pole to the one it goes on to at the next
struct SpanEnd
{
	glm::dvec3 from{0.0};
	glm::dvec3 to{0.0};
	bool earth{false}; // an earth wire
};

// the conductors of the span between the poles, one a fixing of From: to the fixing nearest to it, between two towers to the
// one of the same phase or earth wire. None when the poles don't carry the same conductors
std::vector<SpanEnd> SpanEnds(RunPole const &From, RunPole const &To);

// where the conductor hung at Point of the first pole goes on to; Ends: some
glm::dvec3 GoesOnTo(std::vector<SpanEnd> const &Ends, glm::dvec3 const &Point);

// where the conductor hung at Point goes when the tower is changed or turned: to the fixing which has the place in Now that
// its own had Before. The nearest one isn't it, as a phase or a wire of a bundle can come nearer to the fixing of another.
// nullopt when the pole isn't a tower, or hasn't as many fixings as before
std::optional<glm::dvec3> FollowedFixing(std::vector<glm::dvec3> const &Before, RunPole const &Now, glm::dvec3 const &Point);

// whether the conductor hung at Point of the pole is an earth wire of a tower
bool IsEarthWire(RunPole const &Pole, glm::dvec3 const &Point);

// m, the least height of the conductor over the ground, by the voltage of its Tower (none: by the kind of the conductor)
double GroundClearance(Catalog const &Catalogue, Conductor const &Wire, LatticePole const *Tower);

// a span too low over the ground
struct LowSpan
{
	double length{0.0}; // m, level
	double height{0.0}; // m, of its conductor over the ground at its lowest
};

// the lowest of the spans of the last tension section of the Line which hang under Least (m over the ground) once a span of the
// Next length (m) goes on in that section, and didn't before: the ruling span of the section changes, and with it the sag of
// them all. Ground: the height of the ground at each point of the line. Looked at at Temperature (C) and under the ice (WireStates())
std::optional<LowSpan> LoweredSpan(LineDefinition const &Line, std::vector<double> const &Ground, double Next, double Temperature, double Least);

// degrees, how much a line turns at a point of it, in plan: 0 straight on
double TurnOf(glm::dvec3 const &Back, glm::dvec3 const &At, glm::dvec3 const &Next);

// degrees, the least turn a line makes At a pole on its way to Next from one of the Backs; none when it comes from nowhere
std::optional<double> LeastTurn(std::vector<glm::dvec3> const &Backs, glm::dvec3 const &At, glm::dvec3 const &Next);

// whether the tower only holds the conductors up where they should be tied off, and the catalogue has tension towers of its
// voltage; Turn: that of the line at the tower, none where the line starts or ends there
bool WantsTensionTower(Catalog const &Catalogue, LatticePole const &Tower, std::optional<double> Turn);

} // namespace powerline
