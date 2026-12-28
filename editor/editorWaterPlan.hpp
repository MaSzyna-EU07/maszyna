/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// The ponds and the streams of the topographic database as bodies of water of the terrain: how high their surface lies, and how the
// ground is led under them and round them. The heightmap has the surface of the water where the water was, so a bed is dug under it.
// All of it in the plan of the scenery (x, z), metres

#include <optional>
#include <vector>

#include <glm/glm.hpp>

#include "scene/heightmapterrain.h"

namespace water_plan
{

double constexpr sampleStep{5.0}; // between the places of a stream its level is worked out at

// the line with places added so that none is further from the next than the step; its own points stay
std::vector<glm::dvec2> Sampled(std::vector<glm::dvec2> const &Line, double Step);

// the level of a pond from the heights of the ground on its shore and within it: near the lowest, whatever a dent or two
double PondLevel(std::vector<double> Ground);

// the level of a stream at each of its places from the heights of the ground there: a little under the ground, and never rising from
// its higher end to the lower one. First, Last: the level of the water it comes from or goes to, where that's known
std::vector<double> StreamLevels(std::vector<double> Ground, std::optional<double> First, std::optional<double> Last);

// the level of the water there is at a place, none where it's dry; the very end of a stream is in its water
std::optional<double> LevelAt(std::vector<heightmap::water_body> const &Water, glm::dvec2 const &Place);

// a body of water to be made: what the ground is led by
struct Plan
{
	std::vector<glm::dvec2> line; // of a stream: its axis; of a pond: its shore, not closed
	std::vector<std::vector<glm::dvec2>> islands; // of a pond: their shores, closed
	std::vector<double> levels; // of a stream, one for each point of the axis; of a pond one alone
	double half{0.0}; // of a stream: from the axis to the bank; a pond has 0
	double depth{1.0};
	double grid{2.0}; // the step of the ground: how near to the shore it can be led

	bool Stream() const { return half > 0.0; }
	bool OnIsland(glm::dvec2 const &Place) const;
	// one ring round the water and the islands in it: what's in it by the even-odd rule is the water without them
	std::vector<glm::dvec2> Wet() const;
	// how far from the line the ground is led
	double Reach() const;
	// the ground beside the water raised over its level, so it doesn't stand over a hollow; true: the height changed
	bool Raise(glm::dvec2 const &Place, float &Height) const;
	// the bed dug, and the bank of a stream sloped down to it; true: the height changed
	bool Dig(glm::dvec2 const &Place, float &Height) const;
	// the water itself; that of a stream goes a little into its banks, for the ground to cut its edge
	heightmap::water_body Body() const;

  private:
	struct Spot
	{
		double distance{0.0}; // from the bank or the shore, negative in the water
		double level{0.0};
	};
	Spot at(glm::dvec2 const &Place) const;
};

} // namespace water_plan
