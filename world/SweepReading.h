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
#include <string>
#include <string_view>
#include <vector>

#include <glm/glm.hpp>

#include "world/TrackReading.h"

class cParser;

// the reading of a sweep (node ... sweep ... endsweep, world/Sweep.h) after the header of its node, as sweep_node::import_from() reads
// it: the words, with nothing made of them. the loader lays the sweep out of what is read, and the check of the records of the world
// source (world/worldsourcechecks.cpp) reads a statement the same way, so the two can't read it otherwise
namespace sweep_reading {

// the names of the anchors, in the order of their numbers; a name there isn't is the origin
inline constexpr std::array<std::string_view, 5> SideAnchors{"origin", "near", "far", "centre", "point"};
inline constexpr std::array<std::string_view, 5> HeightAnchors{"origin", "bottom", "top", "edge", "point"};

struct Statement {
	std::string model;
	std::string skin;
	bool bend{true};
	double step{0.0};
	double from{0.0};
	double to{-1.0};
	double lateral{0.0};
	double height{0.0};
	bool alongX{false};
	bool flip{false};
	bool mirror{false};
	bool tilt{false};
	bool face{true};
	bool widen{false};
	bool platform{false};
	std::vector<std::string> parameters;
	int sideAnchor{0};
	int heightAnchor{0};
	glm::dvec3 point{0.0};
	glm::dvec3 scale{1.0};
	// as written, before the origin and the placement (segment_data::place())
	std::vector<track_reading::Path> pieces;
	// the words the loader passes over, which it logs as unknown properties
	std::vector<std::string> unknown;

	bool operator==(Statement const &) const = default;
};

// sets the property given by its name alone (flip, mirror, tilt, noface, widen, platform); false for another
bool SetFlag(std::string_view const Property, Statement &Output);

// reads the sweep up to its endsweep. false where the words end before it
bool Read(cParser &Input, Statement &Output);

} // namespace sweep_reading
