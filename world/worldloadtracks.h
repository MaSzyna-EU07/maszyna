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
#include <cstdint>
#include <string>
#include <vector>

#include <glm/glm.hpp>

#include "world/NodeEntries.h"
#include "world/RoadPointReading.h"
#include "world/SweepReading.h"
#include "world/TrackPointDefinition.h"
#include "world/TrackReading.h"
#include "world/TractionReading.h"
#include "world/powerline_line.h"
#include "world/powerline_poleentry.h"
#include "world/worldload.h"

// the fields of the records of the tracks, the spans, the power sources, the sweeps, the points of the train protection, the points of the
// roads, the power lines and their poles (world/worldsourcetracks.h), the isolated circuits (world/worldsourcescenery.h) and the catenary (world/worldsourcecatenary.h) read for
// the load from records (world/worldload.h) into what the game's reader of each reads of its text: track_reading::Statement and the rest.
// the loader makes the object of it as it makes it of the text (state_serializer::LoadTrack() and the rest), so the rules of a type are
// written once. each reads the fields of the form of its record in their order, after the head of the node (ReadNodeHead()) where it has
// one, and gives false for a record it doesn't take (a form, a choice it doesn't know), which then goes the text way
namespace world_load {

// the head of a node: its ranges, and its name as the parser gives it (in lower case, none for none) and as it is written
struct NodeHead {
	double rangeMax{0.0};
	double rangeMin{0.0};
	std::string name;
	std::string written;
};
NodeHead ReadNodeHead(Fields &Values);

// Version: the layout of the record
bool ReadTrack(Fields &Values, std::uint32_t Form, std::uint32_t Version, track_reading::Statement &Output);
// Rope2: the ends of the second messenger as written, which the origin moves when the span is made (traction_tail_detail::Rope2Point()),
// where Output.tail.rope2set says
bool ReadTraction(Fields &Values, traction_reading::Statement &Output, std::array<glm::dvec3, 2> &Rope2);
// the mode is the word the game reads as one (recuperation, section), empty for a plain source
bool ReadPowerSource(Fields &Values, traction_reading::PowerSource &Output);
bool ReadSweep(Fields &Values, sweep_reading::Statement &Output);
// Problems: what can't be read, as ReadTrackPoint() tells it (an unknown system)
bool ReadTrackPoint(Fields &Values, TrackPointDefinition &Output, std::vector<std::string> &Problems);
// an isolated circuit: its name and its tracks, in lower case
bool ReadIsolated(Fields &Values, std::string &Name, std::vector<std::string> &Tracks);
// an entry of the catenary of the form (its kind): its words as catenary_scene_node() takes them from the text, from node to its end word,
// the ranges written as it writes them
bool ReadCatenary(Fields &Values, std::uint32_t Form, std::uint32_t Version, std::vector<std::string> &Tokens);
// a road: its axis and its entries, as node_entries::Read() reads them after the axis
bool ReadRoad(Fields &Values, track_reading::Path &Axis, std::vector<node_entries::Entry> &Entries);
// a junction: its centre as written and its entries, as node_entries::Read() reads them after the centre
bool ReadJunction(Fields &Values, glm::dvec3 &Centre, std::vector<node_entries::Entry> &Entries);
// a point of the roads of any kind (its form), as roadpoint_reading::Read() reads it
bool ReadRoadPoint(Fields &Values, roadpoint_reading::Statement &Output);
// a power line and a pole (world/worldsourcetracks.h) as powerline::ReadLine() and powerline::ReadPole() read them with no offset, and
// Error as they give it (the first part which fails, what is wrong with the whole), empty where they read it
bool ReadPowerLine(Fields &Values, powerline::LineDefinition &Output, std::string &Error);
bool ReadPowerPole(Fields &Values, powerline::PoleEntry &Output, std::string &Error);

} // namespace world_load
