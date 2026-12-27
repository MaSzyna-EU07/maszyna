/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// what a point of the train protection along the track is, as the scenery gives it (world/TrackPoint.h puts it on its track):
//
// node <max> <min> <name> trackpoint <x> <y> <z> [track <name>] [facing along|against|both] [system <name>] [kind <kind>]
//     [memcell <name>] [signal <name>] [data <key> <value>]... [event <name>] [eventalong <name>] [eventagainst <name>]
//     [eventif any|read] [model <file> <skin> [offset <x> <y> <z>] [rotation <x> <y> <z>] [scale <x> <y> <z>] endmodel]
//     endtrackpoint
//
// - the point lies on the axis of a rail track where the place given meets it: on the track named, or on the nearest one
//   passing within kTrackPointReach of the place,
// - facing: which trains read it, those running towards the end of the path of the track (along), towards its start
//   (against), or both, the default,
// - system: the system of the train protection it belongs to (physics::AtpSystem), shp by default,
// - kind: what it is within its system, for a system of points of more kinds,
// - memcell: a cell the scenery switches the point by, read when a train runs over it (a signal ahead, a level crossing): its
//   text "off" switches the point off, "hide" switches it off and takes its model out of view,
// - signal: the signal the point belongs to, the one it stands before (the SHP resonator of a signal): the editor moves the point
//   with it,
// - data: the static data the point tells the trains, as the system takes it,
// - event, eventalong, eventagainst: the events run as a train runs over the point, whatever way it runs, towards the end of the
//   path, towards its start; the train is the one with a cab driven, whatever its facing and its train protection (eventif any,
//   the default) or one whose train protection read the point (eventif read),
// - model: a model put at the point, turned the way of the trains it faces as a signal is; its offset, rotation (degrees) and
//   scale are taken in that frame: x to the right of the trains, y up, z towards them

#pragma once

#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

#include "physics/atp.h"

class cParser;

// which trains read a point
enum class TrackPointFacing
{
	both,
	along, // those running towards the end of the path of the track (Point2)
	against // those running towards its start (Point1)
};

// the model put at a point
struct TrackPointModel
{
	std::string file;
	std::string skin{"none"};
	glm::dvec3 offset{0.0}; // [m], x to the right of the trains the point faces, y up, z towards them
	glm::dvec3 rotation{0.0}; // [degrees]
	glm::dvec3 scale{1.0};

	bool operator==(TrackPointModel const &) const = default;
};

struct TrackPointDefinition
{
	glm::dvec3 position{0.0}; // where the point lies, in world space
	std::string track; // the track it lies on; empty: the nearest one
	TrackPointFacing facing{TrackPointFacing::both};
	physics::AtpSystem system{physics::AtpSystem::shp};
	std::string kind;
	std::string memcell;
	std::string signal; // the signal it belongs to; empty for none
	std::vector<std::pair<std::string, std::string>> data;
	// the events run as a train runs over the point: whatever way it runs, towards the end of the path, towards its start
	std::string event;
	std::string eventAlong;
	std::string eventAgainst;
	bool eventIfRead{false}; // only for a train whose train protection read the point
	std::optional<TrackPointModel> model;

	bool operator==(TrackPointDefinition const &) const = default;
};

// [m] the farthest a point is from the axis of the track it's put on, when no track is named
double constexpr kTrackPointReach{1.0};

// the name of the facing in the scenery files; the facing of the name, none for a name of no facing
std::string_view TrackPointFacingName(TrackPointFacing const Facing);
std::optional<TrackPointFacing> TrackPointFacingNamed(std::string_view const Name);
// the point is read by a train which runs over it towards the end of the path of its track (Along), or towards its start
bool TrackPointReadBy(TrackPointFacing const Facing, bool const Along);

// the names of the events the point runs as a train runs over it towards the end of the path of its track (Along), or towards its
// start; whether the train protection of the train Read the point. none named: none
std::vector<std::string> TrackPointEvents(TrackPointDefinition const &Definition, bool const Along, bool const Read);

// the model of an SHP track resonator, placed as rezonator.inc of the scenery templates places it
TrackPointModel ShpResonatorModel();
// the model of an ETCS balise, in the middle of the track and down at the sleepers; the editor tilts it with the cant
TrackPointModel EtcsBaliseModel();

// reads a point from its scenery entry, which the input is at the place of, after the keyword of the node, up to and including
// the closing "endtrackpoint". what can't be read is told in Problems, a line each; the rest is read anyway
TrackPointDefinition ReadTrackPoint(cParser &Input, std::vector<std::string> &Problems);
// sets a property of a word (track, facing, system, kind, memcell, signal, event, eventalong, eventagainst, eventif) to the word read
// for it, in lower case as the parser gives it, as ReadTrackPoint() does; what it can't take is told in Problems
void SetTrackPointProperty(TrackPointDefinition &Definition, std::string_view const Property, std::string Word, std::vector<std::string> &Problems);
// sets a property of the model of a point (offset, rotation, scale) to the vector read for it
void SetTrackPointModelProperty(TrackPointModel &Model, std::string_view const Property, glm::dvec3 const &Value);
// the scenery entry of the point, from the keyword of the node up to the closing "endtrackpoint", the place given less Offset
std::string TrackPointText(TrackPointDefinition const &Definition, glm::dvec3 const &Offset = glm::dvec3{0.0});

// what the point tells a train running over it towards the end of the path of its track (Along) or towards its start
physics::AtpTelegram TrackPointTelegram(TrackPointDefinition const &Definition, std::string_view const Name, bool const Along);
