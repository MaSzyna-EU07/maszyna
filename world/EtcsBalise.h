/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// what a balise group of the ETCS transmits, as the scenery gives it in the data of its trackpoint (world/TrackPointDefinition.h).
// one description for the editor which writes it and the track side which reads it (vehicle/etcstrackside.h), after the packets
// of UNISIG SUBSET-026 chapter 7 a scenery needs:
//
//   kind signal, or a signal the point belongs to   the movement authority of the route the signal opens (packets 12, 21, 27),
//                                                   "stop if in staff responsible" at a signal at stop (137)
//   data release <km/h>, data overlap <m>           the release speed and the overlap of that authority (15 km/h, 50 m)
//   data level 0|1|2|shp, data distance <m>,        a level transition order (41), the session with the radio block centre (42)
//   data rbc <id>
//   data condition <kind>:<from m>:<length m>[:v]   a track condition (39, 40, 67, 68), the value of those which take one
//   data tsr <km/h>:<from m>:<length m>             a temporary speed restriction (65)
//   data mode os|sh:<from m>:<length m>[:<km/h>]    a mode profile (80): on sight or shunting
//   data text "<text>"                              a text message (72), shown as the train passes the group
//
// the distances are from the balise group, the way the trains it faces run. a condition, a restriction, a mode area and a text
// may come more than once.
//
// a group with a memory cell (memcell) is switchable, as a group of an encoder (LEU) or a temporary one is: a key with a variant,
// "data tsr@works 40:500:300", is sent only while the text of the cell is the name of the variant (works), besides the keys
// without one, which are always sent. the variant adds its conditions, restrictions and mode areas to those always sent and
// gives its level order and text instead of theirs; the authority of a signal isn't a part of a variant. a cell with the text
// "off" switches the point off: no train reads it (physics::Atp::Read()).
//
// a variant named route:<track>, "data condition@route:t_2 platform:300:250:2", is sent as the route set ahead of the group runs
// over the track named (as an encoder at an entry signal sends what the route set leads to), whatever the cell: the platforms of
// the track the train is let into, say. the variants of all the tracks the route runs over are sent, in their order

#pragma once

#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "physics/etcs/etcstypes.h"

struct TrackPointDefinition;

struct EtcsBaliseLevelOrder
{
	physics::EtcsLevel level{physics::EtcsLevel::level1};
	double distance{300.0}; // [m] to the border
	int rbc{1}; // of level 2
};

struct EtcsBaliseContent
{
	bool authority{false}; // of the route ahead: a group at a signal
	double releaseSpeed{15.0};
	double overlap{50.0};
	std::optional<EtcsBaliseLevelOrder> levelOrder;
	std::vector<physics::EtcsTrackCondition> conditions;
	std::vector<physics::EtcsSpeedRestriction> restrictions;
	std::vector<physics::EtcsModeArea> modeAreas;
	std::string text;
};

// what the group transmits while its cell selects the Variant (none: only what is always sent), read from its point; what
// doesn't belong to the ETCS is left out
EtcsBaliseContent ReadEtcsBalise(TrackPointDefinition const &Point, std::string_view const Variant = {});
// what the group transmits with the variants given in force: of its cell, of the route
EtcsBaliseContent ReadEtcsBalise(TrackPointDefinition const &Point, std::vector<std::string> const &Variants);
// the track a variant of the route is sent for; empty for a variant of the cell
std::string_view EtcsRouteVariantTrack(std::string_view const Variant);
// the name of the variant sent as the route runs over the track
std::string EtcsRouteVariant(std::string_view const Track);
// the entries of the variant alone, as the editor edits them; none: those always sent
EtcsBaliseContent ReadEtcsBaliseVariant(TrackPointDefinition const &Point, std::string_view const Variant);
// the names of the variants the data of the point has, as they come first
std::vector<std::string> EtcsBaliseVariants(TrackPointDefinition const &Point);
// the content written into the point as the variant given (none: what is always sent, with the kind of the point), the data of
// other keys and of the other variants kept
void WriteEtcsBalise(EtcsBaliseContent const &Content, TrackPointDefinition &Point, std::string_view const Variant = {});
// all the entries of the variant taken out of the data of the point
void RemoveEtcsBaliseVariant(TrackPointDefinition &Point, std::string_view const Variant);

// the names of the track conditions in the scenery files, and the conditions of the names
std::string_view EtcsTrackConditionName(physics::EtcsTrackConditionKind const Kind);
std::optional<physics::EtcsTrackConditionKind> EtcsTrackConditionNamed(std::string_view const Name);
// the conditions which take a value: the traction system, the current [A], the side of a platform
bool EtcsTrackConditionValued(physics::EtcsTrackConditionKind const Kind);
