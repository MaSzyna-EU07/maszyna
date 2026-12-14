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
//   data release <km/h>, data overlap <m>           the release speed and the overlap of that authority (the national value
//                                                   V_NVREL 20 km/h, 50 m)
//   data level 0|1|2|shp[,...], data distance <m>,  a level transition order (41), the session with the radio block centre (42),
//   data rbc <id>, data ack <m>                     the acknowledgement asked for so far in rear of the border (L_ACKLEVELTR),
//                                                   as the order comes without it. more levels, "2,1,shp", in their priority:
//                                                   a train takes the first one it is fitted for
//   data condition <kind>:<from m>:<length m>[:v]   a track condition (39, 40, 67, 68), the value of those which take one
//   data tsr <km/h>:<from m>:<length m>[:<id>]      a temporary speed restriction (65), with its number NID_TSR
//   data tsrrevoke <id>                             the restriction of the number revoked (66)
//   data mode os|sh|ls:<from m>:<length m>[:<km/h>] a mode profile (80): on sight (40 km/h), shunting (25 km/h) or limited
//                                                   supervision (100 km/h)
//   data text "<text>"                              a text message (72), shown as the train passes the group,
//   data textclass 1, data textconfirm 1|2|3,       important (bold, with the sound), to be acknowledged (2: or the service
//   data textlength <m>                             brake, 3: the emergency brake, at its end), shown over the length
//   data lx <id>:<from m>:<length m>:<km/h>[:<m>]   a level crossing not protected (88), passed at the speed, after a stop in
//                                                   the area so long before it where that's given
//   data lxprotected <id>                           the level crossing protected: its earlier information taken back
//   data crossing disc[:<from m>:<length m>]        a level crossing (88) as the crossing warning disc of the group shows:
//                                                   not protected, at its speed, at Osp1 and dark; protected at Osp2. the
//                                                   encoder of the disc, as the PKP PLK has it (Ir-1b § 2 ust. 6, 8). the
//                                                   crossing where the cell of the disc says, or where given
//   data shunting signal|stop                       "danger for shunting" (132): the aspect of the signal of the group for a
//                                                   train in shunting, stop at a shunting disc at stop or a signal at stop
//                                                   without Ms2; or stop always, at the border of a shunting area. a train in
//                                                   shunting trips at a stop
//
// the distances are from the balise group, the way the trains it faces run. a condition, a restriction, a mode area and a text
// may come more than once.
//
// a group with a memory cell (memcell) is switchable, as a group of an encoder (LEU) or a temporary one is: a key with a variant,
// "data tsr@works 40:500:300", is sent only while the text of the cell is the name of the variant (works), besides the keys
// without one, which are always sent. the variant adds its conditions, restrictions and mode areas to those always sent and
// gives its level order and text instead of theirs; the authority of a signal isn't a part of a variant. a cell with the text
// "off" switches the point off: no train reads it (physics::Atp::Read()); "hide" switches it off and takes its models out of view.
//
// a variant named route:<track>, "data condition@route:t_2 platform:300:250:2", is sent as the route set ahead of the group runs
// over the track named (as an encoder at an entry signal sends what the route set leads to), whatever the cell: the platforms of
// the track the train is let into, say. the variants of all the tracks the route runs over are sent, in their order

#pragma once

#include <algorithm>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "physics/etcs/etcscurves.h"
#include "physics/etcs/etcstypes.h"

struct TrackPointDefinition;

struct EtcsBaliseLevelOrder
{
	physics::EtcsLevel level{physics::EtcsLevel::level1}; // of the highest priority
	double distance{300.0}; // [m] to the border
	int rbc{1}; // of level 2
	double acknowledge{-1.0}; // [m] in rear of the border the driver acknowledges from; negative: as the order comes
	// the levels of lower priority, in their order: a train not fitted for the level takes the first of them it is fitted for
	std::vector<physics::EtcsLevel> alternatives;

	// the level is one of those ordered
	bool Orders(physics::EtcsLevel const Level) const { return level == Level || std::ranges::find(alternatives, Level) != alternatives.end(); }
};

// what a group tells a train in shunting (packet 132)
enum class EtcsBaliseShunting
{
	none,
	signal, // the aspect of its signal
	stop // stop always: the border of a shunting area
};

struct EtcsBaliseContent
{
	bool authority{false}; // of the route ahead: a group at a signal
	double releaseSpeed{physics::etcsvalues::releaseSpeed};
	double overlap{50.0};
	std::optional<EtcsBaliseLevelOrder> levelOrder;
	std::vector<physics::EtcsTrackCondition> conditions;
	std::vector<physics::EtcsSpeedRestriction> restrictions;
	std::vector<physics::EtcsModeArea> modeAreas;
	std::vector<int> revokedRestrictions; // NID_TSR
	std::vector<physics::EtcsLevelCrossing> levelCrossings;
	physics::EtcsTrackText text;
	EtcsBaliseShunting shunting{EtcsBaliseShunting::none};
	bool crossingDisc{false}; // the crossing of the crossing warning disc of the group, as it shows
	// [m] from the group, where that crossing starts; negative: where the cell of the disc says (top.inc says 500 m always)
	double crossingStart{-1.0};
	double crossingLength{10.0}; // [m] of that crossing, where its start is given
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

// the kind of a point of the system etcs which is an ETCS stop marker (W ETCS 10, W ETCS 11 of Ie-1), not a balise group: the
// radio block centre ends the authority at the last one before an occupied block
std::string_view constexpr kEtcsMarkerKind{"marker"};

// how many balises a group has
struct EtcsBaliseGroupSize
{
	int count{1};
	bool critical{false}; // missing it could be dangerous: a temporary restriction, a level transition (SUBSET-091 ETCS_TR07)
	bool switchable{false}; // the encoder of a signal, or variants: a fixed and a switched balise
	int bits{0}; // the content takes about so many bits of the telegrams, the largest of its variants with what is always sent
};

// the balises of the group: two where SUBSET-091 ETCS_TR07 asks for them or the group is switched, and as many as its content
// takes at the 830 bits of the user data of a long telegram (SUBSET-036), eight at most (SUBSET-026 3.4.1)
EtcsBaliseGroupSize EtcsBaliseCount(TrackPointDefinition const &Point);
// [m] between the balises of a group: as the PKP PLK lays those of a temporary restriction (Ie-30), within the 12 m of
// SUBSET-040 4.1.1.2
double constexpr kEtcsBaliseSpacing{3.0};

// the names of the track conditions in the scenery files, and the conditions of the names
std::string_view EtcsTrackConditionName(physics::EtcsTrackConditionKind const Kind);
std::optional<physics::EtcsTrackConditionKind> EtcsTrackConditionNamed(std::string_view const Name);
// the conditions which take a value: the traction system, the current [A], the side of a platform
bool EtcsTrackConditionValued(physics::EtcsTrackConditionKind const Kind);
