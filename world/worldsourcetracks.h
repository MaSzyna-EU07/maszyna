/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <optional>

#include "world/worldcache.h"
#include "world/worldsourcerecord.h"

// the types of the records of the source packages of the tracks and the catenary (docs/world-format-eu07.md, section 13, "Records"):
// the tracks of every kind (node ... track ... endtrack, world/Track.cpp), the spans of the catenary (node ... traction ... endtraction,
// world/Traction.cpp) and the power sources of the catenary (node ... tractionpowersource ... end, world/TractionPower.cpp), their
// fields as the game's readers take them (world/TrackReading.h, world/TractionReading.h); and the profiles of the rails the tracks name
// (models/tory/railprofile_<name>.txt), a record each in a file of its own (world/RailProfileFile.h)
namespace world_source_tracks {

inline constexpr std::uint32_t track_tag{world_cache::four_cc('T', 'R', 'C', 'K')};
inline constexpr std::uint32_t traction_tag{world_cache::four_cc('T', 'R', 'A', 'C')};
inline constexpr std::uint32_t power_source_tag{world_cache::four_cc('T', 'P', 'W', 'R')};
// the sweeps along a curve (node ... sweep ... endsweep, world/Sweep.h) and the points of the train protection on the tracks (node ...
// trackpoint ... endtrackpoint, world/TrackPoint.h), their fields as the game's readers take them (world/SweepReading.h,
// world/TrackPointDefinition.h)
inline constexpr std::uint32_t sweep_tag{world_cache::four_cc('S', 'W', 'E', 'P')};
inline constexpr std::uint32_t track_point_tag{world_cache::four_cc('T', 'P', 'N', 'T')};
// the roads (node ... road <path> ... endroad, world/Road.h), their entries as node_entries::Read() takes them (world/NodeEntries.h)
inline constexpr std::uint32_t road_tag{world_cache::four_cc('R', 'O', 'A', 'D')};
// the junctions of the roads (node ... junction ... endjunction, world/Road.h), their entries as node_entries::Read() takes them
// (world/NodeEntries.h)
inline constexpr std::uint32_t junction_tag{world_cache::four_cc('J', 'N', 'C', 'T')};
// the points of the roads (node ... crossing ... endcrossing, spawn, despawn, crosswalk; world/RoadPoint.h), a form each, their
// entries as roadpoint_reading::Read() takes them (world/RoadPointReading.h)
inline constexpr std::uint32_t road_point_tag{world_cache::four_cc('R', 'P', 'N', 'T')};
// the power lines (node ... powerline ... endpowerline, world/powerline_line.h) and their poles (node ... powerpole ... endpowerpole,
// world/powerline_poleentry.h), their parts as powerline::ReadLine() and powerline::ReadPole() take them
inline constexpr std::uint32_t power_line_tag{world_cache::four_cc('P', 'L', 'I', 'N')};
inline constexpr std::uint32_t power_pole_tag{world_cache::four_cc('P', 'P', 'O', 'L')};
// a profile of the rails, the record of its file of the binary form (world/RailProfileFile.h); no statement of a run
inline constexpr std::uint32_t rail_profile_tag{world_cache::four_cc('R', 'P', 'R', 'F')};

// the forms of a track, by its kind, in the order of TrackType().forms
enum class TrackForm : std::uint32_t { normal, switchTrack, turn, table, road, cross, river, tributary };

// what the choice of a group of these types makes of a member of it (world_source_record::UseOf()); none for another group
std::optional<world_source_record::MemberUse> MemberUse(world_source_record::Field const &group, world_source_record::Group const &values, std::size_t member);

world_source_record::Type const &TrackType();
world_source_record::Type const &TractionType();
world_source_record::Type const &PowerSourceType();
world_source_record::Type const &SweepType();
world_source_record::Type const &TrackPointType();
world_source_record::Type const &RoadType();
// the members the values of each property of a road take, in the order of node_entries::RoadProperties
std::span<std::string_view const> RoadTakes();
world_source_record::Type const &JunctionType();
// the members the values of each property of a junction take (node_entries::Takes()), in the order of node_entries::JunctionProperties
std::span<std::string_view const> JunctionTakes();
world_source_record::Type const &RoadPointType();
world_source_record::Type const &PowerLineType();
world_source_record::Type const &PowerPoleType();
world_source_record::Type const &RailProfileType();

} // namespace world_source_tracks
