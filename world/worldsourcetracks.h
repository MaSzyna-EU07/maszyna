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
// a profile of the rails, the record of its file of the binary form (world/RailProfileFile.h); no statement of a run
inline constexpr std::uint32_t rail_profile_tag{world_cache::four_cc('R', 'P', 'R', 'F')};

// the forms of a track, by its kind, in the order of TrackType().forms
enum class TrackForm : std::uint32_t { normal, switchTrack, turn, table, road, cross, river, tributary };

// what the choice of a group of these types makes of a member of it (world_source_record::UseOf()); none for another group
std::optional<world_source_record::MemberUse> MemberUse(world_source_record::Field const &group, world_source_record::Group const &values, std::size_t member);

world_source_record::Type const &TrackType();
world_source_record::Type const &TractionType();
world_source_record::Type const &PowerSourceType();
world_source_record::Type const &RailProfileType();

} // namespace world_source_tracks
