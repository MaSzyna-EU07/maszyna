/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "world/worldcache.h"
#include "world/worldsourcerecord.h"

// the types of the records of the source packages of the catenary (docs/world-format-eu07.md, section 13, "Records"): the entries of
// the catenary (node ... suspension ... endsuspension, and the chains, gantries, anchors, earthings, disconnectors and substations),
// in a scenery and in the files of the catenary, their fields as the keys the game's reader takes them (catenary::parse_suspensions(),
// world/catenary_suspension.cpp); the default skin of the suspensions of a file (skin <texture>) and the directive of a file of the
// catenary (catenary <file> endcatenary)
namespace catenary {
struct suspension_file;
}

namespace world_source_catenary {

inline constexpr std::uint32_t catenary_tag{world_cache::four_cc('C', 'A', 'T', 'N')};
inline constexpr std::uint32_t catenary_skin_tag{world_cache::four_cc('C', 'S', 'K', 'N')};
inline constexpr std::uint32_t catenary_file_tag{world_cache::four_cc('C', 'A', 'T', 'F')};

// the forms of an entry, by its type, in the order of CatenaryType().forms
enum class CatenaryForm : std::uint32_t { suspension, chain, gantry, anchor, earthing, disconnector, substation };

world_source_record::Type const &CatenaryType();
world_source_record::Type const &CatenarySkinType();
world_source_record::Type const &CatenaryFileType();

// the entries of a file of the catenary as the writers of the editor write them again (catenary::write_suspension() and the others),
// a line each, the suspensions, then the chains, gantries, anchors, earthings, disconnectors and substations: what a record of an
// entry is compared by with the statement it is made of
std::string WrittenEntries(catenary::suspension_file const &file);
// the keys of an entry of the type (suspension, chain, ...) its record holds, in the order the editor writes them; none for another word
std::vector<std::string_view> EntryKeys(std::string_view kind);

} // namespace world_source_catenary
