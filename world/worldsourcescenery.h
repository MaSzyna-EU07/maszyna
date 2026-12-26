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

#include "world/worldcache.h"
#include "world/worldsourcerecord.h"

// the types of the records of the source packages (docs/world-format-eu07.md, section 13, "Records") of what a scenery is built of: the
// model instances (node ... model ... endmodel, TAnimModel::Load()), the triangles (node ... triangles ... endtri) and the lines
// (node ... lines ... endline, scene/scenenode.cpp), the sounds (node ... sound ... endsound), the event launchers (node ...
// eventlauncher ... end, world/EvLaunch.cpp), the isolated circuits (isolated ... endisolated), the terrain directive (terrain ...
// endterrain) and the placement of what follows (origin, endorigin, rotate, scale, endscale, group, endgroup), their fields as the
// game's parsers read them
namespace world_source_scenery {

inline constexpr std::uint32_t model_tag{world_cache::four_cc('M', 'O', 'D', 'L')};
inline constexpr std::uint32_t shape_tag{world_cache::four_cc('S', 'H', 'A', 'P')};
inline constexpr std::uint32_t lines_tag{world_cache::four_cc('L', 'I', 'N', 'E')};
inline constexpr std::uint32_t sound_tag{world_cache::four_cc('S', 'O', 'N', 'D')};
inline constexpr std::uint32_t launcher_tag{world_cache::four_cc('L', 'N', 'C', 'H')};
inline constexpr std::uint32_t isolated_tag{world_cache::four_cc('I', 'S', 'O', 'L')};
inline constexpr std::uint32_t terrain_tag{world_cache::four_cc('T', 'E', 'R', 'R')};
inline constexpr std::uint32_t placement_tag{world_cache::four_cc('P', 'L', 'C', 'E')};
inline constexpr std::uint32_t area_tag{world_cache::four_cc('A', 'R', 'E', 'A')};
inline constexpr std::uint32_t heightmap_tag{world_cache::four_cc('H', 'M', 'A', 'P')};
inline constexpr std::uint32_t condition_tag{world_cache::four_cc('C', 'O', 'N', 'D')};

world_source_record::Type const &ModelType();
world_source_record::Type const &ShapeType();
world_source_record::Type const &LinesType();
world_source_record::Type const &SoundType();
world_source_record::Type const &LauncherType();
world_source_record::Type const &IsolatedType();
world_source_record::Type const &TerrainType();
world_source_record::Type const &PlacementType();
world_source_record::Type const &AreaType();
world_source_record::Type const &HeightmapTerrainType();
world_source_record::Type const &ConditionType();

} // namespace world_source_scenery
