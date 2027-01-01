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
#include <string>
#include <string_view>
#include <vector>

#include "world/worldcache.h"
#include "world/worldsourcerecord.h"
#include "scene/nodewords.h"

namespace world_load {
class Fields;
}
namespace model_words {
struct record_values;
}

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
// the model a record of a model names, as written; none for a record of another type, or one named by a parameter of a prefab
std::optional<std::string_view> ModelName(world_source_record::Record const &record);
// whether the record is of a model marked never to be left out by the budget of its category (budget_category), and the mark put on it
bool Kept(world_source_record::Record const &record);
void Keep(world_source_record::Record &record);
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

// the word of a colour of the material by its number (ambient:, diffuse:, specular:), empty for none; the numbers of a vertex of the
// triangles and of the lines
std::string_view ColourWord(std::size_t colour);
std::size_t ShapeVertexNumbers();
std::size_t LineVertexNumbers();

// (world/worldsourcescenerysources.cpp) the values of a record of the triangles and of the lines past the head of the node (its ranges and its name), and of a terrain and a
// heightmap_terrain directive, read through world_load::Fields as the text way reads their words (scene::node_words::ReadShape(),
// ReadLines(), state_serializer::deserialize_terrain(), deserialize_heightmapterrain()): the same values, bit for bit. what they're
// read into goes to the code the text goes to (scene::shape_node::make(), scene::lines_node::make(), state_serializer::LoadTerrain(),
// LoadHeightmapTerrain()). ReadShapeSource() is false for a colour of the material none of its words names
bool ReadShapeSource(world_load::Fields &values, scene::node_words::ShapeSource &shape);
void ReadLinesSource(world_load::Fields &values, scene::node_words::LinesSource &lines);
// the files in lower case, and the words as written
std::vector<std::string> ReadTerrainFiles(world_load::Fields &values);
std::vector<std::string> ReadHeightmapWords(world_load::Fields &values);
// the values of a record of a model of the layout, past its place and its turn, as the words of its text have them; false for a layout
// it doesn't know
bool ReadModelSource(world_load::Fields &values, std::uint32_t layout, model_words::record_values &model);

} // namespace world_source_scenery
