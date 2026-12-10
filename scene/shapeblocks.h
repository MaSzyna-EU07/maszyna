/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the GPU blocks of the shapes of the sections (docs/world-format-eu07.md, section 8): with world.binary and gfx.geometry.compact the
// welded compact streams of the shapes of each section (rendering/compactmesh.h) are kept in a cache file of the scenario next to
// its cache of the logic, <scenario>.shapes.eu07 (world/worldcache.h), a tile block for each section. a section whose block is
// current gives its shapes to the renderer straight from it, without making their basic_vertex or welding them again. the file is
// tied to the build (the engine hash) and to the sources of the logic cache it was made with (its source hash): a stale one is
// ignored and made anew

#include "rendering/compactmesh.h"
#include "world/worldcache.h"
#include "world/worldtiles.h"

#include <cstdint>
#include <fstream>
#include <iosfwd>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

struct world_vertex;

namespace scene::shape_blocks {

// the chunks of a block: the table of its shapes, then the streams of all of them, one after another
inline constexpr std::uint32_t shapesTag { world_cache::four_cc( 'S', 'H', 'P', 'S' ) };
inline constexpr std::uint32_t positionsTag { world_cache::four_cc( 'V', 'P', 'O', 'S' ) };
inline constexpr std::uint32_t attributesTag { world_cache::four_cc( 'V', 'A', 'T', 'T' ) };
inline constexpr std::uint32_t userdataTag { world_cache::four_cc( 'V', 'U', 'S', 'R' ) };
inline constexpr std::uint32_t indicesTag { world_cache::four_cc( 'I', 'D', 'X', '4' ) };

// a shape of a section, in the order the section makes their geometry (basic_section::ShapesInOrder()): what it was made of, to
// tell the block goes with the shapes loaded, and where its mesh lies in the streams of the block
struct ShapeRecord {
    std::uint32_t material { 0 }; // the name of its material, an index into the names of the file
    std::uint32_t sourceVertices { 0 }; // the vertices of the triangles of the shape
    bool translucent { false };
    bool userdata { false }; // its vertices have user data, at firstVertex in the user data of the block
    std::uint64_t source { 0 }; // SourceHash() of the shape
    // the mesh; no vertices when the shape couldn't be made compact (it's made as it always was then)
    std::uint32_t firstVertex { 0 };
    std::uint32_t vertexCount { 0 };
    std::uint32_t firstIndex { 0 };
    std::uint32_t indexCount { 0 };

    friend bool operator==( ShapeRecord const &, ShapeRecord const & ) = default;
};

// the block of a section: its shapes and their streams. the user data stream has an element for each vertex of the block when any
// shape has user data, and none otherwise
struct SectionBlock {
    std::vector<ShapeRecord> shapes;
    gfx::position_array positions;
    gfx::compact_array attributes;
    gfx::userdata_array userdata;
    gfx::index_array indices;

    // adds a shape with its mesh (Record: what it was made of), an empty mesh for one which couldn't be made compact
    void Add( ShapeRecord Record, gfx::CompactMesh const &Mesh );
    // the mesh of the shape, as MakeCompactMesh() made it
    gfx::CompactMesh Mesh( std::size_t Shape ) const;
};

// the hash of what the mesh of a shape is made of: its vertices, their user data and its origin (the rounds of MurmurHash3 over their
// values). the file is current by the size and the time of the sources of the logic cache, which a copy keeping the times doesn't
// change; the hash ties each block to the very vertices of its shapes
std::uint64_t SourceHash( std::vector<world_vertex> const &Vertices, gfx::userdata_array const &Userdata, glm::dvec3 const &Origin );

// the block as the chunks of a tile block
std::vector<world_cache::chunk> Encode( SectionBlock const &Block );
// the block of the chunks. returns: false, the block left empty, when they aren't a whole one: a chunk missing or cut short, the
// ranges of a shape outside the streams, an index outside the vertices of its shape, a number that isn't finite (the gpu is never
// given what could hang it)
bool Decode( std::vector<world_cache::chunk> const &Chunks, SectionBlock &Block );

// the tile a section's block is kept under: on a curved body the section is that tile of level 14 (EU07_SECTIONTILELEVEL), on the
// plane its row and column are taken for the coordinates of a tile of that level of the plane, a key only (the sections of the plane
// are 1000 m, not the tiles of its quadtree). none for a section outside the 16384 rows and columns of the level
std::optional<world_geometry::tile_id> SectionTile( int Face, int Row, int Column );

// the hash of the layout of the blocks in this build
std::uint64_t EngineHash( std::uint64_t Build );

// the file of the scenario: scenery/<name>.shapes.eu07, next to its cache of the logic
std::string FileName( std::string const &Sceneryfolder, std::string const &Scenariofile );

// writes the file: the blocks under their tiles, the names of the materials. returns: the empty string on success, the reason of the
// failure otherwise
std::string Write( std::ostream &Output, std::vector<std::pair<world_geometry::tile_id, SectionBlock>> const &Blocks, std::vector<std::string> const &Names, std::uint64_t Engine, std::uint64_t Source );

// the blocks of a file, read one by one as the sections ask for them; any thread
class Reader {
public:
    // returns: the empty string when the file is there and current (of the engine, made from the source), the reason why not
    // otherwise
    std::string Open( std::string const &Filename, std::uint64_t Engine, std::uint64_t Source );
    bool HasBlock( world_geometry::tile_id Tile ) const;
    // the block of the tile. returns: false with the reason when there's none or it can't be read whole
    bool Read( world_geometry::tile_id Tile, SectionBlock &Block, std::string &Reason );
    std::string const &Name( std::uint32_t Index ) const;

private:
    mutable std::mutex m_mutex;
    std::ifstream m_input;
    world_cache::reader m_reader;
};

// what a shape of the scenery is made of, as a block is matched against it and its record made: the name of its material, the
// number of its vertices, its kind, whether they have user data, and SourceHash() of it
struct ShapeSource {
    std::string material;
    std::uint32_t vertices { 0 };
    bool translucent { false };
    bool userdata { false };
    std::uint64_t source { 0 };
};

// whether the block was made of the shapes loaded (basic_section::ShapesInOrder()): the same count, and each shape in its place of
// the same size, material (by its name in the file of Names), kind and source; whether it has user data counts for a shape with a
// mesh in the block
bool BlockMatches( SectionBlock const &Block, std::vector<ShapeSource> const &Shapes, Reader const &Names );

} // namespace scene::shape_blocks
