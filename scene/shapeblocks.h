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

#include <cstddef>
#include <cstdint>
#include <fstream>
#include <functional>
#include <iosfwd>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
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
// what places the shapes in their section, in a block which holds them whole (world.terrain)
inline constexpr std::uint32_t nodesTag { world_cache::four_cc( 'S', 'N', 'O', 'D' ) };
// the package block of the sections of such blocks and the radii of their areas
inline constexpr std::uint32_t sectionsTag { world_cache::four_cc( 'S', 'E', 'C', 'R' ) };
// world.terrain.prefabs: the meshes of the shapes held as segments, and the package block of the prefabs they place
// (scene/prefabblocks.h)
inline constexpr std::uint32_t segmentsTag { world_cache::four_cc( 'S', 'S', 'E', 'G' ) };
inline constexpr std::uint32_t prefabsTag { world_cache::four_cc( 'P', 'F', 'A', 'B' ) };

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

// a shape of a section in a block which holds the shapes of its section whole, so that the section is made of it without the
// scenery (world.terrain): what places the shape and draws it besides its mesh and its material, the fields of the shape the region
// file keeps
struct ShapeNode {
    // the cell of the shapes kept by the section itself, the large opaque ones always drawn
    static constexpr std::uint32_t sectionLevel { 0xFFFF'FFFFu };
    std::uint32_t cell { sectionLevel }; // the index of the cell of the section the shape is in, or sectionLevel
    std::string name;
    glm::dvec3 center { 0.0 }; // the bounding area
    float radius { 0.f };
    double rangeMinSquared { 0.0 };
    double rangeMaxSquared { 0.0 };
    bool visible { true };
    glm::vec4 diffuse { 0.f };
    glm::vec4 ambient { 0.f };
    glm::vec4 specular { 0.f };
    glm::dvec3 origin { 0.0 };

    friend bool operator==( ShapeNode const &, ShapeNode const & ) = default;
};

// a cell of a section with shapes, and the radius of its area as the shapes stretched it
struct CellArea {
    std::uint32_t cell { 0 };
    float radius { 0.f };

    friend bool operator==( CellArea const &, CellArea const & ) = default;
};

// a shape of the ground of the logic (docs/world-format-eu07.md, section 8, GRND): what the derailed vehicles and the deer stand on,
// read whatever was drawn. made of the block which holds the shapes of its section whole (BlockGround()): the positions and the
// triangles of the mesh of the shape, the very numbers the renderer gets of it, with the origin of its node
struct GroundShape {
    glm::dvec3 origin { 0.0 };
    // a translucent shape of a cell: ground to the deer, not to the vehicles. the ground holds those of water only
    bool translucent { false };
    bool water { false }; // its material is of water (WaterMaterial())
    gfx::position_array positions; // the offsets from the origin
    gfx::index_array indices; // triangles
    // the box of the positions, from the origin
    glm::vec3 lowest { 0.f };
    glm::vec3 highest { 0.f };

    // the vertex of the shape in the world
    glm::dvec3 Point( gfx::basic_index const Index ) const {
        return origin + glm::dvec3 { positions[ Index ] }; }
};

// a piece of the mesh of a shape held as segments (world.terrain.prefabs): a run of its own triangles, welded and kept in the streams
// of the block, or a prefab of the file placed in the frame of the shape. a record of 32 B in the file
struct Segment {
    // the prefab of a run of the shape's own triangles
    static constexpr std::uint32_t own { 0xFFFF'FFFFu };
    std::uint32_t prefab { own };
    // a run: where it lies in the streams of the block
    std::uint32_t firstVertex { 0 };
    std::uint32_t vertexCount { 0 };
    std::uint32_t firstIndex { 0 };
    std::uint32_t indexCount { 0 };
    // a prefab: turned about Z, X and then Y by the rotation [deg], then moved by the offset from the origin of the shape
    glm::vec3 rotation { 0.f };
    glm::vec3 offset { 0.f };

    friend bool operator==( Segment const &, Segment const & ) = default;
};

// a part of the mesh of a shape as it's made for the block: its own triangles welded, or a prefab of the file placed (Segment)
struct MeshPart {
    gfx::CompactMesh own; // the part's own triangles, when it places no prefab
    std::uint32_t prefab { Segment::own };
    glm::vec3 rotation { 0.f };
    glm::vec3 offset { 0.f };
};

// whether a material is of water, by its name (water, woda, wody, in any case), as the deer tell water
bool WaterMaterial( std::string_view Name );

// the block of a section: its shapes and their streams. the user data stream has an element for each vertex of the block when any
// shape has user data, and none otherwise
struct SectionBlock {
    std::vector<ShapeRecord> shapes;
    gfx::position_array positions;
    gfx::compact_array attributes;
    gfx::userdata_array userdata;
    gfx::index_array indices;
    // in a block which holds the shapes of its section whole (world.terrain): a node for each shape, in their order, and the cells
    // the shapes are in. empty in a block whose section loads its shapes from the scenery
    std::vector<ShapeNode> nodes;
    std::vector<CellArea> cells;
    // world.terrain.prefabs, in a block as it's written: the segments of each shape, none for a shape whose mesh lies in the streams
    // whole; none at all in a block without a shape of segments. a block read is put back together from them (Decode()), and has none
    std::vector<std::vector<Segment>> segments;

    // adds a shape with its mesh (Record: what it was made of), an empty mesh for one which couldn't be made compact
    void Add( ShapeRecord Record, gfx::CompactMesh const &Mesh );
    // adds a shape whose mesh is made of the parts, in their order; Prefabs: the prefabs of the file, which the parts place
    void Add( ShapeRecord Record, std::vector<MeshPart> const &Parts, std::vector<gfx::CompactMesh> const &Prefabs );
    // the mesh of the shape, as MakeCompactMesh() made it
    gfx::CompactMesh Mesh( std::size_t Shape ) const;
};

// the data of the streamed bank of the shapes of a section (world.streaming, docs/world-streaming.md): a chunk for each shape of the
// block with a mesh, in their order, with the compact streams of its mesh, as basic_section::RestoreShapes() gives them to the bank
gfx::bank_data BankData( SectionBlock const &Block );

// the hash of what the mesh of a shape is made of: its vertices, their user data and its origin (the rounds of MurmurHash3 over their
// values). the file is current by the size and the time of the sources of the logic cache, which a copy keeping the times doesn't
// change; the hash ties each block to the very vertices of its shapes
std::uint64_t SourceHash( std::vector<world_vertex> const &Vertices, gfx::userdata_array const &Userdata, glm::dvec3 const &Origin );

// the block as the chunks of a tile block
std::vector<world_cache::chunk> Encode( SectionBlock const &Block );
// the block of the chunks, the meshes of the shapes held as segments put back together of their runs and of the Prefabs of the file
// they place. returns: false, the block left empty, when they aren't a whole one: a chunk missing or cut short, the ranges of a shape
// or of a run outside the streams, an index outside the vertices of its shape, a prefab that isn't there, a number that isn't
// finite (the gpu is never given what could hang it), nodes that don't go with the shapes
bool Decode( std::vector<world_cache::chunk> const &Chunks, SectionBlock &Block, std::vector<gfx::CompactMesh> const &Prefabs = {} );

// the ground of the logic of a block which holds the shapes of its section whole (GroundShape): of each shape with a mesh, the opaque
// ones and those of water, the material told by the names of the file. none of a block without nodes
std::vector<GroundShape> BlockGround( SectionBlock const &Block, std::vector<std::string> const &Names );

// a section with its block encoded (Encode()) and the radius of its area, for a file of blocks which hold the shapes of their sections
// whole (world.terrain)
struct PlacedBlock {
    world_geometry::tile_id tile;
    float radius { 0.f };
    std::vector<world_cache::chunk> chunks;
};

// a section's block packed for the file of blocks which hold the shapes of their sections whole (Pack()), with the radius of its area:
// what the writer keeps of each section until the file is written
struct PackedBlock {
    world_cache::PackedTile tile;
    float radius { 0.f };
};

// the tile a section's block is kept under: on a curved body the section is that tile of level 14 (EU07_SECTIONTILELEVEL), on the
// plane its row and column are taken for the coordinates of a tile of that level of the plane, a key only (the sections of the plane
// are 1000 m, not the tiles of its quadtree). none for a section outside the 16384 rows and columns of the level
std::optional<world_geometry::tile_id> SectionTile( int Face, int Row, int Column );

// the hash of the layout of the blocks in this build
std::uint64_t EngineHash( std::uint64_t Build );

// the file of the scenario: scenery/<name>.shapes.eu07 next to its cache of the logic, named as that cache is
// (world_logic_cache::file_name): the $ marks of the starter stay, and with the trainsets chosen in the launcher (Chosentrainsets) it
// is scenery/<name>.trainsets.shapes.eu07. with world.terrain it's an index of a file shared by the scenarios which make the same one
// (scene/sharedcache.h), which Reader::Open() follows
std::string FileName( std::string const &Sceneryfolder, std::string const &Scenariofile, bool Chosentrainsets );

// writes the file: the blocks under their tiles, the names of the materials. returns: the empty string on success, the reason of the
// failure otherwise
std::string Write( std::ostream &Output, std::vector<std::pair<world_geometry::tile_id, SectionBlock>> const &Blocks, std::vector<std::string> const &Names, std::uint64_t Engine, std::uint64_t Source );
// writes the file of blocks which hold the shapes of their sections whole (world.terrain): the blocks under their tiles, the names of
// the materials, and the table of the sections with the radii of their areas, which the sections take before their blocks are read.
// the blocks are moved into the file as they are given. returns: the empty string on success, the reason of the failure otherwise
std::string Write( std::ostream &Output, std::vector<PlacedBlock> Blocks, std::vector<std::string> const &Names, std::uint64_t Engine, std::uint64_t Source );
// packs the block of a section for that file. returns: the empty string on success, the reason of the failure otherwise
std::string Pack( PlacedBlock Block, PackedBlock &Packed );
// writes that file as Write() above, of the blocks packed ahead (Pack())
std::string Write( std::ostream &Output, std::vector<PackedBlock> Blocks, std::vector<std::string> const &Names, std::uint64_t Engine, std::uint64_t Source );
// the order the blocks of the sections go into that file in, that of their tiles: the indices of Sections, the tile of each section
// with the radius of its area
std::vector<std::size_t> FileOrder( std::vector<std::pair<world_geometry::tile_id, float>> const &Sections );
// packs (Pack()) the block of the section Index of the table of the sections given to Write() below. returns: the empty string on
// success, the reason of the failure otherwise
using BlockPacker = std::function<std::string( std::size_t Index, world_cache::PackedTile &Packed )>;
// writes that file as Write() above, its blocks packed by Pack one at a time as they are written, and let go of then: a large scenery
// holds only one of them packed. Sections: the tile of each section with the radius of its area, in the order of the table of the
// sections; Order: FileOrder() of Sections, the order Pack is asked for the blocks in; Names: the names of the materials of all the
// blocks. returns: the empty string on success, the reason of the failure otherwise (the first of Pack)
std::string Write( std::ostream &Output, std::vector<std::pair<world_geometry::tile_id, float>> const &Sections, std::vector<std::size_t> const &Order, std::vector<std::string> const &Names, std::uint64_t Engine, std::uint64_t Source, BlockPacker const &Pack );
// what that file holds besides its blocks: the names of the materials, the hashes, and the prefabs its blocks place
// (world.terrain.prefabs), whose table is written only when there are some
struct FileHead {
    std::vector<std::string> const &names;
    std::uint64_t engine { 0 };
    std::uint64_t source { 0 };
    std::vector<gfx::CompactMesh> const &prefabs;
};
// writes that file as Write() above, with the table of the prefabs of the head
std::string Write( std::ostream &Output, std::vector<std::pair<world_geometry::tile_id, float>> const &Sections, std::vector<std::size_t> const &Order, FileHead const &Head, BlockPacker const &Pack );

// the blocks of a file, read one by one as the sections ask for them; any thread
class Reader {
public:
    // returns: the empty string when the file is there and current (of the engine, made from the source), the reason why not
    // otherwise
    std::string Open( std::string const &Filename, std::uint64_t Engine, std::uint64_t Source );
    bool HasBlock( world_geometry::tile_id Tile ) const;
    // the block of the tile. returns: false with the reason when there's none or it can't be read whole
    bool Read( world_geometry::tile_id Tile, SectionBlock &Block, std::string &Reason );
    // the block of the tile read as Read() reads it, through a stream of its own: it doesn't wait for the other reads of the file nor
    // holds them up (the threads of the geometry streamer, world.streaming). any thread once the file was opened (Open()). returns:
    // false with the reason when there's none or it can't be read whole
    bool ReadApart( world_geometry::tile_id Tile, SectionBlock &Block, std::string &Reason ) const;
    // the ground of the logic of the block of the tile (BlockGround()). returns: false with the reason when there's no block or it
    // can't be read whole
    bool ReadGround( world_geometry::tile_id Tile, std::vector<GroundShape> &Ground, std::string &Reason );
    std::string const &Name( std::uint32_t Index ) const;
    // the sections of a file of blocks which hold the shapes of their sections whole (world.terrain), with the radii of their areas;
    // none in another file. read with the file
    std::vector<std::pair<world_geometry::tile_id, float>> const &Sections() const {
        return m_sections; }
    // the prefabs the blocks place (world.terrain.prefabs), read with the file; none in a file without them
    std::vector<gfx::CompactMesh> const &Prefabs() const {
        return m_prefabs; }
    // the file it opened
    std::string const &FileName() const {
        return m_filename; }

private:
    mutable std::mutex m_mutex;
    std::ifstream m_input;
    world_cache::reader m_reader;
    std::vector<std::pair<world_geometry::tile_id, float>> m_sections;
    std::vector<gfx::CompactMesh> m_prefabs;
    std::string m_filename;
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
