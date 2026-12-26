/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the height layer of the terrain (docs/world-format-eu07.md, section 8, "The terrain import", TERR): a pyramid of grids of heights on
// the quadtree of the plane, made from the triangles of the terrain files (_ter.scm, .txtf) and from the packs of the heightmap terrain
// (.tch), for the far terrain to be drawn of later. a tile of level 13 (1024 m) holds the heights at the spacing of its source, 2 m
// where the heightmap reaches it and 4 m where the triangles alone do, its edges shared with its neighbours; each level up to 7 halves
// the resolution. a node is the highest surface there (as editor_mode::convert_ground takes it), the heightmap before the triangles; a
// node nothing covers is a hole. the colour of a node is the material on top, an index into a palette of the tile. the pyramid is kept
// in a cache file of the scenario next to its cache of the shapes, <scenario>.heights.eu07, made with it (world.terrain)

#include "model/vertex.h"
#include "scene/heightmapterrain.h"
#include "world/worldcache.h"
#include "world/worldtiles.h"

#include <cstdint>
#include <functional>
#include <iosfwd>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace scene::height_layer {

inline constexpr std::uint32_t heightsTag { world_cache::four_cc( 'T', 'E', 'R', 'R' ) };
// the chunk flag of a tile with holes, which holds a byte of them for each node
inline constexpr std::uint32_t holesFlag { 1 };
inline constexpr std::uint8_t hole { 255 };
// the levels of the pyramid: the tiles of 1024 m up to those of 65 km
inline constexpr int finestLevel { world_geometry::surroundings_tile_level };
inline constexpr int coarsestLevel { 7 };
// the spacing of the nodes of the finest tiles: where the heights are taken from the triangles (D6), and where from the heightmap
inline constexpr double triangleSpacing { 4.0 };
inline constexpr double heightmapSpacing { 2.0 };
// the materials of the palette of a tile, as a byte of a node can tell them
inline constexpr std::size_t paletteLimit { 256 };

// a tile of the pyramid
struct Tile {
    world_geometry::tile_id tile;
    std::uint16_t samples { 0 }; // nodes along a side, the edges included
    float spacing { 0.f }; // metres between the nodes
    // the heights of the nodes, rows of growing z from the corner of the lowest x and z, as the heightmap chunks lie
    std::vector<float> heights;
    std::vector<std::uint32_t> palette; // the materials on top, indices into the names of the file
    std::vector<std::uint8_t> colour; // of each node, an index into the palette
    std::vector<std::uint8_t> holes; // of each node, hole where nothing covers it; empty when every node is covered
    float yMin { 0.f }; // of the nodes covered
    float yMax { 0.f };

    bool Hole( std::size_t const Node ) const {
        return ( false == holes.empty() ) && ( holes[ Node ] != 0 ); }
    // the corner of the tile of the lowest x and z, in the coordinates of the scenery
    glm::dvec2 Corner() const;
    // the height at a point of the tile, led between the nodes as chunk_data::height_at() leads it. returns: false outside the tile,
    // or where a node of the triangle of the grid the point is in is a hole
    bool HeightAt( double X, double Z, double &Height ) const;
};

// the tile as its chunk
world_cache::chunk Encode( Tile const &Tile );
// the tile of its chunk (the tile id isn't in it and is left as it is). returns: false, the tile left empty, when the chunk isn't a
// whole one of a tile: cut short or too long, a value that isn't finite, a colour outside the palette
bool Decode( world_cache::chunk const &Chunk, Tile &Tile );

// whether the shapes of the file are terrain the height layer is made of (D5): those of the terrain files, _ter.scm and .txtf
bool TerrainFile( std::string_view Name );

// the triangles of a shape of a terrain file in the world, with the material of the shape, an index into the names of the file
struct Surface {
    std::span<world_vertex const> vertices; // three for each triangle
    std::uint32_t material { 0 };
};

// the heightmap terrain of the scenery
struct Heightmap {
    std::vector<heightmap::chunk_key> chunks; // the chunks there are
    std::function<std::shared_ptr<heightmap::chunk_data const>( heightmap::chunk_key const & )> read; // a chunk; none when it can't be read
    std::vector<std::string> layers; // the material of each layer of the palette of the terrain
};

// builds the pyramid of the surfaces and the heightmap, the finest tiles of the spacing of the triangles where no heightmap is, and
// gives each tile to Emit, the children of a tile before it. the materials of the layers of the heightmap are added to the names
void Build( std::vector<Surface> const &Surfaces, Heightmap const &Terrain, double TriangleSpacing, std::vector<std::string> &Names, std::function<void( Tile && )> const &Emit );

// what a file came to
struct Summary {
    std::vector<std::size_t> tiles; // of each level, from the finest up
    std::size_t bytes { 0 }; // the blocks packed
    std::size_t holes { 0 }; // the finest tiles with holes
    double area { 0.0 }; // km² of the nodes covered in the finest tiles
};

// writes the file of the pyramid, a level of detail of the file for each level of the tiles from the finest (finestLevel - level), the
// tiles packed as they're made. returns: the empty string on success, the reason of the failure otherwise
std::string Write( std::ostream &Output, std::vector<Surface> const &Surfaces, Heightmap const &Terrain, std::vector<std::string> Names, std::uint64_t Engine, std::uint64_t Source, Summary &Summary );

// the hash of the layout of the file in this build
std::uint64_t EngineHash( std::uint64_t Build );

// the file of the scenario: scenery/<name>.heights.eu07, next to its cache of the shapes and named as it is
std::string FileName( std::string const &Sceneryfolder, std::string const &Scenariofile, bool Chosentrainsets );

// the side of the tiles of a level, in metres
double Side( int Level );
// the corner of the tile of the lowest x and z, in the coordinates of the scenery
glm::dvec2 Corner( world_geometry::tile_id Tile );

// the layer drawn far off (gfx.terrain.far). a part of a tile drawn on its own: the nodes from low to high along x and z, both ends
// included, as their indices in the tile
struct Piece {
    glm::ivec2 low { 0 };
    glm::ivec2 high { 0 };
};
// the pieces of the tile: the tile split along the lines of x and of z at whole multiples of Section metres that fall on its nodes, so
// that each piece lies in one section of the scenery. Section 0: the whole tile. a piece is drawn from its corner of the lowest x and z
// with every Stride-th node and its last ones, whatever the stride
std::vector<Piece> Pieces( Tile const &Tile, double Section );
// the rectangle (x, z) the piece covers, in the coordinates of the scenery
std::pair<glm::dvec2, glm::dvec2> Bounds( Tile const &Tile, Piece const &Piece );
// the stride of the nodes of a tile of the cells along a side and the spacing, drawn at the distance: the spacing doubled while it stays
// within Distance / Detail metres (as terrain_streamer draws the heightmap), down to two cells along a side (heightmap::max_stride())
int DrawStride( int Cells, double Spacing, double Distance, double Detail );
// the depth of the skirts of the piece of the tile drawn with every Stride-th node, as heightmap::build_mesh() makes it: 0.5 m, twice
// the deviation of the edges of the piece from those of a grid four times as coarse (a neighbour drawn coarser, the triangles of a
// section drawn), and a twentieth of the spacing drawn
float SkirtDepth( Tile const &Tile, int Stride, Piece const &Piece );

// the geometry of a piece
struct Mesh {
    gfx::vertex_array vertices;
    gfx::index_array indices;
    glm::dvec3 low { 0.0 }; // the bounds in the scenery, the skirts included
    glm::dvec3 high { 0.0 };
};
// the grid of the piece of the tile with every Stride-th node: the positions relative to Origin, the texture coordinates in metres from
// TextureBase (x, z) along x and -z, as the heightmap terrain has them, and a skirt of Depth hanging from each edge of the piece. a cell
// with a hole at a corner is left out, with the skirts along it. no indices where the whole piece is holes
void BuildMesh( Tile const &Tile, int Stride, Piece const &Piece, float Depth, glm::dvec3 const &Origin, glm::dvec2 const &TextureBase, Mesh &Out );

// the materials of the tile drawn with every Stride-th node, as gfx_renderer::Terrain_Material() takes them
struct Paint {
    std::vector<std::uint8_t> entries; // of the palette, the one of the most nodes first
    int samples { 0 }; // along a side, less one: the nodes drawn
    std::vector<std::uint8_t> weights; // (samples + 1)² of each entry in turn, 255 where it's the node's; none with a single entry
};
// up to Limit entries of the palette, those Usable leaves out (by the index of the entry) not taken; the nodes of the others, and the
// holes, take the first one. no entries when none is usable
Paint PaintOf( Tile const &Tile, int Stride, std::vector<bool> const &Usable, std::size_t Limit );

// the sections of the square the walk of the scene goes through which the far terrain leaves out: those drawn, and those the view can't
// see anyway. it draws in the others: past the far plane of the view in the corners of the square, or with no section at all
class DrawnSections {
public:
    DrawnSections() = default;
    // the square from its corner Low (x, z), Side sections of Size metres along a side
    DrawnSections( glm::dvec2 const &Low, int Side, double Size );
    glm::dvec2 Low() const {
        return low; }
    glm::dvec2 High() const {
        return low + static_cast<double>( side ) * size; }
    // the section of the square with the point (x, z) in it left out
    void Mark( glm::dvec2 const &Point );
    // whether every section of the square the rectangle (x, z) reaches is left out; false when it reaches out of the square
    bool Covers( glm::dvec2 const &Low, glm::dvec2 const &High ) const;

private:
    glm::dvec2 low { 0.0 };
    int side { 0 };
    double size { 1.0 };
    std::vector<bool> marked; // of each section, by rows (z), then columns (x)
};

} // namespace scene::height_layer
