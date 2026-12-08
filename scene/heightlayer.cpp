/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "scene/heightlayer.h"

#include "scene/shapeblocks.h"
#include "world/worldlogiccache.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cctype>
#include <cmath>
#include <cstring>
#include <map>
#include <optional>
#include <ostream>
#include <type_traits>
#include <utility>

namespace scene::height_layer {

namespace {

static_assert( std::endian::native == std::endian::little, "the values of the chunk are copied as they are in memory" );

// the plane: its square of 8192 tiles of 1024 m, its middle at the zero
constexpr double planeHalf { static_cast<double>( world_geometry::plane_side_micrometres / 2 / world_geometry::micrometres_per_metre ) };
constexpr double finestSide { 1024.0 };
constexpr int finestCount { 8192 }; // the finest tiles along a side of the plane
// how far past a node a triangle or a chunk may end and still be taken for reaching it, against the rounding of the bounds
constexpr double reach { 1e-6 };
// how far outside a triangle a node may be and still be taken for lying on it, in its barycentric coordinates: a node on the edge
// shared by two triangles is on one of them, whichever way the rounding goes
constexpr double onEdge { 1e-9 };

double side( int const Level ) {
    return finestSide * static_cast<double>( 1 << ( finestLevel - Level ) );
}

glm::dvec2 corner( world_geometry::tile_id const Tile ) {
    auto const place { Tile.to_face_ij() };
    auto const length { side( Tile.level() ) };
    return { place.i * length - planeHalf, place.j * length - planeHalf };
}

// the finest tile of an index along x and z, i and j of the plane
using finest_key = std::pair<int, int>;

// the finest tiles a span of x reaches, the edges included
std::pair<int, int> finestSpan( double const Low, double const High ) {
    return { static_cast<int>( std::floor( ( Low + planeHalf - reach ) / finestSide ) ), static_cast<int>( std::floor( ( High + planeHalf + reach ) / finestSide ) ) };
}

// the height of the triangle at a point. returns: false when the point isn't over it, or the triangle is upright or degenerate
bool triangleHeight( glm::dvec3 const &A, glm::dvec3 const &B, glm::dvec3 const &C, double const X, double const Z, double &Height ) {
    auto const ux { B.x - A.x };
    auto const uz { B.z - A.z };
    auto const vx { C.x - A.x };
    auto const vz { C.z - A.z };
    auto const den { ux * vz - vx * uz };
    if( std::abs( den ) < 1e-9 ) { return false; }
    auto const wx { X - A.x };
    auto const wz { Z - A.z };
    auto const s { ( wx * vz - vx * wz ) / den };
    auto const t { ( ux * wz - wx * uz ) / den };
    if( ( s < -onEdge ) || ( t < -onEdge ) || ( s + t > 1.0 + onEdge ) ) { return false; }
    Height = A.y + s * ( B.y - A.y ) + t * ( C.y - A.y );
    return true;
}

// a triangle of a surface: the surface and its first vertex
struct TriangleRef {
    std::uint32_t surface;
    std::uint32_t first;
};

// the nodes of a tile being made: the highest surface found at each, with its material
struct Grid {
    int samples { 0 };
    double spacing { 0.0 };
    glm::dvec2 low { 0.0 };
    std::vector<double> heights;
    std::vector<std::uint32_t> materials;
    std::vector<std::uint8_t> covered; // 1 by the triangles, 2 by the heightmap

    Grid( world_geometry::tile_id const Tile, int const Samples ) :
        samples { Samples },
        spacing { side( Tile.level() ) / ( Samples - 1 ) },
        low { corner( Tile ) },
        heights( static_cast<std::size_t>( Samples ) * Samples, 0.0 ),
        materials( heights.size(), 0 ),
        covered( heights.size(), 0 ) {}

    std::size_t Index( int const Ix, int const Iz ) const {
        return static_cast<std::size_t>( Iz ) * samples + Ix; }
    double X( int const Ix ) const {
        return low.x + Ix * spacing; }
    double Z( int const Iz ) const {
        return low.y + Iz * spacing; }
    // the nodes from the lowest to the highest coordinate given, within the tile
    std::pair<int, int> Span( double const Low, double const High, double const Corner ) const {
        return {
            std::max( 0, static_cast<int>( std::ceil( ( Low - Corner ) / spacing - reach ) ) ),
            std::min( samples - 1, static_cast<int>( std::floor( ( High - Corner ) / spacing + reach ) ) ) }; }
    // the triangle at the nodes it covers, where it's the highest and no heightmap is
    void Add( glm::dvec3 const &A, glm::dvec3 const &B, glm::dvec3 const &C, std::uint32_t const Material ) {
        auto const [ x0, x1 ] { Span( std::min( { A.x, B.x, C.x } ), std::max( { A.x, B.x, C.x } ), low.x ) };
        auto const [ z0, z1 ] { Span( std::min( { A.z, B.z, C.z } ), std::max( { A.z, B.z, C.z } ), low.y ) };
        for( auto iz = z0; iz <= z1; ++iz ) {
            for( auto ix = x0; ix <= x1; ++ix ) {
                Cover( Index( ix, iz ), A, B, C, X( ix ), Z( iz ), Material );
            }
        }
    }
    void Cover( std::size_t const Node, glm::dvec3 const &A, glm::dvec3 const &B, glm::dvec3 const &C, double const X, double const Z, std::uint32_t const Material ) {
        double height { 0.0 };
        if( ( covered[ Node ] == 2 ) || ( false == triangleHeight( A, B, C, X, Z, height ) ) ) { return; }
        if( ( covered[ Node ] == 1 ) && ( height <= heights[ Node ] ) ) { return; }
        heights[ Node ] = height;
        materials[ Node ] = Material;
        covered[ Node ] = 1;
    }
};

// the palette of the materials of the nodes covered, the most common first, and the index of each node into it. past paletteLimit the
// rest are given the most common one
void makePalette( Grid const &Grid, Tile &Tile ) {
    std::map<std::uint32_t, std::size_t> counts;
    for( std::size_t node = 0; node < Grid.covered.size(); ++node ) {
        if( Grid.covered[ node ] != 0 ) { ++counts[ Grid.materials[ node ] ]; }
    }
    std::vector<std::pair<std::size_t, std::uint32_t>> ranking;
    ranking.reserve( counts.size() );
    for( auto const &[ material, count ] : counts ) {
        ranking.emplace_back( count, material );
    }
    std::ranges::sort( ranking, []( auto const &Left, auto const &Right ) {
        return ( Left.first != Right.first ) ? ( Left.first > Right.first ) : ( Left.second < Right.second ); } );
    if( ranking.size() > paletteLimit ) { ranking.resize( paletteLimit ); }
    std::map<std::uint32_t, std::uint8_t> index;
    for( auto const &[ count, material ] : ranking ) {
        index.emplace( material, static_cast<std::uint8_t>( Tile.palette.size() ) );
        Tile.palette.push_back( material );
    }
    Tile.colour.assign( Grid.covered.size(), 0 );
    for( std::size_t node = 0; node < Grid.covered.size(); ++node ) {
        if( Grid.covered[ node ] == 0 ) { continue; }
        if( auto const found { index.find( Grid.materials[ node ] ) }; found != index.end() ) {
            Tile.colour[ node ] = found->second;
        }
    }
}

// the tile of the nodes found; none when no node is covered
std::optional<Tile> finish( world_geometry::tile_id const Id, Grid const &Grid ) {
    auto const first { std::ranges::find_if( Grid.covered, []( std::uint8_t const Covered ) { return Covered != 0; } ) };
    if( first == Grid.covered.end() ) { return std::nullopt; }
    Tile tile;
    tile.tile = Id;
    tile.samples = static_cast<std::uint16_t>( Grid.samples );
    tile.spacing = static_cast<float>( Grid.spacing );
    tile.heights.resize( Grid.heights.size() );
    // a hole takes the height of the node before it in the rows (those before the first covered one, its height), so that it widens
    // neither the range of the heights nor their differences
    auto previous { static_cast<float>( Grid.heights[ static_cast<std::size_t>( first - Grid.covered.begin() ) ] ) };
    tile.yMin = previous;
    tile.yMax = previous;
    auto const holes { std::ranges::count( Grid.covered, std::uint8_t { 0 } ) };
    if( holes > 0 ) { tile.holes.assign( Grid.heights.size(), 0 ); }
    for( std::size_t node = 0; node < Grid.heights.size(); ++node ) {
        if( Grid.covered[ node ] == 0 ) {
            tile.holes[ node ] = hole;
            tile.heights[ node ] = previous;
            continue;
        }
        previous = static_cast<float>( Grid.heights[ node ] );
        tile.heights[ node ] = previous;
        tile.yMin = std::min( tile.yMin, previous );
        tile.yMax = std::max( tile.yMax, previous );
    }
    makePalette( Grid, tile );
    return tile;
}

// the slot of the layer of the chunk painted the most at the paint sample nearest to the point
std::size_t paintedSlot( heightmap::chunk_data const &Chunk, double const X, double const Z ) {
    if( Chunk.paint <= 0 ) { return 0; }
    auto const low { Chunk.corner() };
    auto const sample = [ &Chunk ]( double const Offset ) {
        return std::clamp( static_cast<int>( std::lround( Offset / heightmap::chunk_size * Chunk.paint ) ), 0, Chunk.paint ); };
    auto const ix { sample( X - low.x ) };
    auto const iz { sample( Z - low.y ) };
    std::size_t best { 0 };
    for( std::size_t slot = 1; slot < Chunk.layer_count(); ++slot ) {
        if( Chunk.weight( slot, ix, iz ) > Chunk.weight( best, ix, iz ) ) { best = slot; }
    }
    return best;
}

// the pyramid being built: the triangles and the chunks of the heightmap reaching each finest tile
class Builder {
public:
    Builder( std::vector<Surface> const &Surfaces, Heightmap const &Terrain, double const TriangleSpacing, std::vector<std::string> &Names, std::function<void( Tile && )> const &Emit ) :
        m_surfaces { Surfaces }, m_terrain { Terrain }, m_trianglespacing { TriangleSpacing }, m_emit { Emit } {
        for( auto const &layer : Terrain.layers ) {
            auto const found { std::ranges::find( Names, layer ) };
            m_layers.push_back( static_cast<std::uint32_t>( found - Names.begin() ) );
            if( found == Names.end() ) { Names.push_back( layer ); }
        }
    }

    void Run() {
        bucketTriangles();
        bucketChunks();
        std::map<std::uint64_t, world_geometry::tile_id> tops;
        addTops( m_triangles, tops );
        addTops( m_chunks, tops );
        for( auto const &[ raw, top ] : tops ) {
            if( auto tile { build( top ) }; tile.has_value() ) {
                m_emit( std::move( *tile ) );
            }
        }
    }

private:
    static world_geometry::tile_id finestTile( finest_key const &Key ) {
        return world_geometry::tile_id::from_face_ij( world_geometry::plane_face, finestLevel, static_cast<std::uint32_t>( Key.first ), static_cast<std::uint32_t>( Key.second ) );
    }

    // the tiles of the coarsest level over the finest tiles of the map, by their ids
    template <typename Map_>
    static void addTops( Map_ const &Finest, std::map<std::uint64_t, world_geometry::tile_id> &Tops ) {
        for( auto const &entry : Finest ) {
            auto const top { finestTile( entry.first ).parent( coarsestLevel ) };
            Tops.emplace( top.raw(), top );
        }
    }

    // the finest tiles over the span of x and z given, within the plane
    template <typename Visit_>
    static void forFinest( std::pair<int, int> const Columns, std::pair<int, int> const Rows, Visit_ const &Visit ) {
        for( auto j = std::max( 0, Rows.first ); j <= std::min( finestCount - 1, Rows.second ); ++j ) {
            for( auto i = std::max( 0, Columns.first ); i <= std::min( finestCount - 1, Columns.second ); ++i ) {
                Visit( finest_key { i, j } );
            }
        }
    }

    void bucketTriangles() {
        for( std::uint32_t surface = 0; surface < m_surfaces.size(); ++surface ) {
            auto const vertices { m_surfaces[ surface ].vertices };
            for( std::uint32_t first = 0; first + 2 < vertices.size(); first += 3 ) {
                auto const &a { vertices[ first ].position };
                auto const &b { vertices[ first + 1 ].position };
                auto const &c { vertices[ first + 2 ].position };
                forFinest(
                    finestSpan( std::min( { a.x, b.x, c.x } ), std::max( { a.x, b.x, c.x } ) ),
                    finestSpan( std::min( { a.z, b.z, c.z } ), std::max( { a.z, b.z, c.z } ) ),
                    [ this, surface, first ]( finest_key const &Key ) { m_triangles[ Key ].push_back( { surface, first } ); } );
            }
        }
    }

    void bucketChunks() {
        for( auto const &key : m_terrain.chunks ) {
            auto const low { heightmap::chunk_corner( key ) };
            forFinest(
                finestSpan( low.x, low.x + heightmap::chunk_size ),
                finestSpan( low.y, low.y + heightmap::chunk_size ),
                [ this, &key ]( finest_key const &Key ) { m_chunks[ Key ].push_back( key ); } );
        }
    }

    std::optional<Tile> build( world_geometry::tile_id const Tile ) {
        if( Tile.level() == finestLevel ) {
            return sample( Tile );
        }
        std::array<std::optional<height_layer::Tile>, 4> children;
        auto any { false };
        auto const ids { Tile.children() };
        for( std::size_t index = 0; index < ids.size(); ++index ) {
            children[ index ] = build( ids[ index ] );
            any = any || children[ index ].has_value();
        }
        if( false == any ) { return std::nullopt; }
        auto parent { halve( Tile, children ) };
        for( auto &child : children ) {
            if( child.has_value() ) { m_emit( std::move( *child ) ); }
        }
        return parent;
    }

    // a finest tile, of the heightmap where it reaches the tile and of the triangles elsewhere
    std::optional<height_layer::Tile> sample( world_geometry::tile_id const Tile ) {
        auto const place { Tile.to_face_ij() };
        finest_key const key { static_cast<int>( place.i ), static_cast<int>( place.j ) };
        auto const chunks { m_chunks.find( key ) };
        auto const triangles { m_triangles.find( key ) };
        if( ( chunks == m_chunks.end() ) && ( triangles == m_triangles.end() ) ) { return std::nullopt; }
        auto const spacing { chunks != m_chunks.end() ? heightmapSpacing : m_trianglespacing };
        Grid grid { Tile, static_cast<int>( std::lround( finestSide / spacing ) ) + 1 };
        if( chunks != m_chunks.end() ) {
            coverByHeightmap( grid, chunks->second );
        }
        if( triangles != m_triangles.end() ) {
            for( auto const &triangle : triangles->second ) {
                auto const &surface { m_surfaces[ triangle.surface ] };
                grid.Add( surface.vertices[ triangle.first ].position, surface.vertices[ triangle.first + 1 ].position, surface.vertices[ triangle.first + 2 ].position, surface.material );
            }
        }
        return finish( Tile, grid );
    }

    void coverByHeightmap( Grid &Grid, std::vector<heightmap::chunk_key> const &Keys ) const {
        std::map<heightmap::chunk_key, std::shared_ptr<heightmap::chunk_data const>> chunks;
        for( auto const &key : Keys ) {
            if( auto chunk { m_terrain.read( key ) }; ( chunk != nullptr ) && chunk->valid() ) {
                chunks.emplace( key, std::move( chunk ) );
            }
        }
        for( auto iz = 0; iz < Grid.samples; ++iz ) {
            for( auto ix = 0; ix < Grid.samples; ++ix ) {
                coverNode( Grid, ix, iz, chunks );
            }
        }
    }

    // the node of the chunk which holds it, the first of those around it whose edge it is on, unless it's cut out there
    void coverNode( Grid &Grid, int const Ix, int const Iz, std::map<heightmap::chunk_key, std::shared_ptr<heightmap::chunk_data const>> const &Chunks ) const {
        auto const x { Grid.X( Ix ) };
        auto const z { Grid.Z( Iz ) };
        auto const at { heightmap::chunk_at( x, z ) };
        for( auto const &key : { at, heightmap::chunk_key { at.first - 1, at.second }, heightmap::chunk_key { at.first, at.second - 1 }, heightmap::chunk_key { at.first - 1, at.second - 1 } } ) {
            auto const found { Chunks.find( key ) };
            if( ( found == Chunks.end() ) || ( false == found->second->contains( x, z ) ) ) { continue; }
            auto const &chunk { *found->second };
            if( chunk.hole_at( x, z ) ) { return; }
            auto const node { Grid.Index( Ix, Iz ) };
            Grid.heights[ node ] = chunk.height_at( x, z );
            auto const layer { chunk.layers[ paintedSlot( chunk, x, z ) ] };
            Grid.materials[ node ] = layerMaterial( layer );
            Grid.covered[ node ] = 2;
            return;
        }
    }

    // the name of the material of a layer of the heightmap; a layer the palette of the terrain hasn't, as its first
    std::uint32_t layerMaterial( std::uint16_t const Layer ) const {
        if( Layer < m_layers.size() ) { return m_layers[ Layer ]; }
        return ( m_layers.empty() ? 0 : m_layers.front() );
    }

    // the tile of its children with half the resolution: the nodes of the children it falls on, a hole where they're holes or absent.
    // the nodes along the edges between the children are shared by them; the first that has one gives it
    static std::optional<height_layer::Tile> halve( world_geometry::tile_id const Tile, std::array<std::optional<height_layer::Tile>, 4> const &Children ) {
        int samples { 0 };
        for( auto const &child : Children ) {
            if( child.has_value() ) { samples = std::max( samples, static_cast<int>( child->samples ) ); }
        }
        auto const parent { Tile.to_face_ij() };
        std::array<height_layer::Tile const *, 4> quadrants {}; // by 2 · z + x
        auto const childIds { Tile.children() };
        for( std::size_t index = 0; index < Children.size(); ++index ) {
            if( false == Children[ index ].has_value() ) { continue; }
            auto const place { childIds[ index ].to_face_ij() };
            quadrants[ 2 * ( place.j - 2 * parent.j ) + ( place.i - 2 * parent.i ) ] = &*Children[ index ];
        }
        Grid grid { Tile, samples };
        auto const half { ( samples - 1 ) / 2 };
        for( auto iz = 0; iz < samples; ++iz ) {
            for( auto ix = 0; ix < samples; ++ix ) {
                takeNode( grid, ix, iz, half, quadrants );
            }
        }
        return finish( Tile, grid );
    }

    static void takeNode( Grid &Grid, int const Ix, int const Iz, int const Half, std::array<height_layer::Tile const *, 4> const &Quadrants ) {
        for( auto const qz : { 0, 1 } ) {
            for( auto const qx : { 0, 1 } ) {
                auto const *child { Quadrants[ 2 * qz + qx ] };
                auto const lx { Ix - qx * Half };
                auto const lz { Iz - qz * Half };
                if( ( child == nullptr ) || ( lx < 0 ) || ( lx > Half ) || ( lz < 0 ) || ( lz > Half ) ) { continue; }
                // the child has as many nodes as the parent, or half as many with the same spacing
                auto const ratio { ( child->samples - 1 ) / Half };
                auto const node { static_cast<std::size_t>( lz * ratio ) * child->samples + static_cast<std::size_t>( lx * ratio ) };
                if( child->Hole( node ) ) { continue; }
                auto const index { Grid.Index( Ix, Iz ) };
                Grid.heights[ index ] = child->heights[ node ];
                Grid.materials[ index ] = child->palette[ child->colour[ node ] ];
                Grid.covered[ index ] = 1;
                return;
            }
        }
    }

    std::vector<Surface> const &m_surfaces;
    Heightmap const &m_terrain;
    double m_trianglespacing;
    std::function<void( height_layer::Tile && )> const &m_emit;
    std::vector<std::uint32_t> m_layers; // the names of the materials of the layers of the heightmap
    std::map<finest_key, std::vector<TriangleRef>> m_triangles;
    std::map<finest_key, std::vector<heightmap::chunk_key>> m_chunks;
};

template <typename Value_>
void appendValue( std::vector<std::byte> &Data, Value_ const &Value ) {
    static_assert( std::is_trivially_copyable_v<Value_> );
    auto const offset { Data.size() };
    Data.resize( offset + sizeof( Value_ ) );
    std::memcpy( Data.data() + offset, &Value, sizeof( Value_ ) );
}

template <typename Value_>
void appendValues( std::vector<std::byte> &Data, std::vector<Value_> const &Values ) {
    auto const *bytes { reinterpret_cast<std::byte const *>( Values.data() ) };
    Data.insert( Data.end(), bytes, bytes + Values.size() * sizeof( Value_ ) );
}

// the values of a chunk read one after another; a read past its end fails, and so does every read after it
class ChunkReader {
public:
    explicit ChunkReader( std::vector<std::byte> const &Data ) : m_data { Data } {}

    template <typename Value_>
    bool Read( Value_ &Value ) {
        static_assert( std::is_trivially_copyable_v<Value_> );
        return Bytes( &Value, sizeof( Value_ ) );
    }
    template <typename Value_>
    bool Read( std::vector<Value_> &Values, std::size_t const Count ) {
        if( ( false == m_good ) || ( Left() / sizeof( Value_ ) < Count ) ) {
            m_good = false;
            return false;
        }
        Values.resize( Count );
        return Bytes( Values.data(), Count * sizeof( Value_ ) );
    }
    // the next bytes, taken as they are
    bool Take( std::size_t const Count, std::vector<std::uint8_t> &Bytes_ ) {
        if( ( false == m_good ) || ( Left() < Count ) ) {
            m_good = false;
            return false;
        }
        auto const *first { reinterpret_cast<std::uint8_t const *>( m_data.data() + m_offset ) };
        Bytes_.assign( first, first + Count );
        m_offset += Count;
        return true;
    }
    // the byte coming next, not read yet
    bool Peek( std::uint8_t &Value ) const {
        if( ( false == m_good ) || ( Left() < 1 ) ) { return false; }
        Value = static_cast<std::uint8_t>( m_data[ m_offset ] );
        return true;
    }
    bool Whole() const {
        return m_good && ( m_offset == m_data.size() ); }
    std::size_t Left() const {
        return m_data.size() - m_offset; }

private:
    bool Bytes( void *Target, std::size_t const Count ) {
        if( ( false == m_good ) || ( Left() < Count ) ) {
            m_good = false;
            return false;
        }
        if( Count > 0 ) { std::memcpy( Target, m_data.data() + m_offset, Count ); }
        m_offset += Count;
        return true;
    }

    std::vector<std::byte> const &m_data;
    std::size_t m_offset { 0 };
    bool m_good { true };
};

// the largest tile a chunk may hold: 4096 metres between its nodes would do for a whole face, a node a metre for the finest
constexpr std::uint16_t samplesLimit { 4097 };

bool readHeights( ChunkReader &Input, std::size_t const Count, std::vector<float> &Heights ) {
    std::uint8_t encoding { 0 };
    if( false == Input.Peek( encoding ) ) { return false; }
    auto const size { encoding == 1 ? 1 + 4 * Count : 1 + 4 + 2 * Count };
    std::vector<std::uint8_t> data;
    return Input.Take( size, data ) && heightmap::decode_heights( data, Count, Heights )
        && std::ranges::all_of( Heights, []( float const Height ) { return std::isfinite( Height ); } );
}

bool readPalette( ChunkReader &Input, std::size_t const Count, Tile &Tile ) {
    std::uint16_t entries { 0 };
    if( ( false == Input.Read( entries ) ) || ( entries == 0 ) || ( entries > paletteLimit ) ) { return false; }
    return Input.Read( Tile.palette, entries ) && Input.Read( Tile.colour, Count )
        && std::ranges::all_of( Tile.colour, [ entries ]( std::uint8_t const Colour ) { return Colour < entries; } );
}

} // namespace

glm::dvec2 Tile::Corner() const {
    return corner( tile );
}

bool Tile::HeightAt( double const X, double const Z, double &Height ) const {
    if( ( samples < 2 ) || ( heights.size() != static_cast<std::size_t>( samples ) * samples ) ) { return false; }
    auto const low { Corner() };
    auto const fx { ( X - low.x ) / spacing };
    auto const fz { ( Z - low.y ) / spacing };
    auto const cells { samples - 1 };
    if( ( fx < 0.0 ) || ( fz < 0.0 ) || ( fx > cells ) || ( fz > cells ) ) { return false; }
    auto const ix { std::min( static_cast<int>( fx ), cells - 1 ) };
    auto const iz { std::min( static_cast<int>( fz ), cells - 1 ) };
    auto const tx { fx - ix };
    auto const tz { fz - iz };
    auto const node = [ this ]( int const Column, int const Row ) { return static_cast<std::size_t>( Row ) * samples + Column; };
    // the cells are cut along the diagonal from (x0, z1) to (x1, z0), as chunk_data::height_at() cuts them
    auto const lower { tx + tz <= 1.0 };
    auto const corner0 { lower ? node( ix, iz ) : node( ix + 1, iz + 1 ) };
    auto const cornerx { lower ? node( ix + 1, iz ) : node( ix, iz + 1 ) };
    auto const cornerz { lower ? node( ix, iz + 1 ) : node( ix + 1, iz ) };
    if( Hole( corner0 ) || Hole( cornerx ) || Hole( cornerz ) ) { return false; }
    auto const h0 { static_cast<double>( heights[ corner0 ] ) };
    if( lower ) {
        Height = h0 + tx * ( heights[ cornerx ] - h0 ) + tz * ( heights[ cornerz ] - h0 );
    }
    else {
        Height = h0 + ( 1.0 - tx ) * ( heights[ cornerx ] - h0 ) + ( 1.0 - tz ) * ( heights[ cornerz ] - h0 );
    }
    return true;
}

world_cache::chunk Encode( Tile const &Tile ) {

    world_cache::chunk chunk { heightsTag, Tile.holes.empty() ? 0u : holesFlag, {} };
    auto &data { chunk.data };
    appendValue( data, Tile.samples );
    appendValue( data, Tile.spacing );
    std::vector<std::uint8_t> heights;
    heightmap::encode_heights( Tile.heights, heights );
    appendValues( data, heights );
    appendValue( data, static_cast<std::uint16_t>( Tile.palette.size() ) );
    appendValues( data, Tile.palette );
    appendValues( data, Tile.colour );
    appendValues( data, Tile.holes );
    appendValue( data, Tile.yMin );
    appendValue( data, Tile.yMax );
    return chunk;
}

bool Decode( world_cache::chunk const &Chunk, Tile &Tile ) {

    height_layer::Tile tile;
    tile.tile = Tile.tile;
    ChunkReader input { Chunk.data };
    auto read {
        ( Chunk.tag == heightsTag ) && input.Read( tile.samples ) && ( tile.samples >= 2 ) && ( tile.samples <= samplesLimit )
        && input.Read( tile.spacing ) && std::isfinite( tile.spacing ) && ( tile.spacing > 0.f ) };
    auto const count { static_cast<std::size_t>( tile.samples ) * tile.samples };
    read = read && readHeights( input, count, tile.heights ) && readPalette( input, count, tile );
    if( read && ( ( Chunk.flags & holesFlag ) != 0 ) ) {
        read = input.Read( tile.holes, count ) && std::ranges::all_of( tile.holes, []( std::uint8_t const Value ) { return ( Value == 0 ) || ( Value == hole ); } );
    }
    read = read && input.Read( tile.yMin ) && input.Read( tile.yMax ) && std::isfinite( tile.yMin ) && std::isfinite( tile.yMax ) && input.Whole();
    Tile = ( read ? std::move( tile ) : height_layer::Tile {} );
    return read;
}

bool TerrainFile( std::string_view const Name ) {

    std::string name { Name };
    std::ranges::transform( name, name.begin(), []( unsigned char const Character ) { return static_cast<char>( std::tolower( Character ) ); } );
    return name.ends_with( "_ter.scm" ) || name.ends_with( ".txtf" );
}

void Build( std::vector<Surface> const &Surfaces, Heightmap const &Terrain, double const TriangleSpacing, std::vector<std::string> &Names, std::function<void( Tile && )> const &Emit ) {

    Builder { Surfaces, Terrain, TriangleSpacing, Names, Emit }.Run();
}

std::string Write( std::ostream &Output, std::vector<Surface> const &Surfaces, Heightmap const &Terrain, std::vector<std::string> Names, std::uint64_t const Engine, std::uint64_t const Source, Summary &Summary ) {

    world_cache::file_contents contents;
    contents.header.body = world_geometry::body::plane();
    contents.header.layer = world_cache::layer_kind::terrain_heights;
    contents.header.tile_level = static_cast<std::uint8_t>( finestLevel );
    contents.header.lod_count = static_cast<std::uint8_t>( finestLevel - coarsestLevel + 1 );
    contents.header.engine_hash = Engine;
    contents.header.source_hash = Source;
    Summary = {};
    Summary.tiles.assign( contents.header.lod_count, 0 );
    std::vector<world_cache::packed_tile> packed;
    std::string failure;
    Build( Surfaces, Terrain, triangleSpacing, Names, [ &contents, &packed, &failure, &Summary ]( Tile &&Tile ) {
        if( false == failure.empty() ) { return; }
        world_cache::tile_block block;
        block.tile = Tile.tile;
        block.lod = static_cast<std::uint8_t>( finestLevel - Tile.tile.level() );
        block.y_min = Tile.yMin;
        block.y_max = Tile.yMax;
        block.chunks.push_back( Encode( Tile ) );
        failure = world_cache::pack_tile( block, contents.header.lod_count, packed.emplace_back() );
        ++Summary.tiles[ block.lod ];
        Summary.bytes += packed.back().bytes.size();
        if( block.lod == 0 ) {
            auto const holes { std::ranges::count( Tile.holes, hole ) };
            Summary.holes += ( holes > 0 ? 1 : 0 );
            Summary.area += static_cast<double>( Tile.heights.size() - static_cast<std::size_t>( holes ) ) * Tile.spacing * Tile.spacing / 1e6;
        } } );
    if( false == failure.empty() ) { return failure; }
    contents.names = std::move( Names );
    return world_cache::write( Output, contents, std::move( packed ) );
}

std::uint64_t EngineHash( std::uint64_t const Build ) {

    // the layout of the tiles: the chunk above, the spacings and the levels
    return world_logic_cache::fnv1a( "height layer 1", Build );
}

std::string FileName( std::string const &Sceneryfolder, std::string const &Scenariofile ) {

    auto name { shape_blocks::FileName( Sceneryfolder, Scenariofile ) };
    name.resize( name.size() - std::string_view { ".shapes.eu07" }.size() );
    return name + ".heights.eu07";
}

} // namespace scene::height_layer
