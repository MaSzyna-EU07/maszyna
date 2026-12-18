/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "scene/shapeblocks.h"

#include "model/vertex.h"
#include "scene/prefabblocks.h"
#include "scene/sharedcache.h"
#include "world/worldlogiccache.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cctype>
#include <cmath>
#include <cstring>
#include <iterator>
#include <numeric>
#include <ostream>
#include <type_traits>

namespace scene::shape_blocks {

namespace {

// the streams go to the file as the gpu takes them, little-endian as every machine the game runs on
static_assert( std::endian::native == std::endian::little, "the streams of the blocks are copied as they are in memory" );
static_assert( sizeof( glm::vec3 ) == 12 );
static_assert( sizeof( gfx::compact_attributes ) == 16 );
static_assert( sizeof( gfx::vertex_userdata ) == 16 );
static_assert( sizeof( gfx::basic_index ) == 4 );

// the level of the tiles the sections are kept under, EU07_SECTIONTILELEVEL of scene/scene.h
constexpr int sectionTileLevel { 14 };
constexpr std::uint32_t translucentFlag { 1 };
constexpr std::uint32_t userdataFlag { 2 };
// the fields of a shape in the table, uint32 each (the hash of its source two)
constexpr std::size_t recordWords { 9 };

void appendWord( std::vector<std::byte> &Data, std::uint32_t const Value ) {
    for( int shift = 0; shift < 32; shift += 8 ) {
        Data.push_back( static_cast<std::byte>( ( Value >> shift ) & 0xFF ) );
    }
}

std::uint32_t readWord( std::vector<std::byte> const &Data, std::size_t const Offset ) {
    std::uint32_t value { 0 };
    for( int index = 0; index < 4; ++index ) {
        value |= static_cast<std::uint32_t>( Data[ Offset + index ] ) << ( 8 * index );
    }
    return value;
}

// a word into the hash of the source of a shape, the round of MurmurHash3 x64: the hash runs over every vertex of a section when
// it's first drawn, so it takes them a word at a time rather than byte by byte
std::uint64_t hashWord( std::uint64_t const Hash, std::uint64_t Word ) {
    Word *= 0x87C3'7B91'1142'53D5ull;
    Word = std::rotl( Word, 31 );
    Word *= 0x4CF5'AD43'2745'937Full;
    return std::rotl( Hash ^ Word, 27 ) * 5 + 0x52DC'E729ull;
}

std::uint64_t hashWord( std::uint64_t const Hash, double const Value ) {
    return hashWord( Hash, std::bit_cast<std::uint64_t>( Value ) );
}

std::uint64_t hashWord( std::uint64_t const Hash, float const Low, float const High ) {
    return hashWord( Hash, std::bit_cast<std::uint32_t>( Low ) | ( std::uint64_t { std::bit_cast<std::uint32_t>( High ) } << 32 ) );
}

std::uint64_t hashPoint( std::uint64_t const Hash, glm::dvec3 const &Point ) {
    return hashWord( hashWord( hashWord( Hash, Point.x ), Point.y ), Point.z );
}

template <typename Element_>
world_cache::chunk streamChunk( std::uint32_t const Tag, std::vector<Element_> const &Stream ) {
    world_cache::chunk chunk { Tag, 0, std::vector<std::byte>( Stream.size() * sizeof( Element_ ) ) };
    if( false == Stream.empty() ) {
        std::memcpy( chunk.data.data(), Stream.data(), chunk.data.size() );
    }
    return chunk;
}

// the stream of the chunk. returns: false when its size isn't a whole number of elements
template <typename Element_>
bool readStream( world_cache::chunk const &Chunk, std::vector<Element_> &Stream ) {
    if( Chunk.data.size() % sizeof( Element_ ) != 0 ) { return false; }
    Stream.resize( Chunk.data.size() / sizeof( Element_ ) );
    if( false == Stream.empty() ) {
        std::memcpy( Stream.data(), Chunk.data.data(), Chunk.data.size() );
    }
    return true;
}

bool readShapes( world_cache::chunk const &Chunk, std::vector<ShapeRecord> &Shapes ) {
    auto const &data { Chunk.data };
    if( data.size() < 4 ) { return false; }
    auto const count { readWord( data, 0 ) };
    if( ( data.size() - 4 ) / ( recordWords * 4 ) != count || ( data.size() - 4 ) % ( recordWords * 4 ) != 0 ) { return false; }
    Shapes.resize( count );
    std::size_t offset { 4 };
    for( auto &shape : Shapes ) {
        shape.material = readWord( data, offset );
        shape.sourceVertices = readWord( data, offset + 4 );
        auto const flags { readWord( data, offset + 8 ) };
        shape.translucent = ( flags & translucentFlag ) != 0;
        shape.userdata = ( flags & userdataFlag ) != 0;
        shape.source = readWord( data, offset + 12 ) | ( std::uint64_t { readWord( data, offset + 16 ) } << 32 );
        shape.firstVertex = readWord( data, offset + 20 );
        shape.vertexCount = readWord( data, offset + 24 );
        shape.firstIndex = readWord( data, offset + 28 );
        shape.indexCount = readWord( data, offset + 32 );
        offset += recordWords * 4;
    }
    return true;
}

// the bytes of the value appended, as it lies in memory (little-endian, as asserted above)
template <typename Value_>
void appendValue( std::vector<std::byte> &Data, Value_ const &Value ) {
    static_assert( std::is_trivially_copyable_v<Value_> );
    auto const offset { Data.size() };
    Data.resize( offset + sizeof( Value_ ) );
    std::memcpy( Data.data() + offset, &Value, sizeof( Value_ ) );
}

// the values of a chunk read one after another; a read past its end fails, and so does every read after it
class ChunkReader {
public:
    explicit ChunkReader( std::vector<std::byte> const &Data ) : m_data { Data } {}

    template <typename Value_>
    bool Read( Value_ &Value ) {
        static_assert( std::is_trivially_copyable_v<Value_> );
        if( ( false == m_good ) || ( m_data.size() - m_offset < sizeof( Value_ ) ) ) {
            m_good = false;
            return false;
        }
        std::memcpy( &Value, m_data.data() + m_offset, sizeof( Value_ ) );
        m_offset += sizeof( Value_ );
        return true;
    }
    bool ReadText( std::string &Text ) {
        std::uint32_t length { 0 };
        if( ( false == Read( length ) ) || ( m_data.size() - m_offset < length ) ) {
            m_good = false;
            return false;
        }
        Text.assign( reinterpret_cast<char const *>( m_data.data() + m_offset ), length );
        m_offset += length;
        return true;
    }
    // whether every value was read and nothing is left
    bool Whole() const {
        return m_good && ( m_offset == m_data.size() ); }
    std::size_t Left() const {
        return m_data.size() - m_offset; }

private:
    std::vector<std::byte> const &m_data;
    std::size_t m_offset { 0 };
    bool m_good { true };
};

template <glm::length_t Length_, typename Element_>
bool isFinite( glm::vec<Length_, Element_> const &Value ) {
    for( glm::length_t index = 0; index < Length_; ++index ) {
        if( false == std::isfinite( Value[ index ] ) ) { return false; }
    }
    return true;
}

world_cache::chunk nodesChunk( SectionBlock const &Block ) {
    world_cache::chunk chunk { nodesTag, 0, {} };
    auto &data { chunk.data };
    appendValue( data, static_cast<std::uint32_t>( Block.cells.size() ) );
    for( auto const &cell : Block.cells ) {
        appendValue( data, cell.cell );
        appendValue( data, cell.radius );
    }
    appendValue( data, static_cast<std::uint32_t>( Block.nodes.size() ) );
    for( auto const &node : Block.nodes ) {
        appendValue( data, node.cell );
        appendValue( data, static_cast<std::uint32_t>( node.name.size() ) );
        auto const *name { reinterpret_cast<std::byte const *>( node.name.data() ) };
        data.insert( data.end(), name, name + node.name.size() );
        appendValue( data, node.center );
        appendValue( data, node.radius );
        appendValue( data, node.rangeMinSquared );
        appendValue( data, node.rangeMaxSquared );
        appendValue( data, static_cast<std::uint8_t>( node.visible ? 1 : 0 ) );
        appendValue( data, node.diffuse );
        appendValue( data, node.ambient );
        appendValue( data, node.specular );
        appendValue( data, node.origin );
    }
    return chunk;
}

bool readNode( ChunkReader &Input, ShapeNode &Node ) {
    std::uint8_t visible { 0 };
    auto const read {
        Input.Read( Node.cell ) && Input.ReadText( Node.name ) && Input.Read( Node.center ) && Input.Read( Node.radius )
        && Input.Read( Node.rangeMinSquared ) && Input.Read( Node.rangeMaxSquared ) && Input.Read( visible )
        && Input.Read( Node.diffuse ) && Input.Read( Node.ambient ) && Input.Read( Node.specular ) && Input.Read( Node.origin ) };
    Node.visible = ( visible != 0 );
    // the places reach the renderer and the culling: none that isn't finite. the ranges may be the largest double, not a NaN
    return read && isFinite( Node.center ) && std::isfinite( Node.radius ) && isFinite( Node.origin )
        && ( false == std::isnan( Node.rangeMinSquared ) ) && ( false == std::isnan( Node.rangeMaxSquared ) )
        && isFinite( Node.diffuse ) && isFinite( Node.ambient ) && isFinite( Node.specular );
}

// the least a node takes in the chunk, with an empty name: what a count of them can't go past
constexpr std::size_t nodeMinimum { 4 + 4 + 24 + 4 + 8 + 8 + 1 + 3 * 16 + 24 };

bool readNodes( world_cache::chunk const &Chunk, SectionBlock &Block ) {
    ChunkReader input { Chunk.data };
    std::uint32_t count { 0 };
    if( ( false == input.Read( count ) ) || ( count > input.Left() / 8 ) ) { return false; }
    Block.cells.resize( count );
    for( auto &cell : Block.cells ) {
        if( ( false == input.Read( cell.cell ) ) || ( false == input.Read( cell.radius ) ) || ( false == std::isfinite( cell.radius ) ) ) { return false; }
    }
    if( ( false == input.Read( count ) ) || ( count > input.Left() / nodeMinimum ) ) { return false; }
    Block.nodes.resize( count );
    return std::ranges::all_of( Block.nodes, [ &input ]( ShapeNode &Node ) { return readNode( input, Node ); } ) && input.Whole();
}

bool finitePosition( glm::vec3 const &Value ) {
    return std::isfinite( Value.x ) && std::isfinite( Value.y ) && std::isfinite( Value.z );
}

bool finiteAttributes( gfx::compact_attributes const &Value ) {
    return std::isfinite( Value.texture.x ) && std::isfinite( Value.texture.y );
}

bool finiteUserdata( gfx::vertex_userdata const &Value ) {
    return std::isfinite( Value.data.x ) && std::isfinite( Value.data.y ) && std::isfinite( Value.data.z ) && std::isfinite( Value.data.w );
}

// whether the ranges of the shape lie in the streams, and its indices within its vertices
bool shapeFits( ShapeRecord const &Shape, SectionBlock const &Block ) {
    if( Shape.vertexCount == 0 ) {
        return ( Shape.indexCount == 0 );
    }
    if( ( Shape.userdata && Block.userdata.empty() )
     || ( std::uint64_t { Shape.firstVertex } + Shape.vertexCount > Block.positions.size() )
     || ( std::uint64_t { Shape.firstIndex } + Shape.indexCount > Block.indices.size() )
     || ( Shape.indexCount == 0 ) || ( Shape.indexCount % 3 != 0 ) ) {
        return false;
    }
    auto const first { Block.indices.begin() + Shape.firstIndex };
    return std::ranges::all_of( first, first + Shape.indexCount, [ count = Shape.vertexCount ]( gfx::basic_index const Index ) { return Index < count; } );
}

// the bytes of a segment in the chunk of the segments
constexpr std::size_t segmentBytes { 32 };

world_cache::chunk segmentsChunk( SectionBlock const &Block ) {
    world_cache::chunk chunk { segmentsTag, 0, {} };
    auto &data { chunk.data };
    appendValue( data, static_cast<std::uint32_t>( Block.segments.size() ) );
    for( auto const &list : Block.segments ) {
        appendValue( data, static_cast<std::uint32_t>( list.size() ) );
        for( auto const &segment : list ) {
            appendValue( data, segment.prefab );
            if( segment.prefab == Segment::own ) {
                appendValue( data, segment.firstVertex );
                appendValue( data, segment.vertexCount );
                appendValue( data, segment.firstIndex );
                appendValue( data, segment.indexCount );
                appendValue( data, std::array<std::uint32_t, 3> {} );
            }
            else {
                appendValue( data, segment.rotation );
                appendValue( data, segment.offset );
                appendValue( data, std::uint32_t { 0 } );
            }
        }
    }
    return chunk;
}

bool readSegment( ChunkReader &Input, Segment &Item ) {
    if( false == Input.Read( Item.prefab ) ) { return false; }
    if( Item.prefab == Segment::own ) {
        std::array<std::uint32_t, 3> reserved {};
        return Input.Read( Item.firstVertex ) && Input.Read( Item.vertexCount ) && Input.Read( Item.firstIndex ) && Input.Read( Item.indexCount )
            && Input.Read( reserved );
    }
    std::uint32_t reserved { 0 };
    return Input.Read( Item.rotation ) && Input.Read( Item.offset ) && Input.Read( reserved )
        && isFinite( Item.rotation ) && isFinite( Item.offset );
}

bool readSegments( world_cache::chunk const &Chunk, SectionBlock &Block ) {
    ChunkReader input { Chunk.data };
    std::uint32_t count { 0 };
    if( ( false == input.Read( count ) ) || ( count > input.Left() / 4 ) ) { return false; }
    Block.segments.resize( count );
    for( auto &list : Block.segments ) {
        std::uint32_t segments { 0 };
        if( ( false == input.Read( segments ) ) || ( segments > input.Left() / segmentBytes ) ) { return false; }
        list.resize( segments );
        if( false == std::ranges::all_of( list, [ &input ]( Segment &Item ) { return readSegment( input, Item ); } ) ) { return false; }
    }
    return input.Whole();
}

// appends the run of the shape's own triangles of the streams of the block to the mesh. returns: false when it doesn't lie in the
// streams, isn't whole triangles, or has an index outside its vertices
bool appendRun( Segment const &Run, SectionBlock const &Block, gfx::CompactMesh &Mesh ) {
    if( ( std::uint64_t { Run.firstVertex } + Run.vertexCount > Block.positions.size() )
     || ( std::uint64_t { Run.firstIndex } + Run.indexCount > Block.indices.size() )
     || ( Run.indexCount == 0 ) || ( Run.indexCount % 3 != 0 ) ) {
        return false;
    }
    auto const first { Block.indices.begin() + Run.firstIndex };
    auto const last { first + Run.indexCount };
    if( false == std::ranges::all_of( first, last, [ count = Run.vertexCount ]( gfx::basic_index const Index ) { return Index < count; } ) ) { return false; }
    auto const base { static_cast<gfx::basic_index>( Mesh.positions.size() ) };
    auto const vertices { Block.positions.begin() + Run.firstVertex };
    Mesh.positions.insert( Mesh.positions.end(), vertices, vertices + Run.vertexCount );
    auto const frames { Block.attributes.begin() + Run.firstVertex };
    Mesh.attributes.insert( Mesh.attributes.end(), frames, frames + Run.vertexCount );
    std::transform( first, last, std::back_inserter( Mesh.indices ), [ base ]( gfx::basic_index const Index ) { return base + Index; } );
    return true;
}

// the mesh of a shape of the record put together of its segments. returns: false when a segment doesn't fit (appendRun()), places
// a prefab that isn't there, or the mesh doesn't come to the counts of the record
bool assembleShape( ShapeRecord const &Record, std::vector<Segment> const &Segments, SectionBlock const &Block, std::vector<gfx::CompactMesh> const &Prefabs, gfx::CompactMesh &Mesh ) {
    for( auto const &segment : Segments ) {
        if( segment.prefab == Segment::own ) {
            if( false == appendRun( segment, Block, Mesh ) ) { return false; }
            continue;
        }
        if( segment.prefab >= Prefabs.size() ) { return false; }
        auto const &prefab { Prefabs[ segment.prefab ] };
        // a mesh larger than its record says is never made, whatever the file holds
        if( Mesh.positions.size() + prefab.positions.size() > Record.vertexCount ) { return false; }
        prefab_blocks::AppendPlaced( prefab, segment.rotation, segment.offset, Mesh );
    }
    return ( Mesh.positions.size() == Record.vertexCount ) && ( Mesh.indices.size() == Record.indexCount );
}

// the block with the meshes of its shapes held as segments put together, as it was before they were held so
bool assemble( SectionBlock &Block, std::vector<gfx::CompactMesh> const &Prefabs ) {
    if( ( Block.segments.size() != Block.shapes.size() )
     || ( Block.attributes.size() != Block.positions.size() )
     || ( ( false == Block.userdata.empty() ) && ( Block.userdata.size() != Block.positions.size() ) ) ) {
        return false;
    }
    SectionBlock assembled;
    for( std::size_t index = 0; index < Block.shapes.size(); ++index ) {
        auto const &record { Block.shapes[ index ] };
        gfx::CompactMesh mesh;
        if( Block.segments[ index ].empty() ) {
            if( false == shapeFits( record, Block ) ) { return false; }
            if( record.vertexCount > 0 ) {
                mesh = Block.Mesh( index );
            }
        }
        else if( false == assembleShape( record, Block.segments[ index ], Block, Prefabs, mesh ) ) {
            return false;
        }
        assembled.Add( record, mesh );
    }
    assembled.nodes = std::move( Block.nodes );
    assembled.cells = std::move( Block.cells );
    Block = std::move( assembled );
    return true;
}

} // namespace

bool WaterMaterial( std::string_view const Name ) {

    std::string name { Name };
    std::ranges::transform( name, name.begin(), []( unsigned char const Character ) { return static_cast<char>( std::tolower( Character ) ); } );
    return ( name.find( "water" ) != std::string::npos ) || ( name.find( "woda" ) != std::string::npos ) || ( name.find( "wody" ) != std::string::npos );
}

void SectionBlock::Add( ShapeRecord Record, gfx::CompactMesh const &Mesh ) {

    Record.firstVertex = static_cast<std::uint32_t>( positions.size() );
    Record.vertexCount = static_cast<std::uint32_t>( Mesh.positions.size() );
    Record.firstIndex = static_cast<std::uint32_t>( indices.size() );
    Record.indexCount = static_cast<std::uint32_t>( Mesh.indices.size() );
    Record.userdata = ( false == Mesh.userdata.empty() );
    if( Record.userdata && userdata.empty() ) {
        // the stream of the user data goes along all the vertices from the first shape with any
        userdata.resize( positions.size() );
    }
    positions.insert( positions.end(), Mesh.positions.begin(), Mesh.positions.end() );
    attributes.insert( attributes.end(), Mesh.attributes.begin(), Mesh.attributes.end() );
    indices.insert( indices.end(), Mesh.indices.begin(), Mesh.indices.end() );
    if( Record.userdata ) {
        userdata.insert( userdata.end(), Mesh.userdata.begin(), Mesh.userdata.end() );
    }
    else if( false == userdata.empty() ) {
        userdata.resize( positions.size() );
    }
    shapes.push_back( Record );
    if( false == segments.empty() ) {
        segments.emplace_back();
    }
}

void SectionBlock::Add( ShapeRecord Record, std::vector<MeshPart> const &Parts, std::vector<gfx::CompactMesh> const &Prefabs ) {

    // the shapes before it have no segments
    segments.resize( shapes.size() );
    Record.firstVertex = static_cast<std::uint32_t>( positions.size() );
    Record.firstIndex = static_cast<std::uint32_t>( indices.size() );
    Record.vertexCount = 0;
    Record.indexCount = 0;
    Record.userdata = false;
    std::vector<Segment> list;
    for( auto const &part : Parts ) {
        auto &segment { list.emplace_back() };
        segment.prefab = part.prefab;
        if( part.prefab != Segment::own ) {
            segment.rotation = part.rotation;
            segment.offset = part.offset;
            Record.vertexCount += static_cast<std::uint32_t>( Prefabs[ part.prefab ].positions.size() );
            Record.indexCount += static_cast<std::uint32_t>( Prefabs[ part.prefab ].indices.size() );
            continue;
        }
        segment.firstVertex = static_cast<std::uint32_t>( positions.size() );
        segment.vertexCount = static_cast<std::uint32_t>( part.own.positions.size() );
        segment.firstIndex = static_cast<std::uint32_t>( indices.size() );
        segment.indexCount = static_cast<std::uint32_t>( part.own.indices.size() );
        Record.vertexCount += segment.vertexCount;
        Record.indexCount += segment.indexCount;
        positions.insert( positions.end(), part.own.positions.begin(), part.own.positions.end() );
        attributes.insert( attributes.end(), part.own.attributes.begin(), part.own.attributes.end() );
        indices.insert( indices.end(), part.own.indices.begin(), part.own.indices.end() );
        if( false == userdata.empty() ) {
            userdata.resize( positions.size() );
        }
    }
    shapes.push_back( Record );
    segments.push_back( std::move( list ) );
}

gfx::CompactMesh SectionBlock::Mesh( std::size_t const Shape ) const {

    auto const &shape { shapes[ Shape ] };
    gfx::CompactMesh mesh;
    auto const vertices { positions.begin() + shape.firstVertex };
    mesh.positions.assign( vertices, vertices + shape.vertexCount );
    auto const frames { attributes.begin() + shape.firstVertex };
    mesh.attributes.assign( frames, frames + shape.vertexCount );
    auto const first { indices.begin() + shape.firstIndex };
    mesh.indices.assign( first, first + shape.indexCount );
    if( shape.userdata ) {
        auto const data { userdata.begin() + shape.firstVertex };
        mesh.userdata.assign( data, data + shape.vertexCount );
    }
    return mesh;
}

gfx::bank_data BankData( SectionBlock const &Block ) {

    gfx::bank_data data;
    for( std::size_t index = 0; index < Block.shapes.size(); ++index ) {
        if( Block.shapes[ index ].vertexCount == 0 ) { continue; }
        auto mesh { Block.Mesh( index ) };
        auto &chunk { data.emplace_back() };
        chunk.indices = std::move( mesh.indices );
        chunk.positions = std::move( mesh.positions );
        chunk.attributes = std::move( mesh.attributes );
        chunk.userdata = std::move( mesh.userdata );
    }
    return data;
}

std::uint64_t SourceHash( std::vector<world_vertex> const &Vertices, gfx::userdata_array const &Userdata, glm::dvec3 const &Origin ) {

    auto hash { hashPoint( world_logic_cache::fnv1a( {} ), Origin ) };
    for( auto const &vertex : Vertices ) {
        hash = hashPoint( hash, vertex.position );
        hash = hashWord( hash, vertex.normal.x, vertex.normal.y );
        hash = hashWord( hash, vertex.normal.z, vertex.texture.x );
        hash = hashWord( hash, vertex.texture.y, 0.f );
    }
    for( auto const &data : Userdata ) {
        hash = hashWord( hash, data.data.x, data.data.y );
        hash = hashWord( hash, data.data.z, data.data.w );
    }
    // the final mix of MurmurHash3, so that every bit of the last words reaches the whole hash
    hash ^= hash >> 33;
    hash *= 0xFF51'AFD7'ED55'8CCDull;
    hash ^= hash >> 33;
    hash *= 0xC4CE'B9FE'1A85'EC53ull;
    return hash ^ ( hash >> 33 );
}

std::vector<world_cache::chunk> Encode( SectionBlock const &Block ) {

    world_cache::chunk table { shapesTag, 0, {} };
    table.data.reserve( 4 + Block.shapes.size() * recordWords * 4 );
    appendWord( table.data, static_cast<std::uint32_t>( Block.shapes.size() ) );
    for( auto const &shape : Block.shapes ) {
        appendWord( table.data, shape.material );
        appendWord( table.data, shape.sourceVertices );
        appendWord( table.data, ( shape.translucent ? translucentFlag : 0 ) | ( shape.userdata ? userdataFlag : 0 ) );
        appendWord( table.data, static_cast<std::uint32_t>( shape.source & 0xFFFF'FFFFu ) );
        appendWord( table.data, static_cast<std::uint32_t>( shape.source >> 32 ) );
        appendWord( table.data, shape.firstVertex );
        appendWord( table.data, shape.vertexCount );
        appendWord( table.data, shape.firstIndex );
        appendWord( table.data, shape.indexCount );
    }
    std::vector<world_cache::chunk> chunks;
    chunks.push_back( std::move( table ) );
    chunks.push_back( streamChunk( positionsTag, Block.positions ) );
    chunks.push_back( streamChunk( attributesTag, Block.attributes ) );
    if( false == Block.userdata.empty() ) {
        chunks.push_back( streamChunk( userdataTag, Block.userdata ) );
    }
    chunks.push_back( streamChunk( indicesTag, Block.indices ) );
    if( false == Block.nodes.empty() ) {
        chunks.push_back( nodesChunk( Block ) );
    }
    if( false == Block.segments.empty() ) {
        chunks.push_back( segmentsChunk( Block ) );
    }
    return chunks;
}

bool Decode( std::vector<world_cache::chunk> const &Chunks, SectionBlock &Block, std::vector<gfx::CompactMesh> const &Prefabs ) {

    SectionBlock block;
    auto read { true };
    auto table { false };
    for( auto const &chunk : Chunks ) {
        switch( chunk.tag ) {
            case shapesTag:     { read = read && readShapes( chunk, block.shapes ); table = true; break; }
            case positionsTag:  { read = read && readStream( chunk, block.positions ); break; }
            case attributesTag: { read = read && readStream( chunk, block.attributes ); break; }
            case userdataTag:   { read = read && readStream( chunk, block.userdata ); break; }
            case indicesTag:    { read = read && readStream( chunk, block.indices ); break; }
            case nodesTag:      { read = read && readNodes( chunk, block ); break; }
            case segmentsTag:   { read = read && readSegments( chunk, block ); break; }
            default:            { break; } // a tag of a later layout
        }
    }
    if( read && table && ( false == block.segments.empty() ) ) {
        read = assemble( block, Prefabs );
    }
    auto const whole {
        read && table
        && ( block.attributes.size() == block.positions.size() )
        && ( block.userdata.empty() || ( block.userdata.size() == block.positions.size() ) )
        && ( block.nodes.empty() || ( block.nodes.size() == block.shapes.size() ) )
        && std::ranges::all_of( block.shapes, [ &block ]( ShapeRecord const &Shape ) { return shapeFits( Shape, block ); } )
        && std::ranges::all_of( block.positions, finitePosition )
        && std::ranges::all_of( block.attributes, finiteAttributes )
        && std::ranges::all_of( block.userdata, finiteUserdata ) };
    Block = ( whole ? std::move( block ) : SectionBlock {} );
    return whole;
}

std::vector<GroundShape> BlockGround( SectionBlock const &Block, std::vector<std::string> const &Names ) {

    std::vector<GroundShape> ground;
    if( Block.nodes.size() != Block.shapes.size() ) { return ground; }
    for( std::size_t index = 0; index < Block.shapes.size(); ++index ) {
        auto const &record { Block.shapes[ index ] };
        auto const water { ( record.material < Names.size() ) && WaterMaterial( Names[ record.material ] ) };
        if( ( record.vertexCount == 0 ) || ( record.translucent && ( false == water ) ) ) {
            // nothing the renderer is given, or not ground
            continue;
        }
        auto &shape { ground.emplace_back() };
        shape.origin = Block.nodes[ index ].origin;
        shape.translucent = record.translucent;
        shape.water = water;
        auto const vertices { Block.positions.begin() + record.firstVertex };
        shape.positions.assign( vertices, vertices + record.vertexCount );
        auto const first { Block.indices.begin() + record.firstIndex };
        shape.indices.assign( first, first + record.indexCount );
        shape.lowest = shape.positions.front();
        shape.highest = shape.positions.front();
        for( auto const &position : shape.positions ) {
            shape.lowest = glm::min( shape.lowest, position );
            shape.highest = glm::max( shape.highest, position );
        }
    }
    return ground;
}

std::optional<world_geometry::tile_id> SectionTile( int const Face, int const Row, int const Column ) {

    if( ( Row < 0 ) || ( Column < 0 ) ) { return std::nullopt; }
    auto const tile { world_geometry::tile_id::from_face_ij( Face, sectionTileLevel, static_cast<std::uint32_t>( Column ), static_cast<std::uint32_t>( Row ) ) };
    if( false == tile.valid() ) { return std::nullopt; }
    return tile;
}

std::uint64_t EngineHash( std::uint64_t const Build ) {

    // the layout of the blocks: the chunks above, the hash of the sources of the shapes and the welding of rendering/compactmesh.cpp
    return world_logic_cache::fnv1a( "shape blocks 3", Build );
}

std::string FileName( std::string const &Sceneryfolder, std::string const &Scenariofile, bool const Chosentrainsets ) {

    // named as the cache of the logic whose source hash it holds, so that each of those caches has one of its own
    auto name { world_logic_cache::file_name( Sceneryfolder, Scenariofile, Chosentrainsets ) };
    name.resize( name.size() - std::string_view { ".logic.eu07" }.size() );
    return name + ".shapes.eu07";
}

std::string Write( std::ostream &Output, std::vector<std::pair<world_geometry::tile_id, SectionBlock>> const &Blocks, std::vector<std::string> const &Names, std::uint64_t const Engine, std::uint64_t const Source ) {

    world_cache::file_contents contents;
    contents.header.body = world_geometry::body::plane();
    // the shapes of the sections: the terrain and the other triangles of the scenery
    contents.header.layer = world_cache::layer_kind::terrain_surface;
    contents.header.tile_level = static_cast<std::uint8_t>( sectionTileLevel );
    contents.header.engine_hash = Engine;
    contents.header.source_hash = Source;
    contents.names = Names;
    contents.tiles.reserve( Blocks.size() );
    for( auto const &[ tile, block ] : Blocks ) {
        auto &stored { contents.tiles.emplace_back() };
        stored.tile = tile;
        stored.chunks = Encode( block );
    }
    return world_cache::write( Output, contents );
}

std::string Write( std::ostream &Output, std::vector<PlacedBlock> Blocks, std::vector<std::string> const &Names, std::uint64_t const Engine, std::uint64_t const Source ) {

    std::vector<PackedBlock> packed;
    packed.reserve( Blocks.size() );
    for( auto &block : Blocks ) {
        if( auto const failure { Pack( std::move( block ), packed.emplace_back() ) }; false == failure.empty() ) { return failure; }
    }
    return Write( Output, std::move( packed ), Names, Engine, Source );
}

std::string Pack( PlacedBlock Block, PackedBlock &Packed ) {

    world_cache::tile_block tile;
    tile.tile = Block.tile;
    tile.chunks = std::move( Block.chunks );
    Packed.radius = Block.radius;
    return world_cache::PackTile( tile, world_cache::file_header {}.lod_count, Packed.tile );
}

std::string Write( std::ostream &Output, std::vector<PackedBlock> Blocks, std::vector<std::string> const &Names, std::uint64_t const Engine, std::uint64_t const Source ) {

    std::vector<std::pair<world_geometry::tile_id, float>> sections;
    sections.reserve( Blocks.size() );
    for( auto const &block : Blocks ) {
        sections.emplace_back( block.tile.entry.tile, block.radius );
    }
    return Write( Output, sections, FileOrder( sections ), Names, Engine, Source, [ &Blocks ]( std::size_t const Index, world_cache::PackedTile &Packed ) {
        Packed = std::move( Blocks[ Index ].tile );
        return std::string {}; } );
}

std::vector<std::size_t> FileOrder( std::vector<std::pair<world_geometry::tile_id, float>> const &Sections ) {

    std::vector<std::size_t> order( Sections.size() );
    std::iota( order.begin(), order.end(), std::size_t { 0 } );
    std::ranges::sort( order, {}, [ &Sections ]( std::size_t const Index ) { return Sections[ Index ].first.raw(); } );
    return order;
}

std::string Write( std::ostream &Output, std::vector<std::pair<world_geometry::tile_id, float>> const &Sections, std::vector<std::size_t> const &Order, std::vector<std::string> const &Names, std::uint64_t const Engine, std::uint64_t const Source, BlockPacker const &Pack ) {

    std::vector<gfx::CompactMesh> const none;
    return Write( Output, Sections, Order, FileHead { Names, Engine, Source, none }, Pack );
}

std::string Write( std::ostream &Output, std::vector<std::pair<world_geometry::tile_id, float>> const &Sections, std::vector<std::size_t> const &Order, FileHead const &Head, BlockPacker const &Pack ) {

    world_cache::file_contents contents;
    contents.header.body = world_geometry::body::plane();
    contents.header.layer = world_cache::layer_kind::terrain_surface;
    contents.header.tile_level = static_cast<std::uint8_t>( sectionTileLevel );
    contents.header.engine_hash = Head.engine;
    contents.header.source_hash = Head.source;
    contents.names = Head.names;
    world_cache::package_block sections { sectionsTag, {} };
    for( auto const &[ tile, radius ] : Sections ) {
        appendValue( sections.data, tile.raw() );
        appendValue( sections.data, radius );
    }
    contents.package.push_back( std::move( sections ) );
    if( false == Head.prefabs.empty() ) {
        contents.package.emplace_back( prefabsTag, prefab_blocks::EncodeTable( Head.prefabs ) );
    }
    return world_cache::write( Output, contents, Order.size(), [ &Order, &Pack ]( std::size_t const Index, world_cache::PackedTile &Packed ) {
        return Pack( Order[ Index ], Packed ); } );
}

namespace {

// the sections of the package block of a file of blocks which hold their shapes whole. returns: false when it isn't whole
bool readSections( std::vector<std::byte> const &Data, std::vector<std::pair<world_geometry::tile_id, float>> &Sections ) {
    ChunkReader input { Data };
    while( input.Left() > 0 ) {
        std::uint64_t raw { 0 };
        float radius { 0.f };
        if( ( false == input.Read( raw ) ) || ( false == input.Read( radius ) ) ) { return false; }
        auto const tile { world_geometry::tile_id::from_raw( raw ) };
        if( ( false == tile.valid() ) || ( false == std::isfinite( radius ) ) || ( radius < 0.f ) ) { return false; }
        Sections.emplace_back( tile, radius );
    }
    return input.Whole();
}

} // namespace

std::string Reader::Open( std::string const &Filename, std::uint64_t const Engine, std::uint64_t const Source ) {

    std::scoped_lock lock { m_mutex };
    m_sections.clear();
    // the file of the scenario may stand for a shared one (scene/sharedcache.h)
    auto const content { shared_cache::Resolve( Filename, Engine, Source ) };
    m_filename = content.file;
    m_input.open( m_filename, std::ios::binary );
    if( false == m_input.is_open() ) { return "there's no file"; }
    if( auto const failure { m_reader.open( m_input ) }; false == failure.empty() ) {
        m_input.close();
        return failure;
    }
    if( false == m_reader.current( Engine, content.source ) ) {
        m_input.close();
        return "it was made by another build or from other sources";
    }
    m_prefabs.clear();
    for( auto const &entry : m_reader.package() ) {
        if( ( entry.tag != sectionsTag ) && ( entry.tag != prefabsTag ) ) { continue; }
        std::vector<std::byte> data;
        if( auto const failure { m_reader.read_package_block( m_input, entry, data ) }; false == failure.empty() ) {
            m_input.close();
            return failure;
        }
        if( ( entry.tag == sectionsTag ) && ( false == readSections( data, m_sections ) ) ) {
            m_input.close();
            m_sections.clear();
            return "its table of the sections isn't whole";
        }
        if( ( entry.tag == prefabsTag ) && ( false == prefab_blocks::DecodeTable( data, m_prefabs ) ) ) {
            m_input.close();
            m_sections.clear();
            return "its table of the prefabs isn't whole";
        }
    }
    return {};
}

bool Reader::HasBlock( world_geometry::tile_id const Tile ) const {

    std::scoped_lock lock { m_mutex };
    return m_input.is_open() && m_reader.find( Tile, 0 ).has_value();
}

bool Reader::Read( world_geometry::tile_id const Tile, SectionBlock &Block, std::string &Reason ) {

    std::scoped_lock lock { m_mutex };
    auto const entry { m_input.is_open() ? m_reader.find( Tile, 0 ) : std::nullopt };
    if( false == entry.has_value() ) {
        Reason = "there's no block of the section";
        return false;
    }
    std::vector<world_cache::chunk> chunks;
    m_input.clear();
    if( auto const failure { m_reader.read_block( m_input, *entry, chunks ) }; false == failure.empty() ) {
        Reason = failure;
        return false;
    }
    if( false == Decode( chunks, Block, m_prefabs ) ) {
        Reason = "a block isn't whole";
        return false;
    }
    return true;
}

bool Reader::ReadApart( world_geometry::tile_id const Tile, SectionBlock &Block, std::string &Reason ) const {

    auto const entry { m_reader.find( Tile, 0 ) };
    if( false == entry.has_value() ) {
        Reason = "there's no block of the section";
        return false;
    }
    std::ifstream input( m_filename, std::ios::binary );
    if( false == input.is_open() ) {
        Reason = "the file can't be opened";
        return false;
    }
    std::vector<world_cache::chunk> chunks;
    if( auto const failure { m_reader.read_block( input, *entry, chunks ) }; false == failure.empty() ) {
        Reason = failure;
        return false;
    }
    if( false == Decode( chunks, Block, m_prefabs ) ) {
        Reason = "a block isn't whole";
        return false;
    }
    return true;
}

bool Reader::ReadGround( world_geometry::tile_id const Tile, std::vector<GroundShape> &Ground, std::string &Reason ) {

    SectionBlock block;
    if( false == Read( Tile, block, Reason ) ) { return false; }
    std::scoped_lock lock { m_mutex };
    Ground = BlockGround( block, m_reader.names() );
    return true;
}

bool BlockMatches( SectionBlock const &Block, std::vector<ShapeSource> const &Shapes, Reader const &Names ) {

    return std::ranges::equal( Block.shapes, Shapes, [ &Names ]( ShapeRecord const &Record, ShapeSource const &Shape ) {
        return ( Record.sourceVertices == Shape.vertices )
            && ( Record.translucent == Shape.translucent )
            && ( ( Record.vertexCount == 0 ) || ( Record.userdata == Shape.userdata ) )
            && ( Names.Name( Record.material ) == Shape.material )
            && ( Record.source == Shape.source ); } );
}

std::string const &Reader::Name( std::uint32_t const Index ) const {

    static std::string const none;
    std::scoped_lock lock { m_mutex };
    return ( Index < m_reader.names().size() ? m_reader.names()[ Index ] : none );
}

} // namespace scene::shape_blocks
