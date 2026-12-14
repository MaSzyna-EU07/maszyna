/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "scene/prefabblocks.h"

#include "model/eu07m/eu07m_store.h"
#include "model/vertex.h"
#include "scene/shapeblocks.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstring>

#include <glm/gtc/quaternion.hpp>

namespace scene::prefab_blocks {

namespace {

static_assert( std::endian::native == std::endian::little, "the prefabs are copied as they are in memory" );
static_assert( sizeof( eu07m::block_header ) == 16 );
static_assert( sizeof( gfx::compact_attributes ) == 16 );

constexpr std::uint32_t blockStreams { eu07m::block_streams::positions | eu07m::block_streams::attributes };
constexpr float snorm16Scale { 32767.f };
// the bytes of the id and of the size of a block in the table
constexpr std::size_t tableEntry { 16 + 4 };

// whether the vertices are the same in every bit of what the loader gives a shape
bool sameBits( world_vertex const &Left, world_vertex const &Right ) {

    for( int axis = 0; axis < 3; ++axis ) {
        if( std::bit_cast<std::uint64_t>( Left.position[ axis ] ) != std::bit_cast<std::uint64_t>( Right.position[ axis ] ) ) { return false; }
        if( std::bit_cast<std::uint32_t>( Left.normal[ axis ] ) != std::bit_cast<std::uint32_t>( Right.normal[ axis ] ) ) { return false; }
    }
    return ( std::bit_cast<std::uint32_t>( Left.texture.x ) == std::bit_cast<std::uint32_t>( Right.texture.x ) )
        && ( std::bit_cast<std::uint32_t>( Left.texture.y ) == std::bit_cast<std::uint32_t>( Right.texture.y ) );
}

template <typename Value_>
void append( std::vector<std::byte> &Data, Value_ const *Values, std::size_t const Count ) {
    auto const *bytes { reinterpret_cast<std::byte const *>( Values ) };
    Data.insert( Data.end(), bytes, bytes + Count * sizeof( Value_ ) );
}

template <typename Value_>
void read( std::span<std::byte const> const Data, std::size_t const Offset, Value_ *Values, std::size_t const Count ) {
    if( Count > 0 ) {
        std::memcpy( Values, Data.data() + Offset, Count * sizeof( Value_ ) );
    }
}

bool finite( glm::vec3 const &Value ) {
    return std::isfinite( Value.x ) && std::isfinite( Value.y ) && std::isfinite( Value.z );
}

// the rotation the loader turns a shape by: about Z, X, then Y (PlaceVertices())
glm::dmat3 rotationOf( glm::vec3 const &Rotation ) {

    auto const angles { glm::radians( Rotation ) };
    glm::dmat3 rotation { 1.0 };
    for( int axis = 0; axis < 3; ++axis ) {
        glm::dvec3 column { 0.0 };
        column[ axis ] = 1.0;
        column = glm::rotateZ<double>( column, angles.z );
        column = glm::rotateX<double>( column, angles.x );
        column = glm::rotateY<double>( column, angles.y );
        rotation[ axis ] = column;
    }
    return rotation;
}

// the QTangent turned by the rotation, packed as eu07m::encode_qtangent() packs one: w kept off zero, its sign the sign of the bitangent
std::array<std::int16_t, 4> turned( std::array<std::int16_t, 4> const &Packed, glm::quat const &Rotation ) {

    glm::quat frame { Packed[ 3 ] / snorm16Scale, Packed[ 0 ] / snorm16Scale, Packed[ 1 ] / snorm16Scale, Packed[ 2 ] / snorm16Scale };
    auto const mirrored { frame.w < 0.f };
    if( mirrored ) {
        frame = -frame;
    }
    auto result { Rotation * frame };
    auto const length { glm::length( result ) };
    if( length < 1e-6f ) {
        return Packed;
    }
    result /= length;
    if( result.w < 0.f ) {
        result = -result;
    }
    constexpr float bias { 1.f / snorm16Scale };
    if( result.w < bias ) {
        auto const scale { std::sqrt( 1.f - bias * bias ) / std::max( glm::length( glm::vec3 { result.x, result.y, result.z } ), 1e-12f ) };
        result = glm::quat { bias, result.x * scale, result.y * scale, result.z * scale };
    }
    if( mirrored ) {
        result = -result;
    }
    auto const pack = []( float const Value ) { return static_cast<std::int16_t>( std::lround( std::clamp( Value, -1.f, 1.f ) * snorm16Scale ) ); };
    return { pack( result.x ), pack( result.y ), pack( result.z ), pack( result.w ) };
}

} // namespace

void PlaceVertices( std::vector<world_vertex> &Vertices, glm::vec3 const &Rotation, glm::dvec3 const &Offset ) {

    if( Rotation != glm::vec3( 0, 0, 0 ) ) {
        // rotate...
        auto const rotation = glm::radians( Rotation );
        for( auto &vertex : Vertices ) {
            vertex.position = glm::rotateZ<double>( vertex.position, rotation.z );
            vertex.position = glm::rotateX<double>( vertex.position, rotation.x );
            vertex.position = glm::rotateY<double>( vertex.position, rotation.y );
            vertex.normal = glm::rotateZ( vertex.normal, rotation.z );
            vertex.normal = glm::rotateX( vertex.normal, rotation.x );
            vertex.normal = glm::rotateY( vertex.normal, rotation.y );
        }
    }
    if( Offset != glm::dvec3( 0, 0, 0 ) ) {
        // ...and move
        for( auto &vertex : Vertices ) {
            vertex.position += Offset;
        }
    }
}

std::uint32_t Library::Add( std::vector<world_vertex> const &Vertices ) {

    auto const hash { shape_blocks::SourceHash( Vertices, {}, glm::dvec3 { 0.0 } ) };
    auto const [ first, last ] { byHash.equal_range( hash ) };
    for( auto entry { first }; entry != last; ++entry ) {
        auto &geometry { geometries[ entry->second ] };
        if( std::ranges::equal( geometry.vertices, Vertices, sameBits ) ) {
            ++geometry.uses;
            return entry->second;
        }
    }
    auto const index { static_cast<std::uint32_t>( geometries.size() ) };
    geometries.emplace_back( Vertices, std::size_t { 1 } );
    byHash.emplace( hash, index );
    return index;
}

void Library::Clear() {

    std::vector<Geometry>().swap( geometries );
    byHash.clear();
}

bool Matches( Piece const &Placed, std::vector<world_vertex> const &Geometry, std::vector<world_vertex> const &Shape ) {

    if( ( Placed.first > Shape.size() ) || ( Geometry.size() > Shape.size() - Placed.first ) ) { return false; }
    auto placed { Geometry };
    PlaceVertices( placed, Placed.rotation, Placed.offset );
    auto const start { Shape.begin() + Placed.first };
    return std::ranges::equal( placed, std::ranges::subrange( start, start + static_cast<std::ptrdiff_t>( placed.size() ) ), sameBits );
}

bool MakePrefab( std::vector<world_vertex> const &Geometry, gfx::CompactMesh &Mesh ) {

    gfx::vertex_array vertices;
    vertices.reserve( Geometry.size() );
    for( auto const &vertex : Geometry ) {
        vertices.emplace_back( gfx::basic_vertex::convert( vertex, glm::dvec3 { 0.0 } ) );
    }
    // the tangents of the triangles apart, as a shape's (shape_node::MakeCompactMesh()); the triangles in their order, which a
    // translucent shape is blended in
    gfx::calculate_tangents( vertices, gfx::index_array(), GL_TRIANGLES );
    return gfx::MakeCompactMesh( vertices, {}, true, Mesh );
}

std::vector<std::byte> EncodePrefab( gfx::CompactMesh const &Mesh ) {

    eu07m::block_header header;
    header.streams = blockStreams;
    header.vertex_count = static_cast<std::uint32_t>( Mesh.positions.size() );
    header.index_count = static_cast<std::uint32_t>( Mesh.indices.size() );
    header.index_size = ( Mesh.positions.size() <= 65536 ? 2 : 4 );
    std::vector<std::byte> block;
    append( block, &header, 1 );
    append( block, Mesh.positions.data(), Mesh.positions.size() );
    append( block, Mesh.attributes.data(), Mesh.attributes.size() );
    if( header.index_size == 2 ) {
        std::vector<std::uint16_t> narrow( Mesh.indices.begin(), Mesh.indices.end() );
        append( block, narrow.data(), narrow.size() );
    }
    else {
        append( block, Mesh.indices.data(), Mesh.indices.size() );
    }
    return block;
}

bool DecodePrefab( std::span<std::byte const> const Block, gfx::CompactMesh &Mesh ) {

    Mesh = {};
    eu07m::block_header header;
    if( Block.size() < sizeof( header ) ) { return false; }
    std::memcpy( &header, Block.data(), sizeof( header ) );
    if( ( header.streams != blockStreams ) || ( ( header.index_size != 2 ) && ( header.index_size != 4 ) )
     || ( header.vertex_count == 0 ) || ( header.index_count == 0 ) || ( header.index_count % 3 != 0 ) ) {
        return false;
    }
    auto const vertices { std::size_t { header.vertex_count } };
    auto const indices { std::size_t { header.index_count } };
    auto const size { sizeof( header ) + vertices * ( sizeof( glm::vec3 ) + sizeof( gfx::compact_attributes ) ) + indices * header.index_size };
    if( Block.size() != size ) { return false; }
    gfx::CompactMesh mesh;
    mesh.positions.resize( vertices );
    mesh.attributes.resize( vertices );
    mesh.indices.resize( indices );
    auto offset { sizeof( header ) };
    read( Block, offset, mesh.positions.data(), vertices );
    offset += vertices * sizeof( glm::vec3 );
    read( Block, offset, mesh.attributes.data(), vertices );
    offset += vertices * sizeof( gfx::compact_attributes );
    if( header.index_size == 2 ) {
        std::vector<std::uint16_t> narrow( indices );
        read( Block, offset, narrow.data(), indices );
        std::ranges::copy( narrow, mesh.indices.begin() );
    }
    else {
        read( Block, offset, mesh.indices.data(), indices );
    }
    auto const whole {
        std::ranges::all_of( mesh.indices, [ vertices ]( gfx::basic_index const Index ) { return Index < vertices; } )
     && std::ranges::all_of( mesh.positions, finite )
     && std::ranges::all_of( mesh.attributes, []( gfx::compact_attributes const &Attributes ) { return std::isfinite( Attributes.texture.x ) && std::isfinite( Attributes.texture.y ); } ) };
    if( false == whole ) { return false; }
    Mesh = std::move( mesh );
    return true;
}

std::vector<std::byte> EncodeTable( std::vector<gfx::CompactMesh> const &Prefabs ) {

    std::vector<std::byte> table;
    auto const count { static_cast<std::uint32_t>( Prefabs.size() ) };
    append( table, &count, 1 );
    for( auto const &prefab : Prefabs ) {
        auto const block { EncodePrefab( prefab ) };
        auto const id { eu07m::block_hash( block ) };
        auto const size { static_cast<std::uint32_t>( block.size() ) };
        append( table, id.data(), id.size() );
        append( table, &size, 1 );
        table.insert( table.end(), block.begin(), block.end() );
    }
    return table;
}

bool DecodeTable( std::span<std::byte const> const Table, std::vector<gfx::CompactMesh> &Prefabs ) {

    Prefabs.clear();
    std::uint32_t count { 0 };
    if( Table.size() < sizeof( count ) ) { return false; }
    read( Table, 0, &count, 1 );
    // each prefab takes its entry and a block header at least
    if( count > ( Table.size() - sizeof( count ) ) / ( tableEntry + sizeof( eu07m::block_header ) ) ) { return false; }
    std::vector<gfx::CompactMesh> prefabs( count );
    auto offset { sizeof( count ) };
    for( auto &prefab : prefabs ) {
        if( Table.size() - offset < tableEntry ) { return false; }
        eu07m::block_id id;
        std::uint32_t size { 0 };
        read( Table, offset, id.data(), id.size() );
        read( Table, offset + 16, &size, 1 );
        offset += tableEntry;
        if( Table.size() - offset < size ) { return false; }
        auto const block { Table.subspan( offset, size ) };
        offset += size;
        if( ( eu07m::block_hash( block ) != id ) || ( false == DecodePrefab( block, prefab ) ) ) { return false; }
    }
    if( offset != Table.size() ) { return false; }
    Prefabs = std::move( prefabs );
    return true;
}

void AppendPlaced( gfx::CompactMesh const &Prefab, glm::vec3 const &Rotation, glm::vec3 const &Offset, gfx::CompactMesh &Mesh ) {

    auto const rotation { rotationOf( Rotation ) };
    auto const frame { glm::normalize( glm::quat_cast( glm::mat3 { rotation } ) ) };
    auto const offset { glm::dvec3 { Offset } };
    auto const base { static_cast<gfx::basic_index>( Mesh.positions.size() ) };
    Mesh.positions.reserve( Mesh.positions.size() + Prefab.positions.size() );
    for( auto const &position : Prefab.positions ) {
        Mesh.positions.emplace_back( rotation * glm::dvec3 { position } + offset );
    }
    Mesh.attributes.reserve( Mesh.attributes.size() + Prefab.attributes.size() );
    for( auto const &attributes : Prefab.attributes ) {
        Mesh.attributes.emplace_back( turned( attributes.qtangent, frame ), attributes.texture );
    }
    Mesh.indices.reserve( Mesh.indices.size() + Prefab.indices.size() );
    for( auto const index : Prefab.indices ) {
        Mesh.indices.push_back( base + index );
    }
}

} // namespace scene::prefab_blocks
