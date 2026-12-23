/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "scene/scenerychunks.h"
#include "world/worldimport.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <limits>

namespace scene {

namespace {

// a record: the model and the skin (2 x uint32), the location from the middle of the tile (3 x int32 micrometres), the angles and
// the scale (6 x float32), the ranges (2 x float32) and the flags (uint8), little-endian
constexpr std::size_t record_size { 4 + 4 + 12 + 12 + 12 + 4 + 4 + 1 };
constexpr std::byte flag_transition { 1 };

void put_u32( std::vector<std::byte> &Output, std::uint32_t const Value ) {
    for( auto shift = 0; shift < 32; shift += 8 ) {
        Output.push_back( static_cast<std::byte>( ( Value >> shift ) & 0xFFu ) );
    }
}

void put_float( std::vector<std::byte> &Output, float const Value ) {
    put_u32( Output, std::bit_cast<std::uint32_t>( Value ) );
}

std::uint32_t get_u32( std::byte const *Input ) {
    std::uint32_t value { 0 };
    for( auto index = 0; index < 4; ++index ) {
        value |= static_cast<std::uint32_t>( std::to_integer<std::uint8_t>( Input[ index ] ) ) << ( index * 8 );
    }
    return value;
}

float get_float( std::byte const *Input ) {
    return std::bit_cast<float>( get_u32( Input ) );
}

glm::dvec3 tile_middle( world_geometry::tile_id const Tile ) {
    return world_geometry::to_metres( world_geometry::plane_tile_centre( Tile ) );
}

// the records of a block, decoded
std::vector<chunk_instance> decode( std::vector<std::byte> const &Records, world_geometry::tile_id const Tile ) {

    std::vector<chunk_instance> result;
    result.reserve( Records.size() / record_size );
    auto const middle { world_geometry::plane_tile_centre( Tile ) };
    for( std::size_t offset = 0; offset + record_size <= Records.size(); offset += record_size ) {
        auto const *data { Records.data() + offset };
        auto &instance { result.emplace_back() };
        instance.model = get_u32( data );
        instance.skin = get_u32( data + 4 );
        world_geometry::position const local {
            static_cast<std::int32_t>( get_u32( data + 8 ) ),
            static_cast<std::int32_t>( get_u32( data + 12 ) ),
            static_cast<std::int32_t>( get_u32( data + 16 ) ) };
        instance.location = world_geometry::to_metres( middle + local );
        instance.angles = { get_float( data + 20 ), get_float( data + 24 ), get_float( data + 28 ) };
        instance.scale = { get_float( data + 32 ), get_float( data + 36 ), get_float( data + 40 ) };
        instance.range_max = get_float( data + 44 );
        instance.range_min = get_float( data + 48 );
        instance.transition = ( data[ 52 ] & flag_transition ) != std::byte { 0 };
    }
    return result;
}

bool fits_int32( std::int64_t const Value ) {
    return Value >= std::numeric_limits<std::int32_t>::min() && Value <= std::numeric_limits<std::int32_t>::max();
}

} // namespace

// the members close the file and free the records themselves; clear() isn't called, as nothing that can throw belongs in a destructor
chunk_store::~chunk_store() = default;

std::uint32_t chunk_store::name( std::string_view const Name ) {

    if( m_names.empty() ) {
        // the first name is the package's, which the header of the cache file refers to
        m_names.emplace_back( "surroundings" );
        m_nameindex.try_emplace( m_names.back(), 0 );
    }
    auto [ lookup, inserted ] { m_nameindex.try_emplace( std::string { Name }, static_cast<std::uint32_t>( m_names.size() ) ) };
    if( inserted ) {
        m_names.emplace_back( Name );
    }
    return lookup->second;
}

bool chunk_store::add( chunk_instance const &Instance ) {

    auto const where { world_geometry::from_metres( Instance.location ) };
    auto const tile { world_geometry::plane_tile_at( where, level ) };
    if( false == tile.valid() ) { return false; }
    auto const local { where - world_geometry::plane_tile_centre( tile ) };
    if( false == ( fits_int32( local.x ) && fits_int32( local.y ) && fits_int32( local.z ) ) ) { return false; }

    auto [ lookup, inserted ] { m_index.try_emplace( tile.raw(), m_chunks.size() ) };
    if( inserted ) {
        auto &added { m_chunks.emplace_back() };
        added.tile = tile;
        added.center = tile_middle( tile );
    }
    auto &target { m_chunks[ lookup->second ] };
    target.range = std::max( target.range, static_cast<double>( Instance.range_max ) );
    target.spread = std::max( target.spread, glm::length( Instance.location - target.center ) );
    auto &records { target.records };
    put_u32( records, Instance.model );
    put_u32( records, Instance.skin );
    put_u32( records, static_cast<std::uint32_t>( static_cast<std::int32_t>( local.x ) ) );
    put_u32( records, static_cast<std::uint32_t>( static_cast<std::int32_t>( local.y ) ) );
    put_u32( records, static_cast<std::uint32_t>( static_cast<std::int32_t>( local.z ) ) );
    put_float( records, Instance.angles.x );
    put_float( records, Instance.angles.y );
    put_float( records, Instance.angles.z );
    put_float( records, Instance.scale.x );
    put_float( records, Instance.scale.y );
    put_float( records, Instance.scale.z );
    put_float( records, Instance.range_max );
    put_float( records, Instance.range_min );
    records.push_back( Instance.transition ? flag_transition : std::byte { 0 } );
    ++target.count;
    ++m_instances;
    return true;
}

std::string chunk_store::spill( std::filesystem::path const &File ) {

    if( m_chunks.empty() ) { return "no tiles"; }
    world_cache::file_contents contents;
    contents.header.body = world_geometry::body::plane();
    contents.header.layer = world_cache::layer_kind::surroundings;
    contents.header.tile_level = static_cast<std::uint8_t>( level );
    contents.header.package = 0;
    contents.names = m_names;
    contents.tiles.reserve( m_chunks.size() );
    for( auto const &source : m_chunks ) {
        auto &block { contents.tiles.emplace_back() };
        block.tile = source.tile;
        block.y_min = static_cast<float>( -source.spread );
        block.y_max = static_cast<float>( source.spread );
        block.chunks.emplace_back( instances_tag, 0, source.records );
    }
    {
        std::ofstream output( File, std::ios::binary | std::ios::trunc );
        if( false == output.is_open() ) { return "the file can't be written"; }
        if( auto const failure { world_cache::write( output, contents ) }; false == failure.empty() ) { return failure; }
        output.close();
        if( output.fail() ) { return "the file can't be written"; }
    }
    m_input.open( File, std::ios::binary );
    if( false == m_input.is_open() ) { return "the file written can't be opened"; }
    if( auto const failure { m_reader.open( m_input ) }; false == failure.empty() ) {
        m_input.close();
        return failure;
    }
    for( auto &target : m_chunks ) {
        std::vector<std::byte>().swap( target.records );
    }
    return {};
}

std::vector<chunk_instance> chunk_store::instances_of( std::size_t const Chunk ) {

    auto const &source { m_chunks[ Chunk ] };
    if( false == spilled() ) { return decode( source.records, source.tile ); }
    auto const entry { m_reader.find( source.tile, 0 ) };
    if( false == entry.has_value() ) { return {}; }
    std::vector<world_cache::chunk> blocks;
    m_input.clear();
    if( false == m_reader.read_block( m_input, *entry, blocks ).empty() ) { return {}; }
    for( auto const &block : blocks ) {
        if( block.tag == instances_tag ) { return decode( block.data, source.tile ); }
    }
    return {};
}

chunk_store::plan chunk_store::update( glm::dvec3 const &Camera, double const Scale, double const Margin, std::size_t const Budget ) const {

    plan result;
    // the chunks to load, by how far the camera is within their reach: the deepest first
    std::vector<std::pair<double, std::size_t>> wanted;
    for( std::size_t index = 0; index < m_chunks.size(); ++index ) {
        auto const &target { m_chunks[ index ] };
        auto const reach { target.range * Scale + target.spread };
        auto const distance { glm::length( Camera - target.center ) };
        if( target.loaded ) {
            if( distance > reach + Margin ) { result.drop.push_back( index ); }
            continue;
        }
        if( distance <= reach ) { wanted.emplace_back( distance - reach, index ); }
    }
    std::ranges::sort( wanted );
    for( auto const &[ depth, index ] : wanted ) {
        if( result.load.size() >= Budget ) { break; }
        result.load.push_back( index );
    }
    return result;
}

void chunk_store::loaded( std::size_t const Chunk, bool const Loaded ) {

    auto &target { m_chunks[ Chunk ] };
    if( target.loaded == Loaded ) { return; }
    target.loaded = Loaded;
    if( Loaded ) { ++m_loaded; }
    else { --m_loaded; }
}

std::size_t chunk_store::memory() const {

    std::size_t total { 0 };
    for( auto const &target : m_chunks ) {
        total += target.records.capacity();
    }
    return total;
}

void chunk_store::clear() {

    m_chunks.clear();
    m_index.clear();
    m_names.clear();
    m_nameindex.clear();
    m_instances = 0;
    m_loaded = 0;
    if( m_input.is_open() ) { m_input.close(); }
    m_reader = world_cache::reader {};
}

namespace {

// how far the point is from the square of the side centred on the middle, on the ground (x and z)
double square_distance( glm::dvec3 const &Middle, double const Side, glm::dvec3 const &Point ) {

    auto const dx { std::max( std::abs( Point.x - Middle.x ) - Side * 0.5, 0.0 ) };
    auto const dz { std::max( std::abs( Point.z - Middle.z ) - Side * 0.5, 0.0 ) };
    return std::hypot( dx, dz );
}

} // namespace

glm::dvec3 stream_start( std::optional<glm::dvec3> const &Vehicle, glm::dvec3 const &Camera, world_geometry::scenery_placement const *Placement ) {

    auto const start { Vehicle.value_or( Camera ) };
    return Placement != nullptr ? Placement->locate( start ) : start;
}

bool tile_request::Want() {

    loaded = true;
    if( asked ) { return false; }
    asked = true;
    return true;
}

bool tile_request::Read() {

    asked = false;
    return loaded;
}

tile_ask ask_tiles( std::span<glm::dvec3 const> const Middles, std::vector<bool> const &Loaded, std::span<double const> const Sides, glm::dvec3 const &Camera, glm::dvec3 const &Ahead, double const Reach, double const Margin ) {

    tile_ask result;
    std::vector<std::pair<double, std::size_t>> wanted;
    for( std::size_t index = 0; index < Middles.size(); ++index ) {
        auto const distance { square_distance( Middles[ index ], Sides[ index ], Camera ) };
        if( Loaded[ index ] ) {
            if( distance > Reach + Margin ) { result.drop.push_back( index ); }
            continue;
        }
        if( distance <= Reach ) {
            wanted.emplace_back( ( distance + square_distance( Middles[ index ], Sides[ index ], Ahead ) ) * 0.5, index );
        }
    }
    std::ranges::sort( wanted );
    result.load.reserve( wanted.size() );
    for( auto const &[ urgency, index ] : wanted ) {
        result.load.push_back( index );
    }
    return result;
}

std::string surroundings_file_name( std::string const &Sceneryfolder, std::string const &Scenariofile ) {

    auto name { Scenariofile };
    auto const marks { name.find_first_not_of( '$' ) };
    name.erase( 0, std::min( marks, name.size() ) );
    if( auto const dot { name.rfind( '.' ) }; dot != std::string::npos && name.find_first_of( "/\\", dot ) == std::string::npos ) {
        name.erase( dot );
    }
    return Sceneryfolder + name + ".surroundings.eu07";
}

} // scene
