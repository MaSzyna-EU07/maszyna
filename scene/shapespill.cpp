/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "scene/shapespill.h"

#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstring>
#include <format>
#include <map>
#include <system_error>
#include <thread>
#include <type_traits>
#include <utility>

namespace scene::shape_spill {

namespace {

template <typename Type_>
void put( std::string &Output, Type_ const Value ) {
    static_assert( std::is_arithmetic_v<Type_> || std::is_same_v<Type_, std::byte> );
    std::array<char, sizeof( Type_ )> bytes;
    std::memcpy( bytes.data(), &Value, sizeof( Type_ ) );
    Output.append( bytes.data(), bytes.size() );
}

void put( std::string &Output, glm::dvec3 const &Value ) {
    put( Output, Value.x );
    put( Output, Value.y );
    put( Output, Value.z );
}

void put( std::string &Output, glm::vec4 const &Value ) {
    put( Output, Value.x );
    put( Output, Value.y );
    put( Output, Value.z );
    put( Output, Value.w );
}

// the flags of a shape, in a byte
constexpr std::byte visibleFlag { 1 };
constexpr std::byte translucentFlag { 2 };
constexpr std::byte decalFlag { 4 };
constexpr std::byte terrainFlag { 8 };
// the shape has notes of the shapes of template instances it holds (world.terrain.prefabs)
constexpr std::byte piecesFlag { 16 };

// the bytes of a shape read in order, each read refused once they run out
class Cursor {
public:
    explicit Cursor( std::string_view Bytes ) :
        bytes { Bytes } {}

    template <typename Type_>
    bool get( Type_ &Value ) {
        static_assert( std::is_arithmetic_v<Type_> || std::is_same_v<Type_, std::byte> );
        if( bytes.size() < sizeof( Type_ ) ) { return false; }
        std::memcpy( &Value, bytes.data(), sizeof( Type_ ) );
        bytes.remove_prefix( sizeof( Type_ ) );
        return true;
    }
    bool get( glm::dvec3 &Value ) {
        return get( Value.x ) && get( Value.y ) && get( Value.z ); }
    bool get( glm::vec4 &Value ) {
        return get( Value.x ) && get( Value.y ) && get( Value.z ) && get( Value.w ); }
    bool get( std::string &Value, std::uint32_t const Size ) {
        if( bytes.size() < Size ) { return false; }
        Value.assign( bytes.substr( 0, Size ) );
        bytes.remove_prefix( Size );
        return true;
    }
    // whether Count items of Size bytes each are left
    bool holds( std::uint64_t const Count, std::size_t const Size ) const {
        return Count <= bytes.size() / Size; }
    bool empty() const {
        return bytes.empty(); }

private:
    std::string_view bytes;
};

// the bytes of a vertex in the spill: the position in doubles, the normal and the texture coordinates in floats
constexpr std::size_t vertexBytes { 3 * sizeof( double ) + 5 * sizeof( float ) };

bool getVertex( Cursor &Input, world_vertex &Vertex ) {
    return Input.get( Vertex.position.x ) && Input.get( Vertex.position.y ) && Input.get( Vertex.position.z )
        && Input.get( Vertex.normal.x ) && Input.get( Vertex.normal.y ) && Input.get( Vertex.normal.z )
        && Input.get( Vertex.texture.x ) && Input.get( Vertex.texture.y );
}

bool getVertices( Cursor &Input, std::vector<world_vertex> &Vertices ) {
    std::uint32_t count { 0 };
    if( ( false == Input.get( count ) ) || ( false == Input.holds( count, vertexBytes ) ) ) { return false; }
    Vertices.resize( count );
    return std::ranges::all_of( Vertices, [ &Input ]( world_vertex &Vertex ) { return getVertex( Input, Vertex ); } );
}

bool getUserdata( Cursor &Input, gfx::userdata_array &Userdata ) {
    std::uint32_t count { 0 };
    if( ( false == Input.get( count ) ) || ( false == Input.holds( count, 4 * sizeof( float ) ) ) ) { return false; }
    Userdata.resize( count );
    return std::ranges::all_of( Userdata, [ &Input ]( gfx::vertex_userdata &Item ) { return Input.get( Item.data ); } );
}

// the bytes of a note of a shape of a template instance in the spill: its geometry, its first vertex, the rotation and the offset
constexpr std::size_t pieceBytes { 2 * sizeof( std::uint32_t ) + 3 * sizeof( float ) + 3 * sizeof( double ) };

bool getPieces( Cursor &Input, std::vector<prefab_blocks::Piece> &Pieces ) {
    std::uint32_t count { 0 };
    if( ( false == Input.get( count ) ) || ( false == Input.holds( count, pieceBytes ) ) ) { return false; }
    Pieces.resize( count );
    return std::ranges::all_of( Pieces, [ &Input ]( prefab_blocks::Piece &Item ) {
        return Input.get( Item.geometry ) && Input.get( Item.first )
            && Input.get( Item.rotation.x ) && Input.get( Item.rotation.y ) && Input.get( Item.rotation.z ) && Input.get( Item.offset ); } );
}

} // namespace

std::vector<material_handle>
MaterialsInBlockOrder( std::vector<Record> const &Records ) {

    // the lists of the block: the section's own (key -1), then each cell, opaque (2 * cell) before translucent (2 * cell + 1)
    std::map<std::int64_t, std::vector<material_handle>> lists;
    for( auto const &record : Records ) {
        std::int64_t key { -1 };
        if( record.cell != Record::sectionLevel ) {
            key = 2 * std::int64_t { record.cell } + ( record.translucent ? 1 : 0 );
        }
        lists[ key ].push_back( record.material );
    }
    std::vector<material_handle> materials;
    for( auto const &[ key, list ] : lists ) {
        for( auto const material : list ) {
            if( std::ranges::find( materials, material ) == materials.end() ) {
                materials.push_back( material );
            }
        }
    }
    return materials;
}

void
Encode( std::string_view const Name, shape_node::shapenode_data const &Data, std::string &Output ) {

    put( Output, static_cast<std::uint32_t>( Name.size() ) );
    Output.append( Name );
    put( Output, Data.area.center );
    put( Output, Data.area.radius );
    put( Output, Data.rangesquared_min );
    put( Output, Data.rangesquared_max );
    std::byte flags { 0 };
    if( Data.visible ) { flags |= visibleFlag; }
    if( Data.translucent ) { flags |= translucentFlag; }
    if( Data.decal ) { flags |= decalFlag; }
    if( Data.terrain ) { flags |= terrainFlag; }
    if( false == Data.pieces.empty() ) { flags |= piecesFlag; }
    put( Output, flags );
    put( Output, Data.material );
    put( Output, Data.lighting.diffuse );
    put( Output, Data.lighting.ambient );
    put( Output, Data.lighting.specular );
    put( Output, Data.origin );
    put( Output, Data.terrainfile );
    put( Output, static_cast<std::uint32_t>( Data.vertices.size() ) );
    for( auto const &vertex : Data.vertices ) {
        put( Output, vertex.position );
        put( Output, vertex.normal.x );
        put( Output, vertex.normal.y );
        put( Output, vertex.normal.z );
        put( Output, vertex.texture.x );
        put( Output, vertex.texture.y );
    }
    put( Output, static_cast<std::uint32_t>( Data.userdata.size() ) );
    for( auto const &item : Data.userdata ) {
        put( Output, item.data );
    }
    if( Data.pieces.empty() ) { return; }
    put( Output, static_cast<std::uint32_t>( Data.pieces.size() ) );
    for( auto const &piece : Data.pieces ) {
        put( Output, piece.geometry );
        put( Output, piece.first );
        put( Output, piece.rotation.x );
        put( Output, piece.rotation.y );
        put( Output, piece.rotation.z );
        put( Output, piece.offset );
    }
}

bool
Decode( std::string_view const Bytes, std::string &Name, shape_node::shapenode_data &Data ) {

    Cursor input { Bytes };
    std::uint32_t namesize { 0 };
    std::byte flags { 0 };
    Data.pieces.clear();
    auto const whole {
        input.get( namesize ) && input.get( Name, namesize )
     && input.get( Data.area.center ) && input.get( Data.area.radius )
     && input.get( Data.rangesquared_min ) && input.get( Data.rangesquared_max )
     && input.get( flags ) && input.get( Data.material )
     && input.get( Data.lighting.diffuse ) && input.get( Data.lighting.ambient ) && input.get( Data.lighting.specular )
     && input.get( Data.origin ) && input.get( Data.terrainfile )
     && getVertices( input, Data.vertices ) && getUserdata( input, Data.userdata )
     && ( ( ( flags & piecesFlag ) == std::byte { 0 } ) || getPieces( input, Data.pieces ) )
     && input.empty() };
    Data.visible = ( ( flags & visibleFlag ) != std::byte { 0 } );
    Data.translucent = ( ( flags & translucentFlag ) != std::byte { 0 } );
    Data.decal = ( ( flags & decalFlag ) != std::byte { 0 } );
    Data.terrain = ( ( flags & terrainFlag ) != std::byte { 0 } );
    return whole;
}

Spill::Spill( std::filesystem::path Path, std::size_t const Buffer ) :
    path { std::move( Path ) },
    bufferSize { Buffer } {

    output.open( path, std::ios::binary | std::ios::trunc );
    opened = output.is_open();
}

Spill::~Spill() {

    // the file is let go of before it's removed; nothing may leave a destructor
    try {
        mapped.reset();
        {
            std::scoped_lock lock { readLock };
            input.close();
        }
        output.close();
    }
    catch( ... ) {
        // the scratch file is removed below all the same
    }
    std::error_code ignored;
    std::filesystem::remove( path, ignored );
}

Place
Spill::Add( std::string_view const Name, shape_node::shapenode_data const &Data ) {

    auto const offset { Size() };
    Encode( Name, Data, buffer );
    return placed( offset );
}

Place
Spill::Append( std::string_view const Bytes ) {

    auto const offset { Size() };
    buffer.append( Bytes );
    return placed( offset );
}

Place
Spill::placed( std::uint64_t const Offset ) {

    Place const place { Offset, static_cast<std::uint32_t>( Size() - Offset ) };
    if( ( false == failed ) && ( buffer.size() >= bufferSize ) ) {
        flush();
    }
    return place;
}

void
Spill::flush() {

    if( buffer.empty() ) { return; }
    output.write( buffer.data(), static_cast<std::streamsize>( buffer.size() ) );
    output.flush();
    if( false == output.good() ) {
        // the shapes stay in the buffer, the bytes written of it are passed over
        failed = true;
        return;
    }
    written += buffer.size();
    buffer.clear();
}

void
Spill::Finish() {

    if( true == finished ) { return; }
    finished = true;
    if( false == failed ) {
        flush();
    }
    output.close();
    if( written == 0 ) { return; }
    mapped.emplace( path );
    if( mapped->IsMapped() ) { return; }
    mapped.reset();
    std::scoped_lock lock { readLock };
    input.open( path, std::ios::binary );
}

bool
Spill::Read( Place const &Where, std::string &Name, shape_node::shapenode_data &Data ) const {

    if( auto const bytes { View( Where ) }; bytes.has_value() ) {
        return Decode( *bytes, Name, Data );
    }
    std::string bytes;
    return Read( Where, bytes ) && Decode( bytes, Name, Data );
}

bool
Spill::Read( Place const &Where, std::string &Bytes ) const {

    if( auto const bytes { View( Where ) }; bytes.has_value() ) {
        Bytes.assign( *bytes );
        return true;
    }
    // what isn't in the buffer nor mapped is read from the file
    if( ( Where.offset >= written ) || ( Where.size > written - Where.offset ) || mapped.has_value() ) { return false; }
    Bytes.assign( Where.size, '\0' );
    std::scoped_lock lock { readLock };
    input.clear();
    input.seekg( static_cast<std::streamoff>( Where.offset ) );
    input.read( Bytes.data(), static_cast<std::streamsize>( Bytes.size() ) );
    return input.good();
}

std::optional<std::string_view>
Spill::View( Place const &Where ) const {

    if( Where.offset >= written ) {
        // in the buffer not written
        auto const start { Where.offset - written };
        if( ( start > buffer.size() ) || ( Where.size > buffer.size() - start ) ) { return std::nullopt; }
        return std::string_view { buffer }.substr( static_cast<std::size_t>( start ), Where.size );
    }
    if( ( Where.size > written - Where.offset ) || ( false == mapped.has_value() ) ) { return std::nullopt; }
    auto const bytes { mapped->Bytes() };
    if( Where.offset + Where.size > bytes.size() ) { return std::nullopt; }
    return bytes.substr( static_cast<std::size_t>( Where.offset ), Where.size );
}

void
TerrainSpill::Add( std::size_t const Section, TerrainShapes const &Shapes ) {

    if( sections.size() <= Section ) {
        sections.resize( Section + 1 );
    }
    auto &section { sections[ Section ] };
    // the vertices as they are in memory, to be given back in place
    section.offset = file.Append( { reinterpret_cast<char const *>( Shapes.vertices.data() ), Shapes.vertices.size() * sizeof( world_vertex ) } ).offset;
    section.shapes = Shapes.shapes;
}

bool
TerrainSpill::Visit( std::function<void( material_handle, std::span<world_vertex const> )> const &Visitor ) {

    static_assert( std::is_trivially_copyable_v<world_vertex> );
    for( auto const &section : sections ) {
        auto offset { section.offset };
        for( auto const &shape : section.shapes ) {
            Place const place { offset, static_cast<std::uint32_t>( shape.vertices * sizeof( world_vertex ) ) };
            offset += place.size;
            if( auto const bytes { file.View( place ) }; bytes.has_value() && ( reinterpret_cast<std::uintptr_t>( bytes->data() ) % alignof( world_vertex ) == 0 ) ) {
                // the bytes Add() appended, where they lie: the vertices it was given
                Visitor( shape.material, { reinterpret_cast<world_vertex const *>( bytes->data() ), shape.vertices } );
                continue;
            }
            std::string read;
            if( false == file.Read( place, read ) ) { return false; }
            auto &copy { copies.emplace_back( shape.vertices ) };
            std::memcpy( copy.data(), read.data(), read.size() );
            Visitor( shape.material, copy );
        }
    }
    return true;
}

namespace {

// mixes the value into the hash
void hashInto( std::size_t &Hash, std::uint64_t const Value ) {
    Hash ^= static_cast<std::size_t>( Value + 0x9E37'79B9'7F4A'7C15ULL + ( Hash << 6 ) + ( Hash >> 2 ) );
}

// the bits of a number, the same for the zeros which compare equal
template <typename Type_>
std::uint64_t valueBits( Type_ const Value ) {
    static_assert( std::is_floating_point_v<Type_> );
    auto const value { Value == Type_ { 0 } ? Type_ { 0 } : Value };
    if constexpr( sizeof( Type_ ) == sizeof( std::uint64_t ) ) {
        return std::bit_cast<std::uint64_t>( value );
    }
    else {
        return std::bit_cast<std::uint32_t>( value );
    }
}

void hashInto( std::size_t &Hash, glm::vec4 const &Value ) {
    hashInto( Hash, valueBits( Value.x ) );
    hashInto( Hash, valueBits( Value.y ) );
    hashInto( Hash, valueBits( Value.z ) );
    hashInto( Hash, valueBits( Value.w ) );
}

// whether a value of the key isn't a number, which makes the key equal to none, itself included (operator==)
bool holdsNaN( MergeKey const &Key ) {
    return std::isnan( Key.rangeMin ) || std::isnan( Key.rangeMax ) || glm::any( glm::isnan( Key.lighting.diffuse ) )
        || glm::any( glm::isnan( Key.lighting.ambient ) ) || glm::any( glm::isnan( Key.lighting.specular ) );
}

} // namespace

MergeKey
MergeKey::Of( shape_node::shapenode_data const &Shape ) {

    MergeKey key;
    key.rangeMin = Shape.rangesquared_min;
    key.rangeMax = Shape.rangesquared_max;
    key.material = Shape.material;
    key.lighting = Shape.lighting;
    key.terrainFile = Shape.terrainfile;
    key.terrain = Shape.terrain;
    return key;
}

MergeKey
MergeKey::OfSection( shape_node::shapenode_data const &Shape ) {

    auto key { Of( Shape ) };
    key.rangeMin = 0.0;
    key.rangeMax = 0.0;
    return key;
}

std::size_t
MergeCandidates::KeyHash::operator()( MergeKey const &Key ) const {

    std::size_t hash { 0 };
    hashInto( hash, valueBits( Key.rangeMin ) );
    hashInto( hash, valueBits( Key.rangeMax ) );
    hashInto( hash, static_cast<std::uint64_t>( Key.material ) );
    hashInto( hash, Key.lighting.diffuse );
    hashInto( hash, Key.lighting.ambient );
    hashInto( hash, Key.lighting.specular );
    hashInto( hash, ( std::uint64_t { Key.terrainFile } << 1 ) | ( Key.terrain ? 1u : 0u ) );
    return hash;
}

std::size_t
MergeCandidates::BucketHash::operator()( Bucket const &Bucket ) const {

    std::size_t hash { 0 };
    hashInto( hash, Bucket.group );
    hashInto( hash, static_cast<std::uint64_t>( Bucket.x ) );
    hashInto( hash, static_cast<std::uint64_t>( Bucket.y ) );
    hashInto( hash, static_cast<std::uint64_t>( Bucket.z ) );
    return hash;
}

std::optional<MergeCandidates::Bucket>
MergeCandidates::bucketOf( std::size_t const Group, glm::dvec3 const &Center ) {

    if( auto const within = []( double const Value ) { return std::abs( Value ) < bucketLimit; };
        ( false == within( Center.x ) ) || ( false == within( Center.y ) ) || ( false == within( Center.z ) ) ) { return std::nullopt; }
    auto const index = []( double const Value ) { return static_cast<std::int64_t>( std::floor( Value / bucketSide ) ); };
    return Bucket { Group, index( Center.x ), index( Center.y ), index( Center.z ) };
}

void
MergeCandidates::place( std::size_t const Index ) {

    auto const &entry { entries[ Index ] };
    if( auto const bucket { bucketOf( entry.group, entry.center ) }; bucket.has_value() ) {
        buckets[ *bucket ].push_back( Index );
    }
    else {
        loose[ entry.group ].push_back( Index );
    }
}

void
MergeCandidates::unplace( std::size_t const Index ) {

    auto const &entry { entries[ Index ] };
    auto const bucket { bucketOf( entry.group, entry.center ) };
    auto &indices { bucket.has_value() ? buckets[ *bucket ] : loose[ entry.group ] };
    std::erase( indices, Index );
}

void
MergeCandidates::Add( MergeKey const &Key, glm::dvec3 const &Center ) {

    auto const index { entries.size() };
    auto &entry { entries.emplace_back() };
    entry.center = Center;
    if( holdsNaN( Key ) ) {
        // a value that isn't a number: merges with none
        return;
    }
    auto const [ group, added ] { groups.try_emplace( Key, loose.size() ) };
    if( added ) {
        loose.emplace_back();
    }
    entry.group = group->second;
    if( false == reach ) {
        // the first of the group is the one the others merge into
        if( added ) {
            loose[ entry.group ].push_back( index );
        }
        return;
    }
    place( index );
}

void
MergeCandidates::Move( std::size_t const Index, glm::dvec3 const &Center ) {

    if( ( entries[ Index ].group == noGroup ) || ( false == reach ) ) {
        entries[ Index ].center = Center;
        return;
    }
    unplace( Index );
    entries[ Index ].center = Center;
    place( Index );
}

void
MergeCandidates::firstOf( std::vector<std::size_t> const &Indices, glm::dvec3 const &Center, std::size_t &Best ) const {

    for( auto const index : Indices ) {
        if( ( index < Best ) && MergeReach( Center, entries[ index ].center ) ) {
            Best = index;
        }
    }
}

std::optional<std::size_t>
MergeCandidates::First( MergeKey const &Key, glm::dvec3 const &Center ) const {

    auto const group { groups.find( Key ) };
    if( group == groups.end() ) { return std::nullopt; }
    if( false == reach ) {
        return loose[ group->second ].front();
    }
    auto best { noGroup };
    firstOf( loose[ group->second ], Center, best );
    // the buckets the centres within the reach of a merge are in, with a margin for the rounding. a centre that far beyond the limit
    // of the buckets, or not a number, is within that reach only of loose ones
    if( auto const inBuckets = []( double const Value ) { return std::abs( Value ) < 2.0 * bucketLimit; };
        ( false == inBuckets( Center.x ) ) || ( false == inBuckets( Center.y ) ) || ( false == inBuckets( Center.z ) ) ) {
        return ( best == noGroup ? std::nullopt : std::optional<std::size_t> { best } );
    }
    auto const span = []( double const Value ) {
        return std::pair { static_cast<std::int64_t>( std::floor( ( Value - 26.0 ) / bucketSide ) ), static_cast<std::int64_t>( std::floor( ( Value + 26.0 ) / bucketSide ) ) }; };
    auto const [ x0, x1 ] { span( Center.x ) };
    auto const [ y0, y1 ] { span( Center.y ) };
    auto const [ z0, z1 ] { span( Center.z ) };
    auto const columns { x1 - x0 + 1 };
    auto const rows { y1 - y0 + 1 };
    auto const count { columns * rows * ( z1 - z0 + 1 ) };
    for( std::int64_t index = 0; index < count; ++index ) {
        Bucket const bucket { group->second, x0 + index % columns, y0 + ( index / columns ) % rows, z0 + index / ( columns * rows ) };
        if( auto const found { buckets.find( bucket ) }; found != buckets.end() ) {
            firstOf( found->second, Center, best );
        }
    }
    if( best == noGroup ) { return std::nullopt; }
    return best;
}

std::string
FileName( std::string const &Cachefile ) {

    auto const number { std::hash<std::thread::id> {}( std::this_thread::get_id() ) ^ static_cast<std::size_t>( std::chrono::steady_clock::now().time_since_epoch().count() ) };
    return std::format( "{}.{:x}.spill.tmp", Cachefile, number );
}

void
RemoveStaleFiles( std::string const &Cachefile ) {

    std::filesystem::path const cache { Cachefile };
    auto const name { cache.filename().u8string() + u8"." };
    auto const folder { cache.has_parent_path() ? cache.parent_path() : std::filesystem::path { "." } };
    std::u8string_view const suffix { u8".spill.tmp" };
    std::error_code error;
    for( std::filesystem::directory_iterator entry { folder, error }; ( false == static_cast<bool>( error ) ) && ( entry != std::filesystem::directory_iterator {} ); entry.increment( error ) ) {
        auto const file { entry->path().filename().u8string() };
        if( ( false == file.starts_with( name ) ) || ( false == file.ends_with( suffix ) ) ) { continue; }
        auto const number { std::u8string_view { file }.substr( name.size(), file.size() - name.size() - suffix.size() ) };
        if( ( false == number.empty() ) && ( number.find_first_not_of( u8"0123456789abcdef" ) == std::u8string_view::npos ) ) {
            std::error_code ignored;
            std::filesystem::remove( entry->path(), ignored );
        }
    }
}

} // namespace scene::shape_spill
