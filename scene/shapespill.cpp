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
#include <chrono>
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
    static_assert( std::is_arithmetic_v<Type_> );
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
constexpr std::uint8_t visibleFlag { 1 };
constexpr std::uint8_t translucentFlag { 2 };
constexpr std::uint8_t decalFlag { 4 };
constexpr std::uint8_t terrainFlag { 8 };

// the bytes of a shape read in order, each read refused once they run out
class Cursor {
public:
    explicit Cursor( std::string_view Bytes ) :
        bytes { Bytes } {}

    template <typename Type_>
    bool get( Type_ &Value ) {
        static_assert( std::is_arithmetic_v<Type_> );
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

} // namespace

std::vector<material_handle>
MaterialsInBlockOrder( std::vector<Record> const &Records ) {

    // the lists of the block: the section's own (key -1), then each cell, opaque (2 * cell) before translucent (2 * cell + 1)
    std::map<std::int64_t, std::vector<material_handle>> lists;
    for( auto const &record : Records ) {
        auto const key { record.cell == Record::sectionLevel ? std::int64_t { -1 } : 2 * std::int64_t { record.cell } + ( record.translucent ? 1 : 0 ) };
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
    std::uint8_t flags { 0 };
    if( Data.visible ) { flags |= visibleFlag; }
    if( Data.translucent ) { flags |= translucentFlag; }
    if( Data.decal ) { flags |= decalFlag; }
    if( Data.terrain ) { flags |= terrainFlag; }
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
}

bool
Decode( std::string_view const Bytes, std::string &Name, shape_node::shapenode_data &Data ) {

    Cursor input { Bytes };
    std::uint32_t namesize { 0 };
    std::uint8_t flags { 0 };
    auto const whole {
        input.get( namesize ) && input.get( Name, namesize )
     && input.get( Data.area.center ) && input.get( Data.area.radius )
     && input.get( Data.rangesquared_min ) && input.get( Data.rangesquared_max )
     && input.get( flags ) && input.get( Data.material )
     && input.get( Data.lighting.diffuse ) && input.get( Data.lighting.ambient ) && input.get( Data.lighting.specular )
     && input.get( Data.origin ) && input.get( Data.terrainfile )
     && getVertices( input, Data.vertices ) && getUserdata( input, Data.userdata )
     && input.empty() };
    Data.visible = ( ( flags & visibleFlag ) != 0 );
    Data.translucent = ( ( flags & translucentFlag ) != 0 );
    Data.decal = ( ( flags & decalFlag ) != 0 );
    Data.terrain = ( ( flags & terrainFlag ) != 0 );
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
        input.close();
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

    Place place;
    place.offset = written + buffer.size();
    Encode( Name, Data, buffer );
    place.size = static_cast<std::uint32_t>( written + buffer.size() - place.offset );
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
    input.open( path, std::ios::binary );
}

bool
Spill::Read( Place const &Where, std::string &Name, shape_node::shapenode_data &Data ) const {

    if( Where.offset >= written ) {
        // in the buffer not written
        auto const start { Where.offset - written };
        if( ( start > buffer.size() ) || ( Where.size > buffer.size() - start ) ) { return false; }
        return Decode( std::string_view { buffer }.substr( static_cast<std::size_t>( start ), Where.size ), Name, Data );
    }
    if( Where.size > written - Where.offset ) { return false; }
    if( mapped.has_value() ) {
        auto const bytes { mapped->Bytes() };
        if( Where.offset + Where.size > bytes.size() ) { return false; }
        return Decode( bytes.substr( static_cast<std::size_t>( Where.offset ), Where.size ), Name, Data );
    }
    std::string bytes( Where.size, '\0' );
    {
        std::scoped_lock lock { readLock };
        input.clear();
        input.seekg( static_cast<std::streamoff>( Where.offset ) );
        input.read( bytes.data(), static_cast<std::streamsize>( bytes.size() ) );
        if( false == input.good() ) { return false; }
    }
    return Decode( bytes, Name, Data );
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
