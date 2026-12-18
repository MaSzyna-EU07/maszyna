/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "scene/sharedcache.h"

#include "scene/regionfile.h"
#include "world/worldlogiccache.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cstddef>
#include <exception>
#include <format>
#include <fstream>
#include <ios>
#include <optional>
#include <random>
#include <set>
#include <stdexcept>
#include <system_error>
#include <thread>
#include <vector>

namespace scene::shared_cache {

namespace {

// a number for the name of a temporary file of its own, as two games may write the same shared file at once
std::uint64_t uniqueNumber() {

    std::random_device device;
    auto const high { static_cast<std::uint64_t>( device() ) };
    auto const random { ( high << 32 ) ^ device() };
    return random ^ std::hash<std::thread::id> {}( std::this_thread::get_id() )
         ^ static_cast<std::uint64_t>( std::chrono::steady_clock::now().time_since_epoch().count() );
}

// the key of the bytes of the file: their hash, never 0. none when it can't be read whole
std::optional<std::uint64_t> keyOf( std::filesystem::path const &file ) {

    std::ifstream input { file, std::ios::binary };
    if( false == input.is_open() ) { return std::nullopt; }
    std::vector<char> buffer( 1 << 20 );
    auto hash { world_logic_cache::fnv1a( std::string_view {} ) };
    while( input ) {
        input.read( buffer.data(), static_cast<std::streamsize>( buffer.size() ) );
        hash = world_logic_cache::fnv1a( std::string_view { buffer.data(), static_cast<std::size_t>( input.gcount() ) }, hash );
    }
    if( false == input.eof() ) { return std::nullopt; }
    return hash | 1u;
}

// writes the source hash into the file where it lies. returns: whether the file took it
bool stampInPlace( std::filesystem::path const &path, std::uint64_t const source ) {

    std::array<char, 8> bytes {};
    for( std::size_t index = 0; index < bytes.size(); ++index ) {
        bytes[ index ] = static_cast<char>( ( source >> ( 8 * index ) ) & 0xFF );
    }
    std::fstream file { path, std::ios::in | std::ios::out | std::ios::binary };
    if( false == file.is_open() ) { return false; }
    file.seekp( static_cast<std::streamoff>( world_cache::source_hash_offset ) );
    file.write( bytes.data(), static_cast<std::streamsize>( bytes.size() ) );
    file.close();
    return false == file.fail();
}

// the header of the cache file; none when it isn't one
std::optional<world_cache::file_header> headerOf( std::filesystem::path const &file ) {

    std::ifstream input { file, std::ios::binary };
    world_cache::reader cache;
    if( ( false == input.is_open() ) || ( false == cache.open( input ).empty() ) ) { return std::nullopt; }
    return cache.header();
}

// what a file of a scenario is: an index with its header and the key it names, another file (a whole cache, or not a cache), or one
// that can't be opened now (none, or replaced by another game at the moment)
struct Index {
    enum class Kind { unreadable, other, index };
    Kind kind { Kind::unreadable };
    world_cache::file_header header;
    std::uint64_t key { 0 };
};
Index indexOf( std::filesystem::path const &file ) {

    using enum Index::Kind;
    std::ifstream input { file, std::ios::binary };
    if( false == input.is_open() ) { return {}; }
    world_cache::reader cache;
    if( false == cache.open( input ).empty() ) { return { other }; }
    for( auto const &entry : cache.package() ) {
        if( entry.tag != sharedTag ) { continue; }
        std::vector<std::byte> data;
        if( ( false == cache.read_package_block( input, entry, data ).empty() ) || ( data.size() != 8 ) ) { return { other }; }
        std::uint64_t key { 0 };
        for( std::size_t at = 0; at < data.size(); ++at ) {
            key |= static_cast<std::uint64_t>( data[ at ] ) << ( 8 * at );
        }
        return { index, cache.header(), key };
    }
    return { other };
}

// the index of the key with the header of the shared file and the source hash of the scenario
world_cache::file_contents indexContents( world_cache::file_header const &shared, std::uint64_t const source, std::uint64_t const key ) {

    world_cache::file_contents contents;
    contents.header = shared;
    contents.header.source_hash = source;
    world_cache::package_block block;
    block.tag = sharedTag;
    for( std::size_t index = 0; index < 8; ++index ) {
        block.data.push_back( static_cast<std::byte>( ( key >> ( 8 * index ) ) & 0xFF ) );
    }
    contents.package.push_back( std::move( block ) );
    return contents;
}

// whether the name is one SharedName() gives: 16 hexadecimal digits and an extension
bool sharedFileName( std::string_view const name ) {

    std::uint64_t key { 0 };
    auto const [ end, failure ] { std::from_chars( name.data(), name.data() + std::min<std::size_t>( name.size(), 16 ), key, 16 ) };
    return ( failure == std::errc {} ) && ( end == name.data() + 16 ) && ( name.size() > 16 ) && ( name[ 16 ] == '.' ) && ( false == name.ends_with( ".tmp" ) );
}

// whether the file is one of a scenario a shared file may stand for
bool cacheFileName( std::string_view const name ) {
    return name.ends_with( ".shapes.eu07" ) || name.ends_with( ".heights.eu07" );
}

// the names of the shared files the indexes in the folder and below it name, into listed. returns: false when the folder couldn't be read
// through, or a file of a scenario couldn't be opened (being replaced by another game at the moment)
bool listIndexes( std::filesystem::path const &root, std::set<std::string, std::less<>> &listed ) {

    std::error_code error;
    for( std::filesystem::recursive_directory_iterator entry { root, std::filesystem::directory_options::skip_permission_denied, error }, end;
         ( false == static_cast<bool>( error ) ) && ( entry != end ); entry.increment( error ) ) {
        std::error_code kind;
        if( ( entry.depth() == 0 ) && ( entry->path().filename() == sharedFolder ) ) {
            // the shared files name none
            entry.disable_recursion_pending();
            continue;
        }
        if( ( false == cacheFileName( entry->path().filename().string() ) ) || ( false == entry->is_regular_file( kind ) ) ) { continue; }
        auto const index { indexOf( entry->path() ) };
        if( index.kind == Index::Kind::unreadable ) { return false; }
        if( index.kind == Index::Kind::index ) {
            listed.insert( std::filesystem::path { SharedName( entry->path().string(), index.key ) }.filename().string() );
        }
    }
    return false == static_cast<bool>( error );
}

// whether the shared file of the key is in place: of the build, its key as its source hash
bool inPlace( std::filesystem::path const &shared, std::uint64_t const engine, std::uint64_t const key ) {

    auto const there { headerOf( shared ) };
    return there.has_value() && ( there->engine_hash == engine ) && ( there->source_hash == key );
}

// puts the temporary file in place as the shared one. the same key stands for the same bytes, so one another game put in place first
// is kept rather than replaced, which Windows refuses while another game reads the file, and is made young as one put in place, for
// RemoveUnlisted(). a few tries, as a file being replaced by another game can't be opened for a moment. returns: the error of the
// last try, none when it's in place
std::error_code place( std::filesystem::path const &temporary, std::filesystem::path const &shared, std::uint64_t const engine, std::uint64_t const key ) {

    constexpr int attempts { 5 };
    std::error_code error;
    for( int attempt = 0; attempt < attempts; ++attempt ) {
        if( attempt > 0 ) { std::this_thread::sleep_for( std::chrono::milliseconds { 10 } ); }
        if( inPlace( shared, engine, key ) ) {
            std::error_code ignored;
            std::filesystem::remove( temporary, ignored );
            std::filesystem::last_write_time( shared, std::filesystem::file_time_type::clock::now(), ignored );
            return {};
        }
        std::filesystem::rename( temporary, shared, error );
        if( false == static_cast<bool>( error ) ) { return {}; }
    }
    return error;
}

// the temporary file goes, and the reason of the failure is given back
std::string fail( std::filesystem::path const &temporary, std::string reason ) {

    std::error_code ignored;
    std::filesystem::remove( temporary, ignored );
    return reason;
}

} // namespace

std::string SharedName( std::string const &file, std::uint64_t const key ) {

    std::filesystem::path const path { file };
    auto const name { path.filename().string() };
    // the last two extensions: .shapes.eu07, .heights.eu07
    auto const last { name.rfind( '.' ) };
    auto const before { ( last == std::string::npos || last == 0 ) ? std::string::npos : name.rfind( '.', last - 1 ) };
    auto const extension { before == std::string::npos ? std::string {} : name.substr( before ) };
    return ( path.parent_path() / sharedFolder / std::format( "{:016x}{}", key, extension ) ).generic_string();
}

Content Resolve( std::string const &file, std::uint64_t const engine, std::uint64_t const source ) {

    auto const index { indexOf( std::filesystem::path { file } ) };
    if( ( index.kind != Index::Kind::index ) || ( index.header.engine_hash != engine ) || ( index.header.source_hash != source ) ) {
        return { file, source };
    }
    return { SharedName( file, index.key ), index.key };
}

std::string Write( std::string const &file, std::uint64_t const source, Writer const &writer, std::string &shared ) {

    std::filesystem::path const path { file };
    auto const folder { path.parent_path() / sharedFolder };
    std::error_code error;
    std::filesystem::create_directories( folder, error );
    auto const temporary { folder / std::format( "{:016x}.tmp", uniqueNumber() ) };
    {
        std::ofstream output { temporary, std::ios::binary | std::ios::trunc };
        if( false == output.is_open() ) { return std::format( "can't write to file \"{}\"", temporary.generic_string() ); }
        std::string failure;
        try {
            writer( output );
            output.close();
        }
        catch( std::exception const &caught ) {
            failure = caught.what();
        }
        if( failure.empty() && output.fail() ) { failure = "the file couldn't be written whole"; }
        if( false == failure.empty() ) {
            output.close();
            return fail( temporary, std::format( "can't write to file \"{}\": {}", temporary.generic_string(), failure ) );
        }
    }
    auto const key { keyOf( temporary ) };
    auto const header { headerOf( temporary ) };
    if( ( false == key.has_value() ) || ( false == header.has_value() ) || ( false == stampInPlace( temporary, *key ) ) ) {
        return fail( temporary, std::format( "can't read back file \"{}\"", temporary.generic_string() ) );
    }
    // the index goes first, so that a removal of the shared files no index names (RemoveUnlisted()) run by another game meanwhile keeps
    // the shared one once it's in place
    if( auto const failure { region_file::write_through_temporary( file, [ &header, source, &key ]( std::ostream &output ) {
            if( auto const reason { world_cache::write( output, indexContents( *header, source, *key ) ) }; false == reason.empty() ) {
                throw std::runtime_error( reason );
            } } ) };
        false == failure.empty() ) {
        return fail( temporary, failure );
    }
    shared = SharedName( file, *key );
    if( auto const failure { place( temporary, std::filesystem::path { shared }, header->engine_hash, *key ) } ) {
        std::error_code ignored;
        std::filesystem::remove( path, ignored );
        return fail( temporary, std::format( "can't replace file \"{}\": {}", shared, failure.message() ) );
    }
    RemoveUnlisted( path.parent_path() );
    return {};
}

void RemoveUnlisted( std::filesystem::path const &folder ) {

    auto const root { folder.empty() ? std::filesystem::path { "." } : folder };
    auto const shared { root / sharedFolder };
    std::error_code error;
    if( false == std::filesystem::is_directory( shared, error ) ) { return; }
    std::set<std::string, std::less<>> listed;
    // a folder that couldn't be read through, or a file of a scenario that couldn't be opened, may hold an index naming any of them
    if( false == listIndexes( root, listed ) ) { return; }
    auto const now { std::filesystem::file_time_type::clock::now() };
    for( std::filesystem::directory_iterator entry { shared, error }, end; ( false == static_cast<bool>( error ) ) && ( entry != end ); entry.increment( error ) ) {
        auto const name { entry->path().filename().string() };
        if( ( false == ( sharedFileName( name ) || name.ends_with( ".tmp" ) ) ) || listed.contains( name ) ) { continue; }
        // a temporary file another game is writing now is younger, and so is a shared file another game has just put in place, whose
        // index was written after the indexes were listed above
        std::error_code ignored;
        if( auto const written { std::filesystem::last_write_time( entry->path(), ignored ) };
            ( false == static_cast<bool>( ignored ) ) && ( now - written > staleAge ) ) {
            std::filesystem::remove( entry->path(), ignored );
        }
    }
}

} // namespace scene::shared_cache
