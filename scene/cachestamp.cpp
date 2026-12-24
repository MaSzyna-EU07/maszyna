/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "scene/cachestamp.h"

#include "scene/regionfile.h"
#include "world/worldcache.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <filesystem>
#include <format>
#include <fstream>
#include <ios>
#include <system_error>
#include <vector>

namespace scene::cache_stamp {

namespace {

// the kinds of node whose load puts no shape into the region before the cache of the shapes is written: the roads, the sweeps, the
// junctions, the road points and the power lines make theirs after it on each load, and the shapes of the models of 3d terrain, told
// by their negative range, go into it. (the blocks of gfx.geometry.compact.cache without world.terrain are matched to the shapes
// loaded one by one, BlockMatches(), so a block of a road moved isn't taken)
constexpr std::array shapeFreeKinds { std::string_view { "model" }, std::string_view { "track" }, std::string_view { "traction" },
    std::string_view { "tractionpowersource" }, std::string_view { "memcell" }, std::string_view { "eventlauncher" }, std::string_view { "sound" },
    std::string_view { "dynamic" } };

// the engine hash lies right ahead of the source hash
constexpr std::size_t engineHashOffset { world_cache::source_hash_offset - 8 };

// the bytes of the fixed part of the header read, up to the end of the source hash
using HeaderBytes = std::array<char, world_cache::source_hash_offset + 8>;
using StampBytes = std::array<char, 8>;

std::uint64_t littleEndian( HeaderBytes const &Bytes, std::size_t const Offset, std::size_t const Size ) {

    std::uint64_t value { 0 };
    for( std::size_t index = Size; index > 0; --index ) {
        value = ( value << 8 ) | static_cast<unsigned char>( Bytes[ Offset + index - 1 ] );
    }
    return value;
}

StampBytes stampBytes( std::uint64_t const Source ) {

    StampBytes bytes {};
    for( std::size_t index = 0; index < bytes.size(); ++index ) {
        bytes[ index ] = static_cast<char>( static_cast<unsigned char>( ( Source >> ( 8 * index ) ) & 0xFF ) );
    }
    return bytes;
}

// what in the text makes shapes, or could: an include, whose text isn't seen here, or a definition of a node of another kind than
// shapeFreeKinds, or of a model of 3d terrain or whose range is given by a parameter. empty when there's nothing such. every node
// definition starts with the token node: node, its ranges max and min, its name, its kind
std::string shapeMaker( std::string const &Text ) {

    auto const tokens { scenery_text::tokenize( Text ) };
    for( std::size_t index = 0; index < tokens.size(); ++index ) {
        auto const &token { tokens[ index ].text };
        if( token == "include" ) { return "an include"; }
        if( token != "node" ) { continue; }
        if( index + 4 >= tokens.size() ) { return "a node definition cut short"; }
        auto const &kind { tokens[ index + 4 ].text };
        if( std::ranges::find( shapeFreeKinds, kind ) == shapeFreeKinds.end() ) { return std::format( "a node of the kind {}", kind ); }
        if( kind != "model" ) { continue; }
        auto const &range { tokens[ index + 2 ].text };
        double rangemin { 0.0 };
        if( auto const [ end, error ] { std::from_chars( range.data(), range.data() + range.size(), rangemin ) }; ( error != std::errc {} ) || ( end != range.data() + range.size() ) ) {
            return std::format( "a model of the range {}", range );
        }
        if( rangemin < 0.0 ) { return "a model of 3d terrain"; }
    }
    return {};
}

// the reason the edit refuses the re-stamp; empty when it doesn't
std::string editRefusal( SaveEdit const &Edit, TemplateReader const &ReadTemplate ) {

    switch( Edit.kind ) {
        case SaveEditKind::shape: {
            return std::format( "a shape removed in {}", Edit.file );
        }
        case SaveEditKind::include: {
            auto const tokens { scenery_text::tokenize( Edit.text ) };
            if( ( Edit.instance == 0 ) || ( tokens.size() < 2 ) || ( tokens.front().text != "include" ) ) {
                return std::format( "an include of a layer, or one removed, in {}", Edit.file );
            }
            auto const file { Edit.text.substr( tokens[ 1 ].begin, tokens[ 1 ].end - tokens[ 1 ].begin ) };
            auto const text { ReadTemplate( file ) };
            if( false == text.has_value() ) {
                return std::format( "the template {} included in {} can't be read", file, Edit.file );
            }
            if( auto const maker { shapeMaker( *text ) }; false == maker.empty() ) {
                return std::format( "the template {} included in {} holds {}", file, Edit.file, maker );
            }
            return {};
        }
        case SaveEditKind::node: {
            if( true == Edit.text.empty() ) {
                return std::format( "a node removed in {}", Edit.file );
            }
            break;
        }
        default: {
            break;
        }
    }
    if( auto const maker { shapeMaker( Edit.text ) }; false == maker.empty() ) {
        return std::format( "the edit of {} holds {}", Edit.file, maker );
    }
    return {};
}

// the header of a cache file which tells whether a load may take it
struct Stamp {
    std::uint64_t engine { 0 };
    std::uint64_t source { 0 };
};

// the engine and the source hash of the cache file; nothing when it isn't a cache file of the world format this game reads
std::optional<Stamp> stampOf( std::filesystem::path const &File ) {

    std::ifstream input( File, std::ios::binary );
    HeaderBytes header {};
    if( false == static_cast<bool>( input.read( header.data(), static_cast<std::streamsize>( header.size() ) ) ) ) { return std::nullopt; }
    if( ( littleEndian( header, 0, 4 ) != world_cache::file_magic ) || ( littleEndian( header, 4, 4 ) != world_cache::file_type )
     || ( littleEndian( header, 8, 2 ) != world_cache::version_major ) ) {
        return std::nullopt;
    }
    return Stamp { littleEndian( header, engineHashOffset, 8 ), littleEndian( header, world_cache::source_hash_offset, 8 ) };
}

// the source hash of the cache file; nothing when it isn't a cache file of the world format this game reads
std::optional<std::uint64_t> sourceOf( std::filesystem::path const &File ) {

    auto const stamp { stampOf( File ) };
    if( false == stamp.has_value() ) { return std::nullopt; }
    return stamp->source;
}

// writes the source hash into the file where it lies. returns: whether the file took it
bool writeInPlace( std::filesystem::path const &File, std::uint64_t const Source ) {

    std::fstream file( File, std::ios::in | std::ios::out | std::ios::binary );
    if( false == file.is_open() ) { return false; }
    auto const bytes { stampBytes( Source ) };
    file.seekp( static_cast<std::streamoff>( world_cache::source_hash_offset ) );
    file.write( bytes.data(), static_cast<std::streamsize>( bytes.size() ) );
    file.flush();
    auto const written { false == file.fail() };
    file.close();
    return written && ( false == file.fail() );
}

// copies the file to the output with the source hash in place of the one it holds. the file is closed again when it returns, before the
// copy replaces it
void copyStamped( std::filesystem::path const &File, std::ostream &Output, std::uint64_t const Source ) {

    std::ifstream input( File, std::ios::binary );
    if( false == input.is_open() ) {
        throw std::ios_base::failure( std::format( "\"{}\" can't be read", File.string() ) );
    }
    auto const stamp { stampBytes( Source ) };
    std::vector<char> buffer( 1 << 20 );
    std::size_t position { 0 };
    while( input ) {
        input.read( buffer.data(), static_cast<std::streamsize>( buffer.size() ) );
        auto const count { static_cast<std::size_t>( input.gcount() ) };
        for( std::size_t index = 0; index < stamp.size(); ++index ) {
            if( auto const at { world_cache::source_hash_offset + index }; ( at >= position ) && ( at < position + count ) ) {
                buffer[ at - position ] = stamp[ index ];
            }
        }
        Output.write( buffer.data(), static_cast<std::streamsize>( count ) );
        position += count;
    }
    if( false == input.eof() ) {
        throw std::ios_base::failure( std::format( "\"{}\" can't be read", File.string() ) );
    }
}

// writes a copy of the file with the source hash, which then replaces the file. returns: the empty string on success, the reason of
// the failure otherwise
std::string writeCopy( std::filesystem::path const &File, std::uint64_t const Source ) {

    return region_file::write_through_temporary( File.string(), [ &File, Source ]( std::ostream &Output ) { copyStamped( File, Output, Source ); } );
}

} // namespace

std::string Refusal( std::span<SaveEdit const> const Edits, TemplateReader const &ReadTemplate ) {

    if( true == Edits.empty() ) { return "the save listed no edits"; }
    for( auto const &edit : Edits ) {
        if( auto const reason { editRefusal( edit, ReadTemplate ) }; false == reason.empty() ) { return reason; }
    }
    return {};
}

Result Restamp( std::filesystem::path const &File, std::uint64_t const Engine, std::uint64_t const Oldsource, std::uint64_t const Newsource ) {
    using enum scene::cache_stamp::Outcome;

    std::error_code error;
    if( false == std::filesystem::exists( File, error ) ) { return { absent, "there's no file" }; }
    auto const stamp { stampOf( File ) };
    if( false == stamp.has_value() ) { return { foreign, "it isn't a cache file of the world format of this version" }; }
    if( stamp->engine != Engine ) { return { foreign, "it was made by another build" }; }
    if( stamp->source == Newsource ) { return { restamped, {} }; }
    if( stamp->source != Oldsource ) { return { foreign, "it wasn't made with the logic cache replaced" }; }
    if( writeInPlace( File, Newsource ) && ( sourceOf( File ) == Newsource ) ) { return { restamped, {} }; }
    auto const failure { writeCopy( File, Newsource ) };
    auto const now { sourceOf( File ) };
    if( now == Newsource ) { return { restamped, {} }; }
    if( now == Oldsource ) { return { failed, std::format( "it can't be written ({}), it's left as it was", failure ) }; }
    // a header which holds neither source hash isn't left behind: without the file the next load makes it anew
    std::filesystem::remove( File, error );
    return { failed, std::format( "it can't be written ({}), it's removed", failure ) };
}

TiedResult RestampTied( TiedFiles const &Files, std::uint64_t const Oldsource, std::uint64_t const Newsource ) {

    TiedResult result;
    result.heights = Restamp( Files.heights, Files.heightsEngine, Oldsource, Newsource );
    if( result.heights.outcome == Outcome::failed ) {
        result.shapes = { Outcome::failed, "left as it was, as the height layer couldn't be given the new source hash" };
        return result;
    }
    result.shapes = Restamp( Files.shapes, Files.shapesEngine, Oldsource, Newsource );
    return result;
}

AfterPatch RestampAfterPatch( TiedCaches const &Caches, std::span<SaveEdit const> const Edits, TemplateReader const &ReadTemplate ) {

    AfterPatch result;
    if( false == Caches.shapes ) { return result; }
    if( auto const refusal { Refusal( Edits, ReadTemplate ) }; false == refusal.empty() ) {
        result.stale = std::format( "the caches of the shapes and the heights aren't given the new source hash: {}", refusal );
        return result;
    }
    if( auto const &files { result.files.emplace( RestampTied( Caches.files, Caches.oldSource, Caches.newSource ) ) }; ( files.shapes.outcome != Outcome::restamped ) || ( files.heights.outcome == Outcome::failed ) ) {
        result.stale = "the cache of the shapes isn't current";
    }
    else if( Caches.heights && Caches.terrain && ( files.heights.outcome != Outcome::restamped ) ) {
        // the far terrain isn't drawn until the height layer is made anew. a scenery with no terrain has none made of it, so that a height
        // layer left of it from before, foreign, counts as none: a load doesn't draw it (FarTerrainTiles::Open() takes only the current
        // one), and a full build leaves it as it is
        result.stale = "the height layer isn't current";
    }
    return result;
}

} // namespace scene::cache_stamp
