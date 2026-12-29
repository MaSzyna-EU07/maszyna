/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/RailProfileFile.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <map>
#include <mutex>
#include <system_error>
#include <utility>

#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "world/worldsourcebinary.h"
#include "world/worldsourcerecord.h"
#include "world/worldsourcetracks.h"

namespace rail_profile {

namespace {

struct Stored {
    std::mutex lock;
    bool read { false };
    std::string folder;
    std::map<std::string, std::vector<Point>, std::less<>> noted;
};

Stored &stored() {
    static Stored state;
    return state;
}

std::string fixed( float const Value ) {
    std::array<char, 64> buffer {};
    auto const [ end, error ] { std::to_chars( buffer.data(), buffer.data() + buffer.size(), Value, std::chars_format::fixed ) };
    return error == std::errc {} ? std::string { buffer.data(), end } : std::string { "0" };
}

// the float as the double of its shortest decimal form (0.0975f as 0.0975), which reads back to the same float, and which the record
// keeps in fewer digits
double decimal( float const Value ) {
    auto const text { fixed( Value ) };
    double result { 0.0 };
    std::from_chars( text.data(), text.data() + text.size(), result );
    return result;
}

} // namespace

std::vector<Point> ReadText( cParser &Input ) {

    std::vector<Point> points;
    while( Input.getTokens( 5, true, text_breaks ) ) {
        auto &point { points.emplace_back() };
        Input
            >> point.x
            >> point.y
            >> point.normalX
            >> point.normalY
            >> point.u;
    }
    return points;
}

std::string Text( std::vector<Point> const &Points ) {

    // each number the shortest of fixed notation that reads back to the same float (no exponent, which the game would read otherwise
    // as a whole number)
    std::string text;
    for( auto const &point : Points ) {
        text += std::format( "{} {} {} {} {}\n", fixed( point.x ), fixed( point.y ), fixed( point.normalX ), fixed( point.normalY ), fixed( point.u ) );
    }
    return text;
}

world_source_record::Record RecordOf( std::vector<Point> const &Points ) {

    world_source_record::Record record;
    record.type = world_source_tracks::rail_profile_tag;
    record.form = 0;
    world_source_record::Value points { true, {}, {}, {} };
    for( auto const &point : Points ) {
        for( auto const value : { point.x, point.y, point.normalX, point.normalY, point.u } ) {
            points.numbers.push_back( decimal( value ) );
        }
    }
    record.values.push_back( std::move( points ) );
    return record;
}

std::string PointsOf( world_source_record::Record const &Record, std::vector<Point> &Points ) {

    if( Record.type != world_source_tracks::rail_profile_tag || Record.form != 0 || Record.values.size() != 1 ) {
        return "it holds no profile of the rails";
    }
    // the schema of the points, without the check of the game's reading, which a file of data needs no parser for
    auto const &numbers { Record.values.front().numbers };
    if( numbers.size() % 5 != 0 || false == std::ranges::all_of( numbers, []( double const Number ) { return std::isfinite( Number ); } ) ) {
        return "its points aren't five finite numbers each";
    }
    Points.clear();
    for( std::size_t at = 0; at + 4 < numbers.size(); at += 5 ) {
        Points.push_back( {
            static_cast<float>( numbers[ at ] ), static_cast<float>( numbers[ at + 1 ] ), static_cast<float>( numbers[ at + 2 ] ),
            static_cast<float>( numbers[ at + 3 ] ), static_cast<float>( numbers[ at + 4 ] ) } );
    }
    return {};
}

std::string Pack( std::vector<Point> const &Points ) {

    world_source_binary::FieldWriter fields;
    world_source_record::Write( fields, RecordOf( Points ) );
    return world_source_binary::Pack( file_type, { fields.Bytes() } );
}

std::string Unpack( std::string_view const Bytes, std::vector<Point> &Points ) {

    std::string fields;
    if( auto failure { world_source_binary::Unpack( Bytes, file_type, fields ) }; false == failure.empty() ) {
        return failure;
    }
    world_source_binary::FieldReader reader { fields };
    world_source_record::Record record;
    if( auto failure { world_source_record::Read( reader, record ) }; false == failure.empty() ) {
        return failure;
    }
    if( false == reader.Done() ) {
        return "its fields are broken";
    }
    return PointsOf( record, Points );
}

std::string StoredName( std::string const &SceneryFolder, std::string const &Name ) {

    return std::format( "{}source/railprofiles/railprofile_{}.eu07", SceneryFolder, Name );
}

void ReadStored( bool const Read, std::string_view const SceneryFolder ) {

    auto &state { stored() };
    std::scoped_lock const lock { state.lock };
    state.read = Read;
    state.folder = SceneryFolder;
}

bool ReadStoredProfile( std::string const &Name, std::vector<Point> &Points ) {

    std::string path;
    {
        auto &state { stored() };
        std::scoped_lock const lock { state.lock };
        if( false == state.read ) {
            return false;
        }
        path = StoredName( state.folder, Name );
    }
    std::ifstream file { std::filesystem::path { path }, std::ios::binary };
    if( false == file.is_open() ) {
        return false;
    }
    std::string const bytes { std::istreambuf_iterator<char>( file ), std::istreambuf_iterator<char>() };
    if( auto const failure { Unpack( bytes, Points ) }; false == failure.empty() ) {
        ErrorLog( std::format( R"(Bad world source: the profile of the rails "{}" can't be read: {})", path, failure ) );
        return false;
    }
    WriteLog( std::format( R"(World source: the profile of the rails "{}" is read from its stored file "{}")", Name, path ) );
    return true;
}

void Note( std::string const &Name, std::vector<Point> const &Points ) {

    auto &state { stored() };
    std::scoped_lock const lock { state.lock };
    state.noted.insert_or_assign( Name, Points );
}

std::vector<std::pair<std::string, std::vector<Point>>> Noted() {

    auto &state { stored() };
    std::scoped_lock const lock { state.lock };
    return { state.noted.begin(), state.noted.end() };
}

} // namespace rail_profile
