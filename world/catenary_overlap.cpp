/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "world/catenary_overlap.h"
#include <algorithm>
#include <format>
#include <fstream>
#include <locale>
#include <sstream>
#include <string_view>

namespace catenary {

namespace {

bool
to_number( std::string const &Text, double &Value ) {
    std::istringstream stream { Text };
    stream.imbue( std::locale::classic() );
    stream >> Value;
    return false == stream.fail() && stream.eof();
}

bool
to_role( std::string_view const Text, overlap_role &Role ) {
    using enum overlap_role;
    if( Text == "-" ) { Role = none; return true; }
    if( Text == "anchor" ) { Role = anchor; return true; }
    if( Text == "work" ) { Role = work; return true; }
    if( Text == "lift" ) { Role = lift; return true; }
    return false;
}

} // namespace

std::size_t
overlap_card::first_crossing() const {
    for( std::size_t index = 0; index < poles.size(); ++index ) {
        for( auto const role : poles[ index ].net ) {
            if( role == overlap_role::work || role == overlap_role::lift ) { return index; }
        }
    }
    return poles.size();
}

double
overlap_card::offset( std::size_t const Index ) const {
    double at { 0.0 };
    std::vector along( poles.size(), 0.0 );
    for( std::size_t index = 0; index < poles.size(); ++index ) {
        if( index > 0 ) { at += poles[ index ].distance; }
        along[ index ] = at;
    }
    auto const first { first_crossing() };
    if( Index >= poles.size() || first >= poles.size() ) { return 0.0; }
    return along[ Index ] - along[ first ];
}

double
overlap_card::length() const {
    double total { 0.0 };
    for( std::size_t index = 1; index < poles.size(); ++index ) { total += poles[ index ].distance; }
    return total;
}

bool
overlap_card::fits( int const Network ) const {
    return std::ranges::find( networks, Network ) != networks.end();
}

namespace {

// text without spaces at its ends
std::string
trimmed( std::string_view const Text ) {
    auto const first { Text.find_first_not_of( " \t\r" ) };
    auto const last { Text.find_last_not_of( " \t\r" ) };
    return first == std::string_view::npos ? std::string() : std::string( Text.substr( first, last - first + 1 ) );
}

// reads the cards of overlaps, line by line
class overlap_reader {
public:
    overlap_reader( std::string const &Source, std::vector<overlap_card> &Output, std::vector<std::string> &Errors ) : source( Source ), output( Output ), errors( Errors ) {}

    void read( std::string line ) {
        ++number;
        if( auto const comment { line.find( "//" ) }; comment != std::string::npos ) { line.erase( comment ); }
        std::string title;
        if( auto const colon { line.find( ':' ) }; colon != std::string::npos ) {
            title = trimmed( std::string_view( line ).substr( colon + 1 ) );
            line.erase( colon );
        }
        std::istringstream stream { line };
        words.clear();
        for( std::string word; stream >> word; ) { words.push_back( word ); }
        if( words.empty() ) { return; }
        auto const &key { words[ 0 ] };
        if( key == "overlap" ) { begin_card( title ); return; }
        if( false == open ) { fail( "\"" + key + "\" outside of an overlap" ); return; }
        if( key == "endoverlap" ) { end_card(); return; }
        if( key == "pole" ) { read_pole(); return; }
        // pairs key - number (several in a single line); anchor has two numbers
        std::size_t index { 0 };
        while( index < words.size() && read_value( index ) ) { /* the next pair */ }
    }
    void finish() {
        if( open ) { fail( "the file ends inside overlap " + card.name ); }
    }

private:
    void fail( std::string const &Reason ) {
        errors.push_back( std::format( "Bad overlap file \"{}\" (line {}): {}", source, number, Reason ) );
        good = false;
    }
    void begin_card( std::string_view const title ) {
        if( open ) { fail( R"("overlap" without "endoverlap" before it)" ); }
        card = overlap_card();
        open = true;
        good = true;
        if( words.size() < 2 ) { fail( "\"overlap\" needs a card number" ); return; }
        card.name = words[ 1 ];
        card.title = title;
        for( std::size_t index = 2; index < words.size(); ++index ) { read_header_word( words[ index ] ); }
    }
    void read_header_word( std::string const &Word ) {
        if( Word == "networks" ) { return; }
        if( Word == "curve" ) { card.curve = true; return; }
        double code;
        if( to_number( Word, code ) ) { card.networks.push_back( static_cast<int>( code ) ); }
        else { fail( "unexpected \"" + Word + "\" in the header of " + card.name ); }
    }
    void end_card() {
        open = false;
        if( card.poles.size() < 2 ) { fail( card.name + " has fewer than two poles" ); }
        if( card.first_crossing() >= card.poles.size() ) { fail( card.name + " has no crossing pole" ); }
        if( good ) { output.push_back( card ); }
    }
    void read_pole() {
        overlap_pole pole;
        if( words.size() < 5 || false == to_number( words[ 2 ], pole.distance ) || false == to_role( words[ 3 ], pole.net[ 0 ] ) || false == to_role( words[ 4 ], pole.net[ 1 ] ) ) {
            fail( "\"pole\" needs a name, a distance and the roles of both networks (anchor, work, lift, -)" );
            return;
        }
        pole.name = words[ 1 ];
        pole.same = words.size() > 5 && words[ 5 ] == "same";
        card.poles.push_back( pole );
    }
    bool number_at( std::size_t const At, double &Value ) const { return At < words.size() && to_number( words[ At ], Value ); }
    // entry from the word Index; false when it is wrong and the rest of the line is lost
    bool read_value( std::size_t &index ) {
        auto const &name { words[ index ] };
        if( name == "anchor" ) {
            if( false == number_at( index + 1, card.anchor_rope ) || false == number_at( index + 2, card.anchor_wire ) ) { fail( "\"anchor\" needs two heights" ); return false; }
            index += 3;
            return true;
        }
        double value { 0.0 };
        if( false == number_at( index + 1, value ) ) { fail( "\"" + name + "\" needs a number" ); return false; }
        if( name == "z" ) { card.stagger = value; }
        else if( name == "lift" ) { card.lift = value; }
        else if( name == "common" ) { card.common = value; }
        else if( name == "hk" ) { card.height = value; }
        else { fail( "unexpected \"" + name + "\"" ); return false; }
        index += 2;
        return true;
    }

    std::string const &source;
    std::vector<overlap_card> &output;
    std::vector<std::string> &errors;
    overlap_card card;
    bool open { false };
    bool good { true };
    std::size_t number { 0 };           // line being read
    std::vector<std::string> words;     // and its words
};

} // namespace

void
parse_overlaps( std::vector<std::string> const &Lines, std::string const &Source, std::vector<overlap_card> &Output, std::vector<std::string> &Errors ) {

    overlap_reader reader { Source, Output, Errors };
    for( auto const &line : Lines ) { reader.read( line ); }
    reader.finish();
}

bool
load_overlaps( std::string const &Filename, std::vector<overlap_card> &Output, std::vector<std::string> &Errors ) {
    std::ifstream file { Filename };
    if( false == file.is_open() ) { return false; }
    std::vector<std::string> lines;
    for( std::string line; std::getline( file, line ); ) {
        if( false == line.empty() && line.back() == '\r' ) { line.pop_back(); }
        lines.push_back( line );
    }
    parse_overlaps( lines, Filename, Output, Errors );
    return true;
}

} // namespace catenary
