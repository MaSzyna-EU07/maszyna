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
#include <cmath>
#include <format>
#include <fstream>
#include <locale>
#include <ranges>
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

double
overlap_net::stagger_at( double const Radius, double const Default ) const {
    if( Radius <= 0.0 || curve.empty() ) { return stagger.value_or( Default ); }
    return std::ranges::min_element( curve, {}, [ Radius ]( auto const &Row ) { return std::abs( Row.first - Radius ); } )->second;
}

std::size_t
overlap_card::first_crossing() const {
    auto const crossing { std::ranges::find_if( poles, []( overlap_pole const &Pole ) {
        return std::ranges::find( Pole.net, overlap_role::anchor ) == Pole.net.end()
            && std::ranges::any_of( Pole.net, []( overlap_role const Role ) { return Role != overlap_role::none; } ); } ) };
    return static_cast<std::size_t>( crossing - poles.begin() );
}

int
overlap_card::network( std::size_t const Net ) const {
    auto const pole { std::ranges::find_if( poles, [ Net ]( overlap_pole const &Pole ) { return Pole.hold[ Net ].network >= 0; } ) };
    return pole != poles.end() ? pole->hold[ Net ].network : -1;
}

overlap_card
overlap_card::mirrored() const {
    auto result { *this };
    std::ranges::reverse( result.poles );
    for( std::size_t index = 0; index < result.poles.size(); ++index ) {
        auto &pole { result.poles[ index ] };
        std::swap( pole.net[ 0 ], pole.net[ 1 ] );
        std::swap( pole.hold[ 0 ], pole.hold[ 1 ] );
        // the distance and the bracket are written at the farther mast of the pair
        auto const original { poles.size() - index };
        pole.distance = index > 0 ? poles[ original ].distance : 0.0;
        pole.same = index > 0 && poles[ original ].same;
    }
    return result;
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
        if( card.section_break() && ( card.poles.size() != 2 || card.poles[ 0 ].net != std::array { overlap_role::work, overlap_role::lift } || card.poles[ 1 ].net != std::array { overlap_role::lift, overlap_role::work } ) ) {
            fail( "a section break needs two poles, \"work lift\" and \"lift work\": " + card.name );
        }
        if( good ) { output.push_back( card ); }
    }
    void read_pole() {
        overlap_pole pole;
        if( words.size() < 5 || false == to_number( words[ 2 ], pole.distance ) || false == to_role( words[ 3 ], pole.net[ 0 ] ) || false == to_role( words[ 4 ], pole.net[ 1 ] ) ) {
            fail( "\"pole\" needs a name, a distance and the roles of both networks (anchor, work, lift, -)" );
            return;
        }
        pole.name = words[ 1 ];
        std::size_t index { 5 };
        if( index < words.size() && words[ index ] == "same" ) { pole.same = true; ++index; }
        overlap_net *net { nullptr };
        while( index < words.size() ) {
            auto const &word { words[ index ] };
            if( word == "A" || word == "B" ) { net = &pole.hold[ word == "A" ? 0 : 1 ]; ++index; }
            else if( net == nullptr ) { ++index; }     // as before: unknown words past the roles are skipped
            else if( false == read_net_value( *net, index ) ) { fail( "unexpected \"" + word + "\" at pole " + pole.name + " of " + card.name ); return; }
        }
        card.poles.push_back( pole );
    }
    // one setting of the catenary on the mast from the word Index on; false when it is wrong
    bool read_net_value( overlap_net &Net, std::size_t &Index ) const {
        auto const &key { words[ Index++ ] };
        if( key == "toward" || key == "away" ) { Net.toward = key == "toward"; return true; }
        if( key == "rope_anchor" ) { Net.rope_anchor = true; return true; }
        if( key == "pair_anchor" ) { Net.pair_anchor = true; return true; }
        if( Index >= words.size() ) { return false; }
        if( key == "family" ) { Net.family = words[ Index++ ]; return true; }
        if( key == "family_inside" ) { Net.family_inside = words[ Index++ ]; return true; }
        if( key == "curve" ) { return read_curve( Net, Index ); }
        double value { 0.0 };
        if( false == number_at( Index++, value ) ) { return false; }
        if( key == "hk" ) { Net.height = value; }
        else if( key == "hk_inside" ) { Net.height_inside = value; }
        else if( key == "z" ) { Net.stagger = value; }
        else if( key == "network" ) { Net.network = static_cast<int>( value ); }
        else { return false; }
        return true;
    }
    // the pairs radius=stagger, as long as they go on
    bool read_curve( overlap_net &Net, std::size_t &Index ) const {
        while( Index < words.size() ) {
            auto const equals { words[ Index ].find( '=' ) };
            if( equals == std::string::npos ) { break; }
            double radius { 0.0 };
            double value { 0.0 };
            if( false == to_number( words[ Index ].substr( 0, equals ), radius ) || false == to_number( words[ Index ].substr( equals + 1 ), value ) ) { return false; }
            Net.curve.emplace_back( radius, value );
            ++Index;
        }
        return false == Net.curve.empty();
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
        else if( name == "break" ) { card.merge = value; }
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
