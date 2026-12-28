#include "world/catenary_layout.h"

#include <algorithm>
#include <memory>
#include <cmath>
#include <format>
#include <fstream>
#include <locale>
#include <ranges>
#include <sstream>
#include <utility>

namespace catenary {

namespace {

bool to_number( std::string const &Text, double &Value ) {
    std::istringstream stream { Text };
    stream.imbue( std::locale::classic() );
    stream >> Value;
    return false == stream.fail() && stream.eof();
}

} // namespace

bool layout_tables::load( std::string const &Filename, std::vector<std::string> &Errors ) {

    std::ifstream file { Filename };
    if( false == file.is_open() ) { return false; }
    std::vector<std::string> tokens;
    std::string line;
    while( std::getline( file, line ) ) {
        if( auto const comment { line.find( "//" ) }; comment != std::string::npos ) { line.erase( comment ); }
        std::istringstream words { line };
        std::string word;
        while( words >> word ) { tokens.push_back( word ); }
    }
    parse( tokens, Filename, Errors );
    return true;
}

void layout_tables::add_messenger_outward( double const Radius, double const Outward ) {

    if( false == m_messengeroutwardread ) { m_messengeroutward.clear(); m_messengeroutwardread = true; }
    m_messengeroutward.emplace_back( Radius, Outward );
    std::ranges::sort( m_messengeroutward );
}

void layout_tables::parse( std::vector<std::string> const &Tokens, std::string const &Source, std::vector<std::string> &Errors ) {

    std::size_t index { 0 };
    auto const count { Tokens.size() };
    while( index < count ) {
        auto const &key { Tokens[ index++ ] };
        if( key == "span" ) {
            // span <symbol> <zone I> <zone II>
            double first { 0.0 };
            double second { 0.0 };
            if( index + 3 <= count && to_number( Tokens[ index + 1 ], first ) && to_number( Tokens[ index + 2 ], second ) ) {
                m_spans[ Tokens[ index ] ] = { first, second };
                index += 3;
            }
            else {
                Errors.push_back( "Bad layout file \"" + Source + R"(": "span" needs a network symbol and two lengths)" );
                index = std::min( index + 3, count );
            }
        }
        else if( key == "curve_messenger" ) {
            // curve_messenger <radius> <shift of the messenger wire to the outside of the curve>
            double radius { 0.0 };
            double outward { 0.0 };
            if( index + 2 <= count && to_number( Tokens[ index ], radius ) && to_number( Tokens[ index + 1 ], outward ) && radius > 0.0 ) {
                add_messenger_outward( radius, outward );
                index += 2;
            }
            else {
                Errors.push_back( "Bad layout file \"" + Source + R"(": "curve_messenger" needs a radius and a shift)" );
                index = std::min( index + 2, count );
            }
        }
        else if( key == "curve_stagger" ) {
            if( double value { 0.0 }; index < count && to_number( Tokens[ index ], value ) && value > 0.0 ) { m_curvestagger = value; }
            else { Errors.push_back( "Bad layout file \"" + Source + R"(": "curve_stagger" needs a positive number)" ); }
            ++index;
        }
        else {
            Errors.push_back( "Bad layout file \"" + Source + "\": unexpected token \"" + key + "\"" );
        }
    }
}

bool line_tables::load( std::string const &Filename, std::vector<std::string> &Errors ) {

    std::ifstream file { Filename };
    if( false == file.is_open() ) { return false; }
    std::string row;
    int number { 0 };
    while( std::getline( file, row ) ) {
        ++number;
        if( false == row.empty() && row.back() == '\r' ) { row.pop_back(); }
        if( row.empty() || row.compare( 0, 2, "//" ) == 0 ) { continue; }
        if( false == parse_row( row ) ) {
            Errors.push_back( std::format( R"(Bad file of the lines "{}", row {}: "{}")", Filename, number, row ) );
        }
    }
    return true;
}

bool line_tables::parse_row( std::string const &Row ) {

    std::istringstream words { Row };
    words.imbue( std::locale::classic() );
    std::string key;
    words >> key;
    if( key == "span" ) {
        line_span span;
        std::string track;
        words >> track >> span.from >> span.to >> span.network >> span.speed;
        if( words.fail() || m_current.empty() || ( track != "N" && track != "P" ) ) { return false; }
        span.track = track.front();
        if( span.network == "none" ) { span.network.clear(); }
        if( span.from > span.to ) { std::swap( span.from, span.to ); }
        m_lines[ m_current ].spans.push_back( span );
        return true;
    }
    if( key != "line" && key != "type" ) { return false; }
    // number of a line or symbol of a catenary, and then the text to the end of the line
    std::string name;
    std::string text;
    words >> name;
    if( words.fail() ) { return false; }
    std::getline( words >> std::ws, text );
    if( key == "type" ) { m_types[ name ] = text; }
    else {
        m_current = name;
        m_lines[ name ].number = name;
        m_lines[ name ].name = text;
    }
    return true;
}

line_entry const *line_tables::line( std::string const &Number ) const {

    auto const lookup { m_lines.find( Number ) };
    return lookup != m_lines.end() ? &lookup->second : nullptr;
}

line_span const *line_tables::find( std::string const &Number, char const Track, double const Km ) const {

    auto const *entry { line( Number ) };
    if( entry == nullptr ) { return nullptr; }
    auto const lookup { std::ranges::find_if( entry->spans, [Track, Km]( line_span const &Span ) {
        return Span.track == Track && Km >= Span.from && Km <= Span.to; } ) };
    return lookup != entry->spans.end() ? std::to_address( lookup ) : nullptr;
}

std::string line_tables::description( std::string const &Symbol ) const {

    auto const lookup { m_types.find( Symbol ) };
    return lookup != m_types.end() ? lookup->second : std::string {};
}

line_tables::type_speeds line_tables::speeds( std::string_view const Symbol ) const {

    std::map<int, double> lengths;
    for( auto const &entry : m_lines | std::views::values ) {
        for( auto const &span : entry.spans ) {
            if( span.speed > 0 && span.network == Symbol ) { lengths[ span.speed ] += span.to - span.from; }
        }
    }
    type_speeds result;
    auto longest { 0.0 };
    for( auto const &[ speed, length ] : lengths ) {
        result.km += length;
        result.highest = std::max( result.highest, speed );
        if( length > longest ) {
            longest = length;
            result.typical = speed;
        }
    }
    return result;
}

double layout_tables::messenger_outward( double const Radius ) const {

    if( Radius <= 0.0 || m_messengeroutward.empty() ) { return 0.0; }
    if( Radius <= m_messengeroutward.front().first ) { return m_messengeroutward.front().second; }
    if( Radius >= m_messengeroutward.back().first ) { return 0.0; }
    for( std::size_t row = 1; row < m_messengeroutward.size(); ++row ) {
        auto const &[ lowRadius, lowShift ] { m_messengeroutward[ row - 1 ] };
        auto const &[ highRadius, highShift ] { m_messengeroutward[ row ] };
        if( Radius > highRadius ) { continue; }
        auto const t { ( Radius - lowRadius ) / ( highRadius - lowRadius ) };
        return lowShift + ( highShift - lowShift ) * t;
    }
    return 0.0;
}

double layout_tables::nominal_span( std::string const &Symbol, int const Zone ) const {

    auto const lookup { m_spans.find( Symbol ) };
    if( lookup == m_spans.end() ) { return 0.0; }
    return ( Zone == 2 ? lookup->second.second : lookup->second.first );
}

std::vector<std::string> layout_tables::symbols() const {

    std::vector<std::string> result;
    for( auto const &symbol : std::views::keys( m_spans ) ) { result.push_back( symbol ); }
    return result;
}

double curve_span( double const Radius, double const Stagger ) {

    if( Radius <= 0.0 || Stagger <= 0.0 ) { return 0.0; }
    return 2.0 * std::sqrt( 2.0 * Radius * Stagger );
}

double span_limit( layout_tables const &Tables, std::string const &Symbol, int const Zone, double const Radius, double const Stagger ) {

    auto const nominal { Tables.nominal_span( Symbol, Zone ) };
    if( nominal <= 0.0 ) { return 0.0; }
    if( Radius <= 0.0 ) { return nominal; }
    return std::min( nominal, curve_span( Radius, Stagger ) );
}

double plan_radius( double const A[ 2 ], double const B[ 2 ], double const C[ 2 ] ) {

    auto const ab { std::hypot( B[ 0 ] - A[ 0 ], B[ 1 ] - A[ 1 ] ) };
    auto const bc { std::hypot( C[ 0 ] - B[ 0 ], C[ 1 ] - B[ 1 ] ) };
    auto const ca { std::hypot( A[ 0 ] - C[ 0 ], A[ 1 ] - C[ 1 ] ) };
    // double area of the triangle
    auto const area2 { std::abs( ( B[ 0 ] - A[ 0 ] ) * ( C[ 1 ] - A[ 1 ] ) - ( B[ 1 ] - A[ 1 ] ) * ( C[ 0 ] - A[ 0 ] ) ) };
    // almost straight: a radius over 20 km is treated as a straight line
    if( area2 < 1e-9 ) { return 0.0; }
    auto const radius { ab * bc * ca / ( 2.0 * area2 ) };
    return ( radius > 20000.0 ? 0.0 : radius );
}

int reach_digit( double const Reach ) {

    if( Reach < 1.45 || Reach >= 4.45 ) { return -1; }
    return std::clamp( static_cast<int>( std::floor( ( Reach - 1.45 ) / 0.30 ) ), 0, 9 );
}

int family_decade( suspension_family const &Family ) {

    return ( Family.swinging ? 1100 : 1200 ) + ( Family.curve ? 30 : 10 ) + ( Family.toward_pole ? 0 : 10 );
}

} // namespace catenary
