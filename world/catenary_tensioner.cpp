/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "world/catenary_tensioner.h"

#include <format>
#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <numbers>
#include <fstream>
#include <sstream>
#include <string_view>

namespace catenary {

namespace {

double const kPi { std::numbers::pi };

std::vector<std::string> words_of( std::string Line ) {
    if( auto const comment { Line.find( "//" ) }; comment != std::string::npos ) { Line.erase( comment ); }
    std::istringstream stream { Line };
    std::vector<std::string> words;
    std::string word;
    while( stream >> word ) { words.push_back( word ); }
    return words;
}

bool number_of( std::string const &Word, double &Value ) {
    try {
        std::size_t used { 0 };
        Value = std::stod( Word, &used );
        return used == Word.size();
    }
    catch( std::invalid_argument const & ) { return false; }   // std::stod
    catch( std::out_of_range const & ) { return false; }
}

// położenie z interpolacją liniową w tablicy rosnącej; Index i Fraction między Index a Index + 1. false poza zakresem
bool bracket( std::vector<double> const &Values, double const Value, std::size_t &Index, double &Fraction ) {
    if( Values.size() < 2 ) { Index = 0; Fraction = 0.0; return Values.size() == 1 && Value == Values.front(); }
    auto inside { true };
    auto value { Value };
    if( value < Values.front() ) { value = Values.front(); inside = false; }
    if( value > Values.back() ) { value = Values.back(); inside = false; }
    Index = 0;
    while( Index + 2 < Values.size() && value > Values[ Index + 1 ] ) { ++Index; }
    auto const span { Values[ Index + 1 ] - Values[ Index ] };
    Fraction = span > 0.0 ? ( value - Values[ Index ] ) / span : 0.0;
    return inside;
}

struct vec {
    double x { 0.0 };
    double y { 0.0 };
    double z { 0.0 };
    friend vec operator+( vec const &A, vec const &B ) { return { A.x + B.x, A.y + B.y, A.z + B.z }; }
    friend vec operator-( vec const &A, vec const &B ) { return { A.x - B.x, A.y - B.y, A.z - B.z }; }
    friend vec operator*( vec const &A, double const B ) { return { A.x * B, A.y * B, A.z * B }; }
};
double dot( vec const &A, vec const &B ) { return A.x * B.x + A.y * B.y + A.z * B.z; }
vec cross( vec const &A, vec const &B ) { return { A.y * B.z - A.z * B.y, A.z * B.x - A.x * B.z, A.x * B.y - A.y * B.x }; }
double length( vec const &A ) { return std::sqrt( dot( A, A ) ); }
vec unit( vec const &A ) { auto const l { length( A ) }; return l > 1e-12 ? A * ( 1.0 / l ) : vec { 1.0, 0.0, 0.0 }; }
// składowa wektora: 0 - x, 1 - y, 2 - z
double component( vec const &A, int const Index ) {
    if( Index == 0 ) { return A.x; }
    if( Index == 1 ) { return A.y; }
    return A.z;
}

// obrót: kolumny to osie części w układzie urządzenia
void set_rotation( tensioner_placement &Placement, vec const &X, vec const &Y, vec const &Z ) {
    std::array const axes { X, Y, Z };
    for( int row = 0; row < 3; ++row ) {
        for( int column = 0; column < 3; ++column ) {
            auto const &axis { axes[ column ] };
            Placement.rotation[ row * 3 + column ] = component( axis, row );
        }
    }
}

// oś Y części możliwie wzdłuż Y urządzenia, prostopadła do Direction
vec side_of( vec const &Direction ) {
    vec const y { 0.0, 1.0, 0.0 };
    auto const side { y - Direction * dot( y, Direction ) };
    return length( side ) > 1e-9 ? unit( side ) : vec { 0.0, 0.0, 1.0 };
}

tensioner_placement placed( std::string_view Role, std::string_view Part, vec const &At ) {
    tensioner_placement placement;
    placement.role = Role;
    placement.part = Part;
    placement.position[ 0 ] = At.x;
    placement.position[ 1 ] = At.y;
    placement.position[ 2 ] = At.z;
    return placement;
}

// część liniowa: biegnie w -X części (modele Jana: 4440 z hole_1 na -X), więc -X części w kierunku Direction
tensioner_placement placed_along( std::string const &Role, std::string const &Part, vec const &At, vec const &Direction ) {
    auto placement { placed( Role, Part, At ) };
    auto const x { unit( Direction ) * -1.0 };
    auto const y { side_of( x ) * -1.0 };
    set_rotation( placement, x, y, cross( x, y ) );
    return placement;
}

// łańcuch części liniowych od From w kierunku Direction; zwraca koniec
vec place_chain( std::vector<tensioner_link> const &Links, std::string const &Role, vec From, vec const &Direction, tensioner_result &Result ) {
    auto const step { unit( Direction ) };
    int index { 0 };
    for( auto const &link : Links ) {
        // "~część": część odwrócona - jej zero (pin_a) na końcu tego odcinka, biegnie z powrotem (uchwyt 4440 przy rolce ruchomej)
        auto const reversed { false == link.name.empty() && link.name[ 0 ] == '~' };
        auto const name { reversed ? link.name.substr( 1 ) : link.name };
        auto const end { From + step * link.length };
        auto placement { placed_along( std::format( "{}.{}", Role, ++index ), name, reversed ? end : From, reversed ? step * -1.0 : step ) };
        if( link.roll != 0.0 ) {
            // obrót wokół osi części (kolumna X): Y i Z obracają się w swojej płaszczyźnie
            auto const angle { link.roll * kPi / 180.0 };
            auto const c { std::cos( angle ) };
            auto const s { std::sin( angle ) };
            for( int r = 0; r < 3; ++r ) {
                auto const y { placement.rotation[ r * 3 + 1 ] };
                auto const z { placement.rotation[ r * 3 + 2 ] };
                placement.rotation[ r * 3 + 1 ] = c * y + s * z;
                placement.rotation[ r * 3 + 2 ] = -s * y + c * z;
            }
        }
        Result.parts.push_back( placement );
        From = end;
    }
    return From;
}

} // namespace

void tensioner_table::formula_values( double const Temperature, double const Distance, double &B, double &S ) const {
    auto const shift { Distance * alpha * ( Temperature - tn ) };
    B = bn - shift;
    S = sn - 4.0 * shift;
}

int tensioner_color( std::string_view Name ) {
    if( Name == "zolty" || Name == "1" ) { return 1; }
    if( Name == "szary" || Name == "2" ) { return 2; }
    if( Name == "zolty_pedzel" || Name == "3" ) { return 3; }
    if( Name == "szary_brzydki" || Name == "4" ) { return 4; }
    return 0;
}

bool tensioner_table::lookup( double const Temperature, double const Distance, double &B, double &S ) const {
    if( formula ) {
        formula_values( Temperature, Distance, B, S );
        return true;
    }
    B = 0.0;
    S = 0.0;
    if( temperatures.empty() || distances.empty() ) { return false; }
    std::size_t row { 0 };
    std::size_t column { 0 };
    double down { 0.0 };
    double across { 0.0 };
    auto const inside_d { bracket( distances, Distance, row, down ) };
    auto const inside_t { bracket( temperatures, Temperature, column, across ) };
    auto const value = [ & ]( std::vector<std::vector<double>> const &Table ) {
        auto const at = [ & ]( std::size_t const R, std::size_t const C ) {
            return Table[ std::min( R, Table.size() - 1 ) ][ std::min( C, Table[ 0 ].size() - 1 ) ];
        };
        auto const top { at( row, column ) * ( 1.0 - across ) + at( row, column + 1 ) * across };
        auto const bottom { at( row + 1, column ) * ( 1.0 - across ) + at( row + 1, column + 1 ) * across };
        return top * ( 1.0 - down ) + bottom * down;
    };
    B = value( b );
    S = value( s );
    return inside_d && inside_t;
}

tensioner_type const *tensioner_device::type( int const Code ) const {
    for( auto const &entry : types ) { if( entry.code == Code ) { return &entry; } }
    return nullptr;
}

bool tensioner_catalog::load( std::string const &Filename, std::vector<std::string> &Errors ) {
    std::ifstream file { Filename };
    if( false == file.is_open() ) { return false; }
    std::vector<std::string> lines;
    std::string line;
    while( std::getline( file, line ) ) {
        if( false == line.empty() && line.back() == '\r' ) { line.pop_back(); }
        lines.push_back( line );
    }
    parse( lines, Filename, Errors );
    return true;
}

namespace {

// czytanie katalogu: plik, numer wiersza i lista błędów
struct catalog_reader {
    std::string const &source;
    std::vector<std::string> &errors;
    int number { 0 };

    void report( std::string const &Text ) const { errors.push_back( std::format( "{}:{}: {}", source, number, Text ) ); }
    // pary "część długość" od pozycji From
    void links_of( std::vector<std::string> const &Words, std::size_t const From, std::vector<tensioner_link> &Links ) const {
        for( auto k { From }; k + 1 < Words.size(); k += 2 ) {
            tensioner_link link;
            link.name = Words[ k ];
            if( auto const at { link.name.find( '@' ) }; at != std::string::npos ) {
                if( false == number_of( link.name.substr( at + 1 ), link.roll ) ) { report( "bad roll in \"" + link.name + "\"" ); }
                link.name.erase( at );
            }
            if( false == number_of( Words[ k + 1 ], link.length ) ) { report( "bad length \"" + Words[ k + 1 ] + "\"" ); return; }
            Links.push_back( link );
        }
        if( ( Words.size() - From ) % 2 != 0 ) { report( "\"" + Words[ 0 ] + "\": a part without a length" ); }
    }
};

// koniec tablicy montażowej: wiersze b i s po wartości na każdą temperaturę; wiersz o innej liczbie wartości jest
// zgłaszany i odpada cały, bo lookup() czyta b i s każdej odległości pod indeksami temperatur
void table_end( catalog_reader const &Reader, tensioner_table &Table ) {
    for( auto const &row : Table.b ) {
        if( row.size() != Table.temperatures.size() ) { Reader.report( "table " + Table.name + ": a row of b has a wrong number of values" ); }
    }
    for( auto const &row : Table.s ) {
        if( row.size() != Table.temperatures.size() ) { Reader.report( "table " + Table.name + ": a row of s has a wrong number of values" ); }
    }
    auto const columns { Table.temperatures.size() };
    for( auto row { Table.distances.size() }; row-- > 0; ) {
        if( Table.b[ row ].size() == columns && Table.s[ row ].size() == columns ) { continue; }
        auto const at { static_cast<std::ptrdiff_t>( row ) };
        Table.distances.erase( Table.distances.begin() + at );
        Table.b.erase( Table.b.begin() + at );
        Table.s.erase( Table.s.begin() + at );
    }
}

void table_temperatures( catalog_reader const &Reader, std::vector<std::string> const &Words, tensioner_table &Table ) {
    Table.temperatures.clear();
    for( std::size_t k = 1; k < Words.size(); ++k ) {
        double value;
        if( number_of( Words[ k ], value ) ) { Table.temperatures.push_back( value ); }
        else { Reader.report( "bad temperature \"" + Words[ k ] + "\"" ); }
    }
}

void table_row( catalog_reader const &Reader, std::vector<std::string> const &Words, tensioner_table &Table ) {
    double distance;
    if( false == number_of( Words[ 1 ], distance ) ) { Reader.report( "bad distance \"" + Words[ 1 ] + "\"" ); return; }
    std::vector<double> *target { nullptr };
    Table.distances.push_back( distance );
    Table.b.emplace_back();
    Table.s.emplace_back();
    for( std::size_t k = 2; k < Words.size(); ++k ) {
        if( Words[ k ] == "b" ) { target = &Table.b.back(); continue; }
        if( Words[ k ] == "s" ) { target = &Table.s.back(); continue; }
        double value;
        if( target == nullptr || false == number_of( Words[ k ], value ) ) { Reader.report( "bad value \"" + Words[ k ] + "\"" ); continue; }
        target->push_back( value );
    }
}

// wiersz tablicy montażowej; false - koniec tablicy (endtable)
bool table_line( catalog_reader const &Reader, std::vector<std::string> const &Words, tensioner_table &Table ) {
    auto const &keyword { Words[ 0 ] };
    if( keyword == "endtable" ) { table_end( Reader, Table ); return false; }
    if( keyword == "temperatures" ) { table_temperatures( Reader, Words, Table ); return true; }
    if( keyword == "row" && Words.size() > 2 ) { table_row( Reader, Words, Table ); return true; }
    Reader.report( "unknown keyword \"" + keyword + "\" in a table" );
    return true;
}

// wiersz w treści urządzenia
struct device_context {
    catalog_reader const &reader;
    std::vector<std::string> const &words;
    tensioner_device &device;
    std::vector<tensioner_weight> const &weights;   // ciężary zdefiniowane do tej pory
};

void device_series( device_context &Context ) {
    auto const &words { Context.words };
    auto &device { Context.device };
    // series <mała rolka> <odstęp osi w bloku> <zaczep liny od osi dużej stałej> [holder [~]<uchwyt stały>] (~ - odwrócony: zero w zaczepie liny)
    device.small_pulley = words[ 1 ];
    if( false == number_of( words[ 2 ], device.small_spacing ) || false == number_of( words[ 3 ], device.dead_end ) ) { Context.reader.report( "series: bad numbers" ); }
    if( words.size() >= 6 && words[ 4 ] == "holder" ) { device.fixed_holder = words[ 5 ]; }
}

void device_messenger_equalizer( device_context &Context ) {
    auto const &words { Context.words };
    auto &device { Context.device };
    // messenger_equalizer <część> <długość> [spread <rozstaw lin>] [z]
    device.messenger_equalizer.name = words[ 1 ];
    if( false == number_of( words[ 2 ], device.messenger_equalizer.length ) ) { Context.reader.report( "bad length \"" + words[ 2 ] + "\"" ); }
    std::size_t k { 3 };
    while( k < words.size() ) {
        if( words[ k ] == "spread" && k + 1 < words.size() ) { number_of( words[ ++k ], device.messenger_spread ); }
        else if( words[ k ] == "z" ) { device.messenger_equalizer_z = true; }
        ++k;
    }
}

void device_only( device_context &Context ) {
    auto const &words { Context.words };
    if( words[ 1 ] == "messenger" || words[ 1 ] == "contact" ) { Context.device.only = words[ 1 ]; }
    else { Context.reader.report( "only: messenger or contact" ); }
}

void device_split( device_context &Context ) {
    Context.device.split_messenger = Context.words[ 1 ];
    Context.device.split_contact = Context.words[ 2 ];
}

void device_frame( device_context &Context ) {
    auto const &words { Context.words };
    auto &device { Context.device };
    device.frame = words[ 1 ];
    double side { -1.0 };
    if( false == number_of( words[ 2 ], device.frame_length ) || false == number_of( words[ 3 ], device.frame_y ) || false == number_of( words[ 4 ], side ) ) { Context.reader.report( "frame: bad numbers" ); }
    device.frame_side = side < 0.0 ? -1 : 1;
    device.frame_owner = words.size() >= 6 && words[ 5 ] == "owner";
}

void device_guide( device_context &Context ) {
    auto const &words { Context.words };
    auto &device { Context.device };
    device.guide = words[ 1 ];
    if( false == number_of( words[ 2 ], device.guide_length ) ) { Context.reader.report( "bad guide length \"" + words[ 2 ] + "\"" ); }
    for( std::size_t k = 3; k + 1 < words.size(); k += 2 ) {
        if( words[ k ] == "mount" ) { number_of( words[ k + 1 ], device.guide_mount ); }
        else if( words[ k ] == "bottom" ) { number_of( words[ k + 1 ], device.guide_bottom ); }
        else { Context.reader.report( "unknown guide keyword \"" + words[ k ] + "\"" ); }
    }
}

// słowo opisu wsporników od K; false - nieznane, dalsze słowa nie są czytane
bool bracket_key( device_context const &Context, tensioner_device::bracket_set &Set, std::size_t &K ) {
    auto const &words { Context.words };
    auto const &key { words[ K ] };
    if( ( key == "top" || key == "bottom" ) && K + 2 < words.size() ) {
        // "-": bez tej części (uchwyt bez tyłu, np. 4570 na słupach przestrzennych)
        ( key == "top" ? Set.top_front : Set.bottom_front ) = words[ K + 1 ] == "-" ? std::string{} : words[ K + 1 ];
        ( key == "top" ? Set.top_back : Set.bottom_back ) = words[ K + 2 ] == "-" ? std::string{} : words[ K + 2 ];
        K += 3;
        return true;
    }
    if( key == "hole" && K + 2 < words.size() ) { number_of( words[ K + 1 ], Set.hole_out ); number_of( words[ K + 2 ], Set.hole_drop ); K += 3; return true; }
    if( key == "bolt" && K + 1 < words.size() ) { number_of( words[ K + 1 ], Set.bolt ); K += 2; return true; }
    Context.reader.report( "unknown brackets keyword \"" + key + "\"" );
    return false;
}

void device_brackets( device_context &Context ) {
    auto const &words { Context.words };
    tensioner_device::bracket_set set;
    std::size_t k { 1 };
    for( ; k < words.size() && words[ k ] != "top" && words[ k ] != "bottom" && words[ k ] != "hole" && words[ k ] != "bolt"; ++k ) {
        set.poles.push_back( words[ k ] );
    }
    while( k < words.size() ) {
        if( false == bracket_key( Context, set, k ) ) { break; }
    }
    Context.device.brackets.push_back( set );
}

// słowo opisu starej prowadnicy od K; false - nieznane, dalsze słowa nie są czytane
bool old_guide_key( device_context &Context, std::size_t &K ) {
    auto const &words { Context.words };
    auto &device { Context.device };
    auto const &key { words[ K ] };
    if( key == "rings" ) {
        ++K;
        double z { 0.0 };
        while( K < words.size() && number_of( words[ K ], z ) ) { device.old_rings.push_back( z ); ++K; }
        return true;
    }
    if( key == "rod" && K + 4 < words.size() ) {
        device.old_rod = words[ K + 1 ];
        for( int axis = 0; axis < 3; ++axis ) {
            if( false == number_of( words[ K + 2 + axis ], device.old_rod_at[ axis ] ) ) { Context.reader.report( "old_guide: bad rod position" ); }
        }
        K += 5;
        return true;
    }
    if( key == "count" && K + 1 < words.size() ) {
        double count { 4.0 };
        number_of( words[ K + 1 ], count );
        device.old_rods = std::max( 0, static_cast<int>( count + 0.5 ) );
        K += 2;
        return true;
    }
    if( key == "turn" && K + 1 < words.size() ) { number_of( words[ K + 1 ], device.old_rod_turn ); K += 2; return true; }
    Context.reader.report( "unknown old_guide keyword \"" + key + "\"" );
    return false;
}

// stara prowadnica 0454: "old_guide <pierścień> <mount> rings <z>... rod <pręt> <x> <y> <z> [count <n>] [turn <stopnie>]"
void device_old_guide( device_context &Context ) {
    auto const &words { Context.words };
    auto &device { Context.device };
    device.old_ring = words[ 1 ];
    if( false == number_of( words[ 2 ], device.old_ring_mount ) ) { Context.reader.report( "old_guide: bad ring mount \"" + words[ 2 ] + "\"" ); }
    device.old_rings.clear();
    for( std::size_t k = 3; k < words.size(); ) {
        if( false == old_guide_key( Context, k ) ) { break; }
    }
    if( device.old_rings.empty() ) { Context.reader.report( "old_guide: no ring heights (\"rings <z>...\")" ); }
}

// słowo opisu wsporników pierścieni od K; false - nieznane, dalsze słowa nie są czytane
bool ring_bracket_key( device_context const &Context, tensioner_device::ring_bracket_set &Set, std::size_t &K ) {
    auto const &words { Context.words };
    auto const &key { words[ K ] };
    if( ( key == "low" || key == "high" ) && K + 2 < words.size() ) {
        ( key == "low" ? Set.low_front : Set.high_front ) = words[ K + 1 ] == "-" ? std::string{} : words[ K + 1 ];
        ( key == "low" ? Set.low_back : Set.high_back ) = words[ K + 2 ] == "-" ? std::string{} : words[ K + 2 ];
        K += 3;
        return true;
    }
    if( key == "hole" && K + 2 < words.size() ) { number_of( words[ K + 1 ], Set.hole_out ); number_of( words[ K + 2 ], Set.hole_drop ); K += 3; return true; }
    Context.reader.report( "unknown ring_brackets keyword \"" + key + "\"" );
    return false;
}

// wsporniki pierścieni starej prowadnicy: "ring_brackets <słupy...> [hole <przed czołem> <pod zerem>] low <przód> <tył> high <przód> <tył>"
void device_ring_brackets( device_context &Context ) {
    auto const &words { Context.words };
    tensioner_device::ring_bracket_set set;
    std::size_t k { 1 };
    for( ; k < words.size() && words[ k ] != "low" && words[ k ] != "high" && words[ k ] != "hole"; ++k ) {
        set.poles.push_back( words[ k ] );
    }
    while( k < words.size() ) {
        if( false == ring_bracket_key( Context, set, k ) ) { break; }
    }
    Context.device.ring_brackets.push_back( set );
}

void device_pivot( device_context &Context ) {
    auto const &words { Context.words };
    auto &device { Context.device };
    number_of( words[ 1 ], device.pivot_top );
    number_of( words[ 2 ], device.pivot_bottom );
    if( words.size() >= 5 && words[ 3 ] == "rise" ) { number_of( words[ 4 ], device.mount_rise ); }
}

void device_ring( device_context &Context ) {
    auto const &words { Context.words };
    auto &device { Context.device };
    device.ring = words[ 1 ];
    if( false == number_of( words[ 2 ], device.ring_arm ) ) { Context.reader.report( "bad ring arm \"" + words[ 2 ] + "\"" ); }
    for( std::size_t k = 3; k + 1 < words.size(); k += 2 ) {
        if( words[ k ] == "turn" ) { number_of( words[ k + 1 ], device.ring_turn ); }
        else if( words[ k ] == "at" ) { number_of( words[ k + 1 ], device.ring_at ); }
        else { Context.reader.report( "unknown ring keyword \"" + words[ k ] + "\"" ); }
    }
}

void device_beam( device_context &Context ) {
    auto const &words { Context.words };
    auto &device { Context.device };
    device.beam_clamp = words[ 1 ];
    device.beam_shackle.name = words[ 3 ];
    if( false == number_of( words[ 2 ], device.beam_reach ) || false == number_of( words[ 4 ], device.beam_shackle.length ) ) { Context.reader.report( "bad beam fitting" ); }
}

tensioner_link &clamp_link_of( tensioner_device &Device, std::string_view const Keyword ) {
    if( Keyword == "messenger_clamp" ) { return Device.messenger_clamp; }
    if( Keyword == "contact_clamp" ) { return Device.contact_clamp; }
    if( Keyword == "contact_clamp_old" ) { return Device.contact_clamp_old; }
    return Device.equalizer;
}

void device_clamp( device_context &Context ) {
    auto const &words { Context.words };
    auto &device { Context.device };
    auto const &keyword { words[ 0 ] };
    auto &link { clamp_link_of( device, keyword ) };
    link.name = words[ 1 ];
    if( false == number_of( words[ 2 ], link.length ) ) { Context.reader.report( "bad length \"" + words[ 2 ] + "\"" ); }
    if( keyword == "equalizer" && words.size() >= 5 && words[ 3 ] == "spread" ) { number_of( words[ 4 ], device.equalizer_spread ); }
}

void device_safety( device_context &Context ) {
    auto const &words { Context.words };
    auto &device { Context.device };
    // safety <ramię przy rolce stałej> <ramię przy ruchomej> <rozstaw otworów> <odsunięcie w bok>
    device.safety_fixed = words[ 1 ];
    device.safety_moving = words[ 2 ];
    number_of( words[ 3 ], device.safety_arm );
    number_of( words[ 4 ], device.safety_offset );
}

void device_safety_series( device_context &Context ) {
    auto const &words { Context.words };
    auto &device { Context.device };
    device.series_arm_fixed = words[ 1 ];
    device.series_arm_moving = words[ 2 ];
    device.series_bar = words[ 3 ];
    number_of( words[ 4 ], device.series_arm );
    number_of( words[ 5 ], device.series_bar_length );
    number_of( words[ 6 ], device.safety_offset );
}

void device_title( device_context &Context ) {
    auto const &words { Context.words };
    auto &device { Context.device };
    device.title.clear();
    for( std::size_t k = 1; k < words.size(); ++k ) { device.title += ( k > 1 ? " " : "" ) + words[ k ]; }
}

// "stack <ciężar> <liczba>...": pary, dopóki słowo jest nazwą zdefiniowanego ciężaru
void type_stack( device_context const &Context, tensioner_type &Type, std::size_t &K ) {
    auto const &words { Context.words };
    auto const &weights { Context.weights };
    while( K + 1 < words.size() && weights.end() != std::ranges::find_if( weights, [ & ]( tensioner_weight const &W ) { return W.name == words[ K ]; } ) ) {
        double count;
        if( false == number_of( words[ K + 1 ], count ) ) { Context.reader.report( "bad count \"" + words[ K + 1 ] + "\"" ); break; }
        Type.stack.emplace_back( words[ K ], static_cast<int>( count ) );
        K += 2;
    }
}

// słowo opisu typu od K; false - nieznane, dalsze słowa nie są czytane
bool type_key( device_context const &Context, tensioner_type &Type, std::size_t &K ) {
    auto const &words { Context.words };
    auto const &key { words[ K++ ] };
    if( key == "stack" ) { type_stack( Context, Type, K ); return true; }
    if( key == "lever" && K + 2 < words.size() ) {
        Type.messenger_hole = words[ K++ ];
        Type.contact_hole = words[ K++ ];
        Type.axis_hole = words[ K++ ];
        return true;
    }
    if( key == "second" && K + 2 < words.size() ) {
        Type.second_messenger_hole = words[ K++ ];
        Type.second_contact_hole = words[ K++ ];
        Type.second_axis_hole = words[ K++ ];
        return true;
    }
    if( key == "rod" && K < words.size() ) { Type.rod = words[ K++ ]; return true; }
    if( key == "clamp" && K < words.size() ) { Type.messenger_clamp = words[ K++ ]; return true; }
    Context.reader.report( "type " + words[ 1 ] + ": unknown keyword \"" + key + "\" (a weight has to be defined before the device)" );
    return false;
}

void device_type( device_context &Context ) {
    auto const &words { Context.words };
    tensioner_type type;
    double code;
    if( false == number_of( words[ 1 ], code ) ) { Context.reader.report( "bad type \"" + words[ 1 ] + "\"" ); return; }
    type.code = static_cast<int>( code );
    for( std::size_t k = 2; k < words.size(); ) {
        if( false == type_key( Context, type, k ) ) { break; }
    }
    Context.device.types.push_back( type );
}

// słowo kluczowe urządzenia, najmniejsza liczba słów jego wiersza i to, co je czyta
struct device_key {
    std::string_view name;
    std::size_t words;
    void ( *read )( device_context & );
};

constexpr auto kDeviceKeys { std::to_array<device_key>( {
    { "mount", 0, []( device_context &Context ) { Context.reader.links_of( Context.words, 1, Context.device.mount ); } },
    { "holder", 0, []( device_context &Context ) { Context.reader.links_of( Context.words, 1, Context.device.holder ); } },
    { "hanger", 0, []( device_context &Context ) { Context.reader.links_of( Context.words, 1, Context.device.hanger ); } },
    { "messenger", 0, []( device_context &Context ) { Context.reader.links_of( Context.words, 1, Context.device.messenger ); } },
    { "contact", 0, []( device_context &Context ) { Context.reader.links_of( Context.words, 1, Context.device.contact ); } },
    { "cascade", 0, []( device_context &Context ) { Context.reader.links_of( Context.words, 1, Context.device.cascade ); } },
    { "series", 4, device_series },
    { "messenger_each", 0, []( device_context &Context ) { Context.reader.links_of( Context.words, 1, Context.device.messenger_each ); } },
    { "contact_each", 0, []( device_context &Context ) { Context.reader.links_of( Context.words, 1, Context.device.contact_each ); } },
    { "messenger_equalizer", 3, device_messenger_equalizer },
    { "only", 2, device_only },
    { "split", 3, device_split },
    { "frame", 5, device_frame },
    { "messenger2", 0, []( device_context &Context ) { Context.reader.links_of( Context.words, 1, Context.device.messenger2 ); } },
    { "guide", 3, device_guide },
    { "brackets", 2, device_brackets },
    { "old_guide", 3, device_old_guide },
    { "ring_brackets", 2, device_ring_brackets },
    { "pivot", 3, device_pivot },
    { "ring", 3, device_ring },
    { "messenger_old", 0, []( device_context &Context ) { Context.reader.links_of( Context.words, 1, Context.device.messenger_old ); } },
    { "contact_old", 0, []( device_context &Context ) { Context.reader.links_of( Context.words, 1, Context.device.contact_old ); } },
    { "beam", 5, device_beam },
    { "messenger_clamp", 3, device_clamp },
    { "contact_clamp", 3, device_clamp },
    { "contact_clamp_old", 3, device_clamp },
    { "equalizer", 3, device_clamp },
    { "safety", 5, device_safety },
    { "safety_series", 7, device_safety_series },
    { "title", 2, device_title },
    { "type", 2, device_type },
} ) };

// wiersz urządzenia; false - koniec urządzenia (enddevice)
bool device_line( device_context &Context ) {
    auto const &keyword { Context.words[ 0 ] };
    if( keyword == "enddevice" ) { return false; }
    if( auto const found { std::ranges::find( kDeviceKeys, std::string_view { keyword }, &device_key::name ) }; found != kDeviceKeys.end() && Context.words.size() >= found->words ) { found->read( Context ); }
    else { Context.reader.report( "unknown keyword \"" + keyword + "\" in a device" ); }
    return true;
}

// wiersz "device <nazwa> <klucz> <wartość>..."
void device_kind( catalog_reader const &Reader, tensioner_device &Device, std::string const &Value ) {
    if( Value == "fixed" ) { Device.fixed = true; }
    else if( Value == "split" ) { Device.split = true; }
    else if( Value != "weights" ) { Reader.report( "device " + Device.name + ": unknown kind \"" + Value + "\"" ); }
}

void device_header( catalog_reader const &Reader, std::vector<std::string> const &Words, tensioner_device &Device ) {
    std::size_t k { 2 };
    while( k + 1 < Words.size() ) {
        auto const &key { Words[ k ] };
        auto const &value { Words[ k + 1 ] };
        if( key == "table" ) { Device.table = value; }
        else if( key == "pulley" ) { Device.pulley = value; }
        else if( key == "lever" ) { Device.lever = value; }
        else if( key == "lever2" ) { Device.lever2 = value; }
        else if( key == "rod" ) { Device.rod = value; }
        else if( key == "kind" ) { device_kind( Reader, Device, value ); }
        else if( key == "rope" ) { Device.rope = value; }
        else if( key == "rope_diameter" ) { number_of( value, Device.rope_diameter ); }
        else if( key == "rope_eye" && k + 2 < Words.size() ) { Device.rope_eye = value; number_of( Words[ k + 2 ], Device.rope_eye_length ); ++k; }
        else if( key == "rope_spacer" && k + 2 < Words.size() ) { Device.rope_spacer = value; number_of( Words[ k + 2 ], Device.rope_spacer_length ); ++k; }
        else { Reader.report( "device " + Device.name + ": unknown keyword \"" + key + "\"" ); }
        k += 2;
    }
}

// "formula <bn> <sn> <tn> <alfa>": cztery liczby
void table_formula( catalog_reader const &Reader, std::vector<std::string> const &Words, std::size_t const K, tensioner_table &Entry ) {
    if( K + 4 < Words.size() && number_of( Words[ K + 1 ], Entry.bn ) && number_of( Words[ K + 2 ], Entry.sn )
     && number_of( Words[ K + 3 ], Entry.tn ) && number_of( Words[ K + 4 ], Entry.alpha ) ) { Entry.formula = true; }
    else { Reader.report( "table " + Entry.name + ": formula needs bn sn tn alpha" ); }
}

// "base <inna>": wartości innej, wcześniejszej tablicy
void table_base( catalog_reader const &Reader, std::vector<std::string> const &Words, std::size_t const K, tensioner_catalog const &Catalog, tensioner_table &Entry ) {
    auto const *base { Catalog.table( Words[ K + 1 ] ) };
    if( base == nullptr ) { Reader.report( "table " + Entry.name + ": no base table " + Words[ K + 1 ] + " before it" ); return; }
    Entry.temperatures = base->temperatures;
    Entry.distances = base->distances;
    Entry.b = base->b;
    Entry.s = base->s;
    Entry.formula = base->formula;
    Entry.bn = base->bn;
    Entry.sn = base->sn;
    Entry.tn = base->tn;
    Entry.alpha = base->alpha;
}

void table_shift( tensioner_table &Entry, double const ShiftB, double const ShiftS ) {
    for( auto &row : Entry.b ) { for( auto &value : row ) { value += ShiftB; } }
    for( auto &row : Entry.s ) { for( auto &value : row ) { value += ShiftS; } }
    Entry.bn += ShiftB;
    Entry.sn += ShiftS;
}

// wiersz "table <nazwa> ..."; true dla tablicy pochodnej, bez własnych wierszy
bool catalog_table( catalog_reader const &Reader, std::vector<std::string> const &Words, tensioner_catalog const &Catalog, tensioner_table &Entry ) {
    // "table <nazwa> base <inna> shift_b <m> shift_s <m> ..." - jednowierszowa, wartości innej tablicy przesunięte
    // o stałą (tablice 0011-6/-7/-8 różnią się od 0011-1 tylko położeniem nominalnym)
    Entry.name = Words[ 1 ];
    double shiftb { 0.0 };
    double shifts { 0.0 };
    auto derived { false };
    std::size_t k { 2 };
    while( k + 1 < Words.size() ) {
        if( auto const &key { Words[ k ] }; key == "height" ) { number_of( Words[ k + 1 ], Entry.height ); }
        else if( key == "rod" ) { number_of( Words[ k + 1 ], Entry.rod ); }
        else if( key == "shift_b" ) { number_of( Words[ k + 1 ], shiftb ); }
        else if( key == "shift_s" ) { number_of( Words[ k + 1 ], shifts ); }
        else if( key == "formula" ) {
            table_formula( Reader, Words, k, Entry );
            k += 3; // pętla doda jeszcze 2
        }
        else if( key == "base" ) {
            derived = true;
            table_base( Reader, Words, k, Catalog, Entry );
        }
        else { Reader.report( "table " + Entry.name + ": unknown keyword \"" + key + "\"" ); }
        k += 2;
    }
    if( derived ) { table_shift( Entry, shiftb, shifts ); }
    return derived;
}

tensioner_weight catalog_weight( catalog_reader const &Reader, std::vector<std::string> const &Words ) {
    tensioner_weight weight;
    weight.name = Words[ 1 ];
    for( std::size_t k = 2; k + 1 < Words.size(); k += 2 ) {
        if( Words[ k ] == "height" ) { number_of( Words[ k + 1 ], weight.height ); }
        else if( Words[ k ] == "mass" ) { number_of( Words[ k + 1 ], weight.mass ); }
        else if( Words[ k ] == "turn" ) { number_of( Words[ k + 1 ], weight.turn ); }
        else if( Words[ k ] == "model" ) { weight.model = Words[ k + 1 ]; }
        else if( Words[ k ] == "offset" ) { double value { 0.0 }; number_of( Words[ k + 1 ], value ); weight.offset = static_cast<int>( value ); }
        else { Reader.report( "weight " + weight.name + ": unknown keyword \"" + Words[ k ] + "\"" ); }
    }
    return weight;
}

tensioner_pulley catalog_pulley( catalog_reader const &Reader, std::vector<std::string> const &Words ) {
    tensioner_pulley pulley;
    pulley.name = Words[ 1 ];
    for( std::size_t k = 2; k + 1 < Words.size(); k += 2 ) {
        double value { 0.0 };
        number_of( Words[ k + 1 ], value );
        if( Words[ k ] == "diameter" ) { pulley.diameter = value; }
        else if( Words[ k ] == "width" ) { pulley.width = value; }
        else if( Words[ k ] == "grooves" ) { pulley.grooves = static_cast<int>( value ); }
        else if( Words[ k ] == "sheave" ) { pulley.sheave = Words[ k + 1 ]; }
        else { Reader.report( "pulley " + pulley.name + ": unknown keyword \"" + Words[ k ] + "\"" ); }
    }
    return pulley;
}

tensioner_lever catalog_lever( catalog_reader const &Reader, std::vector<std::string> const &Words ) {
    tensioner_lever lever;
    lever.name = Words[ 1 ];
    for( std::size_t k = 2; k < Words.size(); ) {
        if( Words[ k ] != "hole" || k + 3 >= Words.size() ) { Reader.report( "lever " + lever.name + ": unknown keyword \"" + Words[ k ] + "\"" ); break; }
        double along;
        if( double aside; number_of( Words[ k + 2 ], along ) && number_of( Words[ k + 3 ], aside ) ) { lever.holes[ Words[ k + 1 ] ] = { along, aside }; }
        else { Reader.report( "lever " + lever.name + ": bad hole \"" + Words[ k + 1 ] + "\"" ); }
        k += 4;
    }
    return lever;
}

// listy katalogu, do których trafiają wpisy spoza tablic i urządzeń
struct catalog_lists {
    std::vector<tensioner_table> &tables;
    std::vector<tensioner_weight> &weights;
    std::vector<tensioner_pulley> &pulleys;
    std::vector<tensioner_lever> &levers;
    std::vector<tensioner_device> &devices;
    std::map<std::string, double, std::less<>> &lengths;
    std::map<std::string, int, std::less<>> &networks;
};

// wiersz poza tablicą i urządzeniem; Table i Device - otwarte nim tablica albo urządzenie
void catalog_entry( catalog_reader const &Reader, std::vector<std::string> const &Words, tensioner_catalog const &Catalog, catalog_lists &Lists, tensioner_table *&Table, tensioner_device *&Device ) {
    auto const &keyword { Words[ 0 ] };
    if( keyword == "network" && Words.size() >= 4 && Words[ 2 ] == "as" ) {
        double code;
        if( false == number_of( Words[ 3 ], code ) ) { Reader.report( "bad network code \"" + Words[ 3 ] + "\"" ); return; }
        Lists.networks[ Words[ 1 ] ] = static_cast<int>( code );
        return;
    }
    if( keyword == "table" && Words.size() >= 2 ) {
        tensioner_table entry;
        auto const derived { catalog_table( Reader, Words, Catalog, entry ) };
        Lists.tables.push_back( entry );
        if( false == derived ) { Table = &Lists.tables.back(); }
        return;
    }
    if( keyword == "weight" && Words.size() >= 2 ) { Lists.weights.push_back( catalog_weight( Reader, Words ) ); return; }
    if( keyword == "pulley" && Words.size() >= 2 ) { Lists.pulleys.push_back( catalog_pulley( Reader, Words ) ); return; }
    if( keyword == "lever" && Words.size() >= 2 ) { Lists.levers.push_back( catalog_lever( Reader, Words ) ); return; }
    if( keyword == "part" && Words.size() >= 4 && Words[ 2 ] == "length" ) {
        if( double value; number_of( Words[ 3 ], value ) ) { Lists.lengths[ Words[ 1 ] ] = value; }
        else { Reader.report( "part " + Words[ 1 ] + ": bad length" ); }
        return;
    }
    if( keyword == "device" && Words.size() >= 2 ) {
        Lists.devices.emplace_back();
        Device = &Lists.devices.back();
        Device->name = Words[ 1 ];
        device_header( Reader, Words, *Device );
        return;
    }
    Reader.report( "unknown keyword \"" + keyword + "\"" );
}

} // namespace

void tensioner_catalog::parse( std::vector<std::string> const &Lines, std::string const &Source, std::vector<std::string> &Errors ) {
    tensioner_table *table { nullptr };
    tensioner_device *device { nullptr };
    catalog_reader reader { Source, Errors };
    catalog_lists lists { m_tables, m_weights, m_pulleys, m_levers, m_devices, m_lengths, m_networks };
    for( auto const &text : Lines ) {
        ++reader.number;
        auto const words { words_of( text ) };
        if( words.empty() ) { continue; }
        // tablica montażowa
        if( table != nullptr ) {
            if( false == table_line( reader, words, *table ) ) { table = nullptr; }
            continue;
        }
        // urządzenie
        if( device != nullptr ) {
            if( device_context context { reader, words, *device, m_weights }; false == device_line( context ) ) { device = nullptr; }
            continue;
        }
        catalog_entry( reader, words, *this, lists, table, device );
    }
    resolve_type_clamps();
    if( table != nullptr ) {
        reader.report( "table " + table->name + " without endtable" );
        table_end( reader, *table );
    }
    if( device != nullptr ) { reader.report( "device " + device->name + " without enddevice" ); }
}

void tensioner_catalog::resolve_type_clamps() {
    for( auto &device : m_devices ) {
        for( auto &type : device.types ) {
            if( auto const found { m_lengths.find( type.messenger_clamp ) }; found != m_lengths.end() ) { type.messenger_clamp_length = found->second; }
        }
    }
}

tensioner_table const *tensioner_catalog::table( std::string_view Name ) const {
    for( auto const &entry : m_tables ) { if( entry.name == Name ) { return &entry; } }
    return nullptr;
}
tensioner_weight const *tensioner_catalog::weight( std::string_view Name ) const {
    for( auto const &entry : m_weights ) { if( entry.name == Name ) { return &entry; } }
    return nullptr;
}
tensioner_pulley const *tensioner_catalog::pulley( std::string_view Name ) const {
    for( auto const &entry : m_pulleys ) { if( entry.name == Name ) { return &entry; } }
    return nullptr;
}
tensioner_device::bracket_set const *tensioner_device::brackets_for( std::string const &Pole ) const {
    bracket_set const *best { nullptr };
    std::size_t length { 0 };
    for( auto const &set : brackets ) {
        for( auto const &pole : set.poles ) {
            if( Pole.rfind( pole, 0 ) == 0 && ( best == nullptr || pole.size() > length ) ) { best = &set; length = pole.size(); }
        }
    }
    return best;
}

tensioner_device::ring_bracket_set const *tensioner_device::ring_brackets_for( std::string const &Pole ) const {
    ring_bracket_set const *best { nullptr };
    std::size_t length { 0 };
    for( auto const &set : ring_brackets ) {
        for( auto const &pole : set.poles ) {
            if( Pole.rfind( pole, 0 ) == 0 && ( best == nullptr || pole.size() > length ) ) { best = &set; length = pole.size(); }
        }
    }
    return best;
}

tensioner_lever const *tensioner_catalog::lever( std::string_view Name ) const {
    for( auto const &entry : m_levers ) { if( entry.name == Name ) { return &entry; } }
    return nullptr;
}
int tensioner_catalog::code_for( std::string const &Symbol, int const Code ) const {
    auto const found { m_networks.find( Symbol ) };
    return ( found != m_networks.end() ? found->second : Code );
}

void tensioner_catalog::add_halves() {
    std::vector<tensioner_device> wholes;
    std::ranges::copy_if( m_devices, std::back_inserter( wholes ), []( tensioner_device const &Device ) {
        return false == Device.fixed && false == Device.split && Device.only.empty() && Device.name.find( '-' ) == std::string::npos; } );
    for( auto const &whole : wholes ) {
        add_half( whole, true );
        add_half( whole, false );
    }
}

namespace {

// stos na część naciągu Share: z góry ubywa ciężarów (wszystkie po 27 kg), na dole zostają te same
void cut_stack( std::vector<std::pair<std::string, int>> &Stack, double const Share ) {
    int total { 0 };
    for( auto const &[ name, count ] : Stack ) { total += count; }
    auto surplus { total - static_cast<int>( std::lround( Share * total ) ) };
    while( surplus > 0 && false == Stack.empty() ) {
        auto const taken { std::min( surplus, Stack.back().second ) };
        Stack.back().second -= taken;
        surplus -= taken;
        if( Stack.back().second == 0 ) { Stack.pop_back(); }
    }
}

} // namespace

namespace {

// typy połówki dźwigni: stos podzielony między linę nośną a przewody jezdne, naciąg na otworze odwrotnie do jego ramienia
std::vector<tensioner_type> half_types( tensioner_device const &Whole, tensioner_lever const *Lever, bool const Messenger ) {
    std::vector<tensioner_type> types;
    if( Lever == nullptr ) { return types; }
    for( auto type : Whole.types ) {
        if( false == type.second_axis_hole.empty() ) { continue; }
        auto const arm = [ Lever, axis = Lever->holes.find( type.axis_hole ) ]( std::string const &Hole ) {
            auto const found { Lever->holes.find( Hole ) };
            return found == Lever->holes.end() || axis == Lever->holes.end() ? 0.0 : std::abs( found->second.first - axis->second.first );
        };
        auto const messenger { arm( type.messenger_hole ) };
        auto const contact { arm( type.contact_hole ) };
        if( messenger + contact < 1e-9 ) { continue; }
        cut_stack( type.stack, ( Messenger ? contact : messenger ) / ( messenger + contact ) );
        types.push_back( type );
    }
    return types;
}

// typy sieci urządzenia Split, których Into jeszcze nie ma, z prętem tego urządzenia
void add_split_types( tensioner_device const &Split, tensioner_device &Into ) {
    for( auto type : Split.types ) {
        if( std::ranges::any_of( Into.types, [ &type ]( tensioner_type const &Known ) { return Known.code == type.code; } ) ) { continue; }
        if( type.rod.empty() ) { type.rod = Split.rod; }
        Into.types.push_back( type );
    }
}

} // namespace

void tensioner_catalog::add_half( tensioner_device const &Whole, bool const Messenger ) {
    auto half { Whole };
    half.name += ( Messenger ? "-m" : "-c" );
    half.title.clear();
    half.only = ( Messenger ? "messenger" : "contact" );
    if( device( half.name ) != nullptr ) { return; }    // jest w danych
    half.types = half_types( Whole, lever( Whole.lever ), Messenger );
    // sieci tylko z rozdzielonymi stosami: stosy połówek z ciężarami tej samej średnicy (pierścień), z ich prętem; dwie liny przez
    // dźwignię albo wyrównywacz - osobne urządzenie ("-m-32", "-m-35"), dobiera się samo jak w 0482
    std::vector<tensioner_device> variants;
    for( auto const &split : m_devices ) {
        if( split.only != half.only || split.fixed || split.frame.empty() || split.ring != Whole.ring ) { continue; }
        auto variant { half };
        auto const twin { false == split.messenger_equalizer.name.empty() };
        if( twin ) {
            variant.name += split.name.substr( split.name.rfind( '-' ) );
            variant.types.clear();
            variant.messenger = split.messenger;
            variant.messenger_equalizer = split.messenger_equalizer;
            variant.messenger_equalizer_z = split.messenger_equalizer_z;
            variant.messenger_spread = split.messenger_spread;
            variant.messenger_each = split.messenger_each;
        }
        add_split_types( split, twin ? variant : half );
        if( twin ) { variants.push_back( variant ); }
    }
    m_devices.push_back( half );
    m_devices.insert( m_devices.end(), variants.begin(), variants.end() );
}

tensioner_device const *tensioner_catalog::device( std::string_view Name ) const {
    for( auto const &entry : m_devices ) { if( entry.name == Name ) { return &entry; } }
    return nullptr;
}

namespace {

// długość uchwytu krańcowego liny nośnej: podmienionego przez typ sieci, gdy katalog ją zna, inaczej uchwytu urządzenia
double messenger_clamp_length( tensioner_device const &Device, tensioner_type const &Type ) {
    if( Type.messenger_clamp.empty() || Type.messenger_clamp_length <= 0.0 ) { return Device.messenger_clamp.length; }
    return Type.messenger_clamp_length;
}

// obrót układu konstrukcji względem urządzenia: o kąt wokół pionu przez zero (czoło); części konstrukcji liczone w nim, potem tu
struct structure_frame {
    explicit structure_frame( double const Angle ) : angle( Angle ), ca( std::cos( Angle ) ), sa( std::sin( Angle ) ) {}
    vec at( vec const &P ) const { return vec { ca * P.x - sa * P.y, sa * P.x + ca * P.y, P.z }; }
    // części od numeru From z układu konstrukcji do układu urządzenia
    void turn( tensioner_result &Result, std::size_t const From ) const {
        if( angle == 0.0 ) { return; }
        for( auto k { From }; k < Result.parts.size(); ++k ) {
            auto &part { Result.parts[ k ] };
            auto const p { at( vec { part.position[ 0 ], part.position[ 1 ], part.position[ 2 ] } ) };
            part.position[ 0 ] = p.x; part.position[ 1 ] = p.y; part.position[ 2 ] = p.z;
            for( int c = 0; c < 3; ++c ) {
                auto const q { at( vec { part.rotation[ c ], part.rotation[ 3 + c ], part.rotation[ 6 + c ] } ) };
                part.rotation[ c ] = q.x; part.rotation[ 3 + c ] = q.y; part.rotation[ 6 + c ] = q.z;
            }
        }
    }
    double angle;
    double ca;
    double sa;
};

void copy_point( vec const &P, double *Out ) { Out[ 0 ] = P.x; Out[ 1 ] = P.y; Out[ 2 ] = P.z; }

// uwaga o tej samej treści tylko raz
void warn_once( tensioner_result &Result, std::string const &Text ) {
    if( std::ranges::find( Result.warnings, Text ) == Result.warnings.end() ) { Result.warnings.push_back( Text ); }
}

// uchwyt na czole konstrukcji: -X modelu przed czoło (obrót o 180 stopni wokół pionu); Upside: do góry nogami (otwór nad zerem)
void place_front( std::string const &Role, std::string const &Part, vec const &At, bool const Upside, tensioner_result &Result ) {
    if( Part.empty() ) { return; }
    auto placement { placed( Role, Part, At ) };
    if( Upside ) { set_rotation( placement, vec { -1.0, 0.0, 0.0 }, vec { 0.0, 1.0, 0.0 }, vec { 0.0, 0.0, -1.0 } ); }
    else { set_rotation( placement, vec { -1.0, 0.0, 0.0 }, vec { 0.0, -1.0, 0.0 }, vec { 0.0, 0.0, 1.0 } ); }
    Result.parts.push_back( placement );
}

// tył uchwytu: na tylnej ścianie konstrukcji, -X modelu na zewnątrz (w -X urządzenia)
void place_back( std::string const &Role, std::string const &Part, vec const &At, bool const Upside, tensioner_device::bracket_set const &Brackets,
    tensioner_input const &Input, tensioner_result &Result ) {
    if( Part.empty() ) { return; }
    auto const depth { Input.depth ? Input.depth( At.z ) : 0.0 };
    if( depth <= 0.0 ) { return; }
    auto placement { placed( Role, Part, vec { -depth, At.y, At.z } ) };
    if( Upside ) { set_rotation( placement, vec { 1.0, 0.0, 0.0 }, vec { 0.0, -1.0, 0.0 }, vec { 0.0, 0.0, -1.0 } ); }
    Result.parts.push_back( placement );
    if( depth > Brackets.bolt + 1e-6 ) { warn_once( Result, "the bracket bolts are shorter than the structure is deep" ); }
}

// część obrócona o 180 stopni wokół swojej długiej osi
void
turn_half( tensioner_placement &Part ) {
    auto &r { Part.rotation };
    for( auto const column : { 1, 2 } ) { for( int row = 0; row < 3; ++row ) { r[ row * 3 + column ] = -r[ row * 3 + column ]; } }
}

// kotwienie stałe: przegubowy uchwyt (4430) w parze uchwytów konstrukcji na wysokości liny i drugi na wysokości przewodów,
// łańcuchy do drutów wycelowane w ostatnie podwieszenie. Uchwyty w układzie konstrukcji (structure_angle) jak przy ciężarowym
class fixed_anchor {
public:
    fixed_anchor( tensioner_device const &Device, tensioner_type const &Type, tensioner_input const &Input, tensioner_result &Result )
        : m_device( Device ), m_type( Type ), m_input( Input ), m_result( Result ), m_structure( Input.structure_angle ),
          m_brackets( Input.pole.empty() || Input.beam ? nullptr : Device.brackets_for( Input.pole ) ),
          m_pivotx( m_brackets != nullptr ? m_brackets->hole_out : 0.0 ) {}

    void solve() {
        m_result.fixed = true;
        // wysokości: przewody - podana albo ostatniego podwieszenia; lina - ostatniego podwieszenia albo 1,70 wyżej
        double contactheight { 5.60 };
        if( m_input.height > 0.0 ) { contactheight = m_input.height; }
        else if( m_input.aimed ) { contactheight = m_input.contact_target[ 2 ]; }
        double messengerheight { contactheight + 1.70 };
        if( m_input.rope_height > 0.0 ) { messengerheight = m_input.rope_height; }
        else if( m_input.aimed ) { messengerheight = m_input.messenger_target[ 2 ] + ( m_input.height > 0.0 ? m_input.height - m_input.contact_target[ 2 ] : 0.0 ); }
        contactheight += m_input.shift;
        messengerheight += m_input.shift;
        m_result.rope_height = messengerheight;
        m_result.height = contactheight;
        if( m_input.beam ) { place_beam_clamp(); }
        std::vector<vec> ropes;
        std::vector<vec> contacts;
        auto messengerclamp { m_device.messenger_clamp };
        if( false == m_type.messenger_clamp.empty() ) { messengerclamp.name = m_type.messenger_clamp; }
        messengerclamp.length = messenger_clamp_length( m_device, m_type );
        // kotwienie samych przewodów (only contact, 0404): bez łańcucha liny; dwie liny za messenger_equalizer w jego rozstawie
        if( m_device.only != "contact" ) {
            wires( { "messenger", messengerheight, m_input.messenger_target.data(), m_device.messenger, m_device.messenger_equalizer, m_input.messengers, m_device.messenger_spread,
                m_device.messenger_each, messengerclamp, true }, ropes );
        }
        auto const &clamp { m_input.old_fittings && false == m_device.contact_clamp_old.name.empty() ? m_device.contact_clamp_old : m_device.contact_clamp };
        // kotwienie środkowe: tylko lina kotwienia (only messenger)
        if( m_device.only != "messenger" ) {
            wires( { "contact", contactheight, m_input.contact_target.data(), m_device.contact, m_device.equalizer, m_input.contacts, m_device.equalizer_spread, m_device.contact_each, clamp, false }, contacts );
        }
        // lina nośna przęsła to górna (dolna o odstęp lin niżej, jak w typie sieci)
        if( false == ropes.empty() ) { copy_point( ropes.back(), m_result.messenger_end.data() ); }
        if( ropes.size() >= 2 ) { copy_point( ropes.front(), m_result.messenger2_end.data() ); }
        for( auto const &end : contacts ) { m_result.contact_ends.push_back( { end.x, end.y, end.z } ); }
        // obrys dla edytora: od czoła do końca przegubu, na wysokości przewodów
        m_result.b = m_pivotx + ( m_device.mount.empty() ? 0.0 : m_device.mount.front().length );
        m_result.s = contactheight;
    }

private:
    // jedna grupa drutów: lina nośna (liny) albo przewody jezdne
    struct wire_group {
        std::string role;
        double height;
        double const *target;
        std::vector<tensioner_link> const &links;
        tensioner_link const &equalizer;
        int count;
        double spread;
        std::vector<tensioner_link> const &each;
        tensioner_link const &clamp;
        bool vertical;                  // druty jeden nad drugim
    };

    // pod dźwigarem (0463): uchwyt w zerze, oba łańcuchy z jego ucha na szaklach
    void place_beam_clamp() {
        auto clamp { placed( "bracket_beam", m_device.beam_clamp, vec { 0.0, 0.0, 0.0 } ) };
        set_rotation( clamp, vec { 0.0, -1.0, 0.0 }, vec { 1.0, 0.0, 0.0 }, vec { 0.0, 0.0, 1.0 } );
        m_result.parts.push_back( clamp );
        m_beameye = m_out * ( m_input.beam_reach > 0.0 ? m_input.beam_reach : m_device.beam_reach );
    }
    vec aimed( vec const &From, double const *Target ) {
        if( false == m_input.aimed ) { return m_out; }
        vec const to { Target[ 0 ] - From.x, Target[ 1 ] - From.y, Target[ 2 ] - From.z };
        if( to.x < 1.0 ) {
            if( false == m_warned ) { m_result.warnings.emplace_back( "the last suspension is behind or too close to the anchor, the wires are pulled level" ); m_warned = true; }
            return m_out;
        }
        return unit( to );
    }
    // para uchwytów wokół przegubu na wysokości Height (górny wprost, dolny odwrócony), z tyłem po drugiej stronie konstrukcji
    void pair( std::string const &Role, double const Height ) {
        if( m_brackets == nullptr ) { return; }
        auto const from { m_result.parts.size() };
        for( auto const upside : { false, true } ) {
            vec const at { 0.0, 0.0, upside ? Height - m_device.pivot_bottom - m_brackets->hole_drop : Height + m_device.pivot_top + m_brackets->hole_drop };
            auto const name { Role + ( upside ? "_bottom" : "_top" ) };
            place_front( name, m_brackets->top_front, at, upside, m_result );
            place_back( name + ".back", m_brackets->top_back, at, upside, *m_brackets, m_input, m_result );
        }
        m_structure.turn( m_result, from );
    }
    // łańcuch od przegubu do drutów: przegub obraca się za drutami, za wyrównywaczem każdy drut osobno
    void wires( wire_group const &Group, std::vector<vec> &Ends ) {
        pair( "bracket_" + Group.role, Group.height );
        auto const start { m_input.beam ? m_beameye : m_structure.at( vec { m_pivotx, 0.0, Group.height } ) };
        m_result.hinges.push_back( tensioner_hinge { Group.role, { start.x, start.y, start.z } } );
        auto const way { aimed( start, Group.target ) };
        std::vector<tensioner_link> chain;
        if( m_input.beam ) { chain.push_back( m_device.beam_shackle ); }
        else if( false == m_device.mount.empty() ) { chain.push_back( m_device.mount.front() ); }
        chain.insert( chain.end(), Group.links.begin(), Group.links.end() );
        auto const end { place_chain( chain, Group.role, start, way, m_result ) };
        auto const starts { equalized( Group, end, way ) };
        for( std::size_t k = 0; k < starts.size(); ++k ) {
            auto const tag { std::format( "{}_each.{}", Group.role, k + 1 ) };
            // dwie liny nośne: górna celuje w linę przęsła, dolna o odstęp lin niżej
            auto own { way };
            if( Group.vertical && starts.size() == 2 && m_input.aimed ) {
                std::array<double, 3> const lower { Group.target[ 0 ], Group.target[ 1 ], Group.target[ 2 ] - ( k == 0 ? m_input.messenger_stack : 0.0 ) };
                own = aimed( starts[ k ], lower.data() );
            }
            auto at { place_chain( Group.each, tag, starts[ k ], own, m_result ) };
            if( false == Group.clamp.name.empty() ) {
                m_result.parts.push_back( placed_along( std::format( "{}_clamp.{}", Group.role, k + 1 ), Group.clamp.name, at, own ) );
                at = at + own * Group.clamp.length;
            }
            Ends.push_back( at );
        }
    }
    // początki drutów za wyrównywaczem (jednego drutu - koniec łańcucha)
    std::vector<vec> equalized( wire_group const &Group, vec const &End, vec const &way ) {
        if( Group.count < 2 || Group.equalizer.name.empty() ) { return { End }; }
        // przewody obok siebie, liny jedna nad drugą (wyrównywacz obrócony o 90 stopni wokół łańcucha)
        vec const up { -way.x * way.z, -way.y * way.z, way.x * way.x + way.y * way.y };
        auto const across { Group.vertical ? unit( up ) : unit( vec { -way.y, way.x, 0.0 } ) };
        auto placement { placed_along( Group.role + "_equalizer", Group.equalizer.name, End, way ) };
        if( Group.vertical ) { set_rotation( placement, way * -1.0, across, cross( way * -1.0, across ) ); }
        m_result.parts.push_back( placement );
        auto const end { End + way * Group.equalizer.length };
        std::vector<vec> starts;
        for( int k = 0; k < Group.count; ++k ) { starts.push_back( end + across * ( ( k - 0.5 * ( Group.count - 1 ) ) * Group.spread ) ); }
        return starts;
    }

    tensioner_device const &m_device;
    tensioner_type const &m_type;
    tensioner_input const &m_input;
    tensioner_result &m_result;
    structure_frame const m_structure;
    tensioner_device::bracket_set const *const m_brackets;
    double const m_pivotx;
    vec const m_out { 1.0, 0.0, 0.0 };
    vec m_beameye { 0.0, 0.0, 0.0 };
    bool m_warned { false };
};

// kotwienie rozdzielone: urządzenie liny albo urządzenie przewodów (albo ich odmiana dla typu sieci: <nazwa>-<cokolwiek>)
tensioner_device const *split_device( tensioner_catalog const &Catalog, std::string const &Name, int const Type ) {
    if( auto const *exact { Catalog.device( Name ) }; exact != nullptr && exact->type( Type ) != nullptr ) { return exact; }
    for( auto const &other : Catalog.devices() ) {
        if( other.name.rfind( Name + "-", 0 ) == 0 && other.type( Type ) != nullptr ) { return &other; }
    }
    return nullptr;
}

// kotwienie rozdzielone: urządzenie liny i urządzenie przewodów policzone osobno, wynik razem
bool solve_split( tensioner_catalog const &Catalog, tensioner_device const &Device, tensioner_input const &Input, tensioner_result &Result ) {
    auto const *messengerdevice { split_device( Catalog, Device.split_messenger, Input.type ) };
    auto const *contactdevice { split_device( Catalog, Device.split_contact, Input.type ) };
    if( messengerdevice == nullptr || contactdevice == nullptr ) {
        Result.warnings.push_back( std::format( "device {} has no messenger / contact device for network type {}", Device.name, Input.type ) );
        return false;
    }
    tensioner_result rope;
    tensioner_result wires;
    auto contactinput { Input };
    contactinput.missing = 0;    // brakujące ciężary - ze stosu liny
    if( Input.height > 0.0 ) {
        // wysokość podana dla rolek liny; przewody o tyle niżej, co w tablicach
        auto const *upper { Catalog.table( messengerdevice->table ) };
        auto const *lower { Catalog.table( contactdevice->table ) };
        if( upper != nullptr && lower != nullptr ) { contactinput.height = Input.height - ( upper->height - lower->height ); }
    }
    if( false == solve_tensioner( Catalog, *messengerdevice, Input, rope ) ) { Result = rope; return false; }
    if( false == solve_tensioner( Catalog, *contactdevice, contactinput, wires ) ) { Result = wires; return false; }
    Result = rope;
    for( auto part : wires.parts ) { part.role = "contact_device." + part.role; Result.parts.push_back( part ); }
    Result.rope2 = wires.rope;
    for( auto hinge : wires.hinges ) { hinge.group = "contact_device." + hinge.group; Result.hinges.push_back( hinge ); }
    Result.contact_ends = wires.contact_ends;
    Result.contact_tension = wires.contact_tension;
    Result.tension = rope.tension + wires.tension;
    Result.nominal_tension = rope.nominal_tension + wires.nominal_tension;
    Result.weights = rope.weights + wires.weights;
    Result.grounded = rope.grounded || wires.grounded;
    for( auto const &warning : wires.warnings ) { warn_once( Result, warning ); }
    return true;
}

// urządzenie ciężarowe: rolki, dźwignia (albo dwie szeregowo), łańcuchy do drutów, lina i stos ciężarów z prowadnicą
class weight_anchor {
public:
    weight_anchor( tensioner_catalog const &Catalog, tensioner_device const &Device, tensioner_type const &Type, tensioner_input const &Input, tensioner_result &Result )
        : m_catalog( Catalog ), m_device( Device ), m_type( Type ), m_input( Input ), m_result( Result ),
          m_only( false == Device.only.empty() ), m_onlymessenger( Device.only == "messenger" ),
          m_cascade( false == m_only && false == Type.second_axis_hole.empty() ), m_series( false == Device.small_pulley.empty() ),
          m_structure( Input.structure_angle ) {}

    bool solve() {
        if( false == find_parts() || false == find_second_lever() ) { return false; }
        m_result.cascade = m_cascade;
        read_table();
        if( false == stack_weights() ) { return false; }
        share_tension();
        if( m_mass > 0.0 && m_result.tension < m_result.nominal_tension && ( m_input.messenger_stiffness > 0.0 || m_input.contact_stiffness > 0.0 ) ) { shorten(); }
        rest_weights();
        m_result.b = m_b;
        m_result.s = m_s;
        m_result.height = m_height;
        place_mount();
        // rolki szeregowe: b to oś dużej ruchomej (skrajnej), uchwyt dźwigni zaczyna się na małej ruchomej
        m_smallpulley = m_series ? m_catalog.pulley( m_device.small_pulley ) : nullptr;
        if( m_series && m_smallpulley == nullptr ) { return fail( "no pulley " + m_device.small_pulley ); }
        if( m_input.slack ) { hang_straight(); }
        place_axles();
        if( m_series ) { place_series_pulleys(); }
        else { place_parallel_pulleys(); }
        aim_levers();
        place_holder();
        place_safety();
        place_levers();
        place_messengers();
        if( false == m_only || false == m_onlymessenger ) { place_contacts(); }
        lay_rope();
        choose_guide();
        auto const stackfrom { m_result.parts.size() };
        place_stack();
        if( m_onbrackets ) { place_guide(); }
        if( m_oldguide ) { place_old_guide(); }
        if( m_instructure ) { m_structure.turn( m_result, stackfrom ); }
        return true;
    }

private:
    using hole = std::pair<double, double>;

    bool fail( std::string const &Text ) {
        m_result.warnings.push_back( Text );
        return false;
    }
    static hole const *hole_of( tensioner_lever const &Lever, std::string const &Name ) {
        auto const found { Lever.holes.find( Name ) };
        return found == Lever.holes.end() ? nullptr : &found->second;
    }
    // tablica, rolka i dźwignia z otworami
    bool find_parts() {
        m_table = m_catalog.table( m_device.table );
        if( m_table == nullptr ) { return fail( "no table " + m_device.table ); }
        m_pulley = m_catalog.pulley( m_device.pulley );
        if( m_pulley == nullptr ) { return fail( "no pulley " + m_device.pulley ); }
        // urządzenie tylko liny albo tylko przewodów (kotwienie rozdzielone): bez dźwigni, wszystkie "otwory" w osi na końcu uchwytu
        if( m_only ) {
            static hole const nowhere { 0.0, 0.0 };
            m_messengerhole = &nowhere;
            m_contacthole = &nowhere;
            m_axishole = &nowhere;
            return true;
        }
        m_lever = m_catalog.lever( m_device.lever );
        if( m_lever == nullptr ) { return fail( "no lever " + m_device.lever ); }
        m_messengerhole = hole_of( *m_lever, m_type.messenger_hole );
        m_contacthole = hole_of( *m_lever, m_type.contact_hole );
        m_axishole = hole_of( *m_lever, m_type.axis_hole );
        if( m_messengerhole == nullptr || m_contacthole == nullptr || m_axishole == nullptr ) {
            return fail( "lever " + m_lever->name + " has no hole " + m_type.messenger_hole + "/" + m_type.contact_hole + "/" + m_type.axis_hole );
        }
        return true;
    }
    // druga dźwignia (dźwignie szeregowo): lever2 urządzenia albo ta sama część co pierwsza
    bool find_second_lever() {
        if( false == m_cascade ) { return true; }
        m_secondlever = m_catalog.lever( m_device.lever2.empty() ? m_device.lever : m_device.lever2 );
        if( m_secondlever == nullptr ) { return fail( "no lever " + m_device.lever2 ); }
        m_secondmessenger = hole_of( *m_secondlever, m_type.second_messenger_hole );
        m_secondcontact = hole_of( *m_secondlever, m_type.second_contact_hole );
        m_secondaxis = hole_of( *m_secondlever, m_type.second_axis_hole );
        if( m_secondmessenger == nullptr || m_secondcontact == nullptr || m_secondaxis == nullptr ) {
            return fail( "lever " + m_secondlever->name + " has no hole " + m_type.second_messenger_hole + "/" + m_type.second_contact_hole + "/" + m_type.second_axis_hole );
        }
        if( m_device.cascade.empty() || m_device.messenger2.empty() ) { return fail( "device " + m_device.name + " has no cascade/messenger2 chain for the second lever" ); }
        return true;
    }
    // położenie z tablicy, trwałe wydłużenie sieci przesuwa rolkę do konstrukcji (ciężary 4 razy więcej)
    void read_table() {
        m_rodname = m_type.rod.empty() ? m_device.rod : m_type.rod;
        auto const found { m_catalog.part_lengths().find( m_rodname ) };
        m_rodlength = found != m_catalog.part_lengths().end() ? found->second : m_table->rod;
        if( false == m_table->lookup( m_input.temperature, m_input.distance, m_b, m_s ) ) {
            m_result.warnings.push_back( "temperature or distance outside table " + m_table->name + ", taken from its edge" );
        }
        m_b -= m_input.elongation;
        m_s -= 4.0 * m_input.elongation;
        // pręt innej długości niż w tablicy: spód ciężarów niżej o różnicę (uwaga 3 na karcie 0011-1), góra pręta na tej samej linie
        m_s -= m_rodlength - m_table->rod;
        // urządzenie wyżej albo niżej na konstrukcji niż w tablicy: lina ta sama, ciężary przesunięte o tyle samo
        m_height = ( m_input.height > 0.0 ? m_input.height : m_table->height ) + m_input.shift;
        m_s += m_height - m_table->height;
    }
    // stos ciężarów od dołu, brakujące z góry
    bool stack_weights() {
        for( auto const &[ name, count ] : m_type.stack ) {
            auto const *weight { m_catalog.weight( name ) };
            if( weight == nullptr ) { return fail( "no weight " + name ); }
            for( int k = 0; k < count; ++k ) { m_stack.push_back( weight ); }
        }
        double fullmass { 0.0 };
        for( auto const *weight : m_stack ) { fullmass += weight->mass; }
        for( int k = 0; k < m_input.missing && false == m_stack.empty(); ++k ) { m_stack.pop_back(); }
        for( auto const *weight : m_stack ) { m_mass += weight->mass; m_stackheight += weight->height; }
        m_result.weights = static_cast<int>( m_stack.size() );
        m_result.stack_height = m_stackheight;
        m_result.tension = 4.0 * m_mass * m_input.gravity;
        m_result.nominal_tension = 4.0 * fullmass * m_input.gravity;
        return true;
    }
    // podział naciągu dźwignią: momenty względem osi; część naciągu na otworze liny
    static double share( hole const &Messenger, hole const &Contact, hole const &Axis ) {
        auto const arm_m { std::abs( Messenger.first - Axis.first ) };
        auto const arm_c { std::abs( Contact.first - Axis.first ) };
        return arm_m + arm_c > 1e-9 ? arm_c / ( arm_m + arm_c ) : 0.5;
    }
    void share_tension() {
        if( m_only ) { m_messengershare = m_onlymessenger ? 1.0 : 0.0; }
        else { m_messengershare = share( *m_messengerhole, *m_contacthole, *m_axishole ); }
        m_secondshare = m_cascade ? share( *m_secondmessenger, *m_secondcontact, *m_secondaxis ) : 0.0;
        // części naciągu całej sieci: pierwsza lina, druga lina (szeregowo), przewody. Przesunięcia końców drutów przenoszą się na oś
        // pierwszej dźwigni z tymi samymi wagami (dźwignia sztywna: oś = część·przesunięcie liny + reszta·przesunięcie drugiej strony)
        m_first = m_messengershare;
        m_second = m_cascade ? ( 1.0 - m_messengershare ) * m_secondshare : 0.0;
        m_wires = 1.0 - m_first - m_second;
        m_ropeshare = m_first + m_second;
    }

    // mniejszy naciąg niż w tablicy: sieć krótsza o wydłużenie sprężyste od różnicy naciągów i o nadmiar długości zwisu.
    // Wieszaki trzymają przewody pod liną, więc dodatkowy zwis jest wspólny i niesie go naciąg liny i przewodów razem:
    // lina zwisa f0·(Hm0 + Hc)/(Hm + Hc), przewody (prosto przy pełnym naciągu) f0·(Hm0 − Hm)/(Hm + Hc), gdzie
    // f0 = w·a²/(8·Hm0); nadmiar długości zwisu w przęśle 8·f²/(3·a), przęseł distance/a. Dwie liny szeregowo: każda ma połowę
    // sztywności i swoją część naciągu
    void shorten() {
        auto const length { std::max( 0.0, m_input.distance ) };
        auto const drop { m_result.nominal_tension - m_result.tension };
        auto const messenger0 { m_result.nominal_tension * m_ropeshare };
        auto const messenger { m_result.tension * m_ropeshare };
        auto const contact { m_result.tension * m_wires };
        double sagmessengershift { 0.0 };
        double sagcontactshift { 0.0 };
        if( m_input.load > 0.0 && m_input.span > 0.0 && messenger0 > 0.0 && messenger + contact > 0.0 ) {
            auto const sag0 { m_input.load * m_input.span * m_input.span / ( 8.0 * messenger0 ) };
            auto const sagmessenger { sag0 * ( messenger0 + contact ) / ( messenger + contact ) };
            auto const sagcontact { sag0 * ( messenger0 - messenger ) / ( messenger + contact ) };
            auto const spans { length / m_input.span };
            sagmessengershift = spans * 8.0 / ( 3.0 * m_input.span ) * ( sagmessenger * sagmessenger - sag0 * sag0 );
            sagcontactshift = spans * 8.0 / ( 3.0 * m_input.span ) * sagcontact * sagcontact;
        }
        // przesunięcie końca jednej grupy drutów o części Part naciągu i sztywności Stiffness
        auto const shift = [ & ]( double const Part, double const Stiffness, double const Sag ) {
            return Part * ( ( Stiffness > 0.0 ? Part * drop * length / Stiffness : 0.0 ) + Sag );
        };
        if( m_cascade ) {
            m_result.shortening = shift( m_first, 0.5 * m_input.messenger_stiffness, sagmessengershift ) + shift( m_second, 0.5 * m_input.messenger_stiffness, sagmessengershift );
        }
        else {
            m_result.shortening = shift( m_first, m_input.messenger_stiffness, sagmessengershift );
        }
        m_result.shortening += shift( m_wires, m_input.contact_stiffness, sagcontactshift );
        m_b += m_result.shortening;
        m_s += 4.0 * m_result.shortening;
    }

    // ciężary nie zejdą niżej niż grunt, a z prowadnicą rurową na uchwytach - niż pierścień na dolnym końcu prowadnicy (Jan 2026-11-25:
    // stos opiera się o najniższe położenie na prowadnicy, nie o ziemię): lina nie puści rolki bliżej konstrukcji, sieć traci naciąg
    void rest_weights() {
        auto const onguide { false == m_input.old_guide && false == m_input.pole.empty() && m_device.brackets_for( m_input.pole ) != nullptr
                             && false == m_device.guide.empty() && false == m_device.ring.empty() };
        auto const ringoffset { m_device.ring_at < 0.0 ? m_stackheight : std::min( m_device.ring_at, m_stackheight ) };
        auto const lowest { onguide ? std::max( m_input.ground, m_device.guide_bottom - ringoffset ) : m_input.ground };
        m_result.lowest = lowest;
        if( m_s < lowest ) {
            m_b += ( lowest - m_s ) / 4.0;
            m_s = lowest;
            m_result.grounded = true;
            m_result.tension = 0.0;
            if( onguide && lowest > m_input.ground ) { m_result.warnings.emplace_back( "the weights rest on the bottom of the guide: the network has no tension from the device" ); }
            else { m_result.warnings.emplace_back( "the weights rest on the ground: the network has no tension from the device" ); }
        }
    }

    // rolka stała na uchwytach od czoła konstrukcji, rolka ruchoma w b
    // uchwyty do konstrukcji: 4450 zaczyna się w otworach uchwytów, hole_out przed czołem
    void place_mount() {
        m_brackets = m_input.pole.empty() ? nullptr : m_device.brackets_for( m_input.pole );
        auto const pivotx { m_brackets != nullptr ? m_brackets->hole_out : 0.0 };
        auto const bracketsfrom { m_result.parts.size() };
        if( m_brackets != nullptr ) {
            // dwa uchwyty wokół 4450: górny za mount_top, dolny odwrócony za mount_bottom
            vec const top { 0.0, 0.0, m_height - m_device.mount_rise + m_device.pivot_top + m_brackets->hole_drop };
            vec const bottom { 0.0, 0.0, m_height - m_device.mount_rise - m_device.pivot_bottom - m_brackets->hole_drop };
            front( "bracket_top", m_brackets->top_front, top, false );
            back( "bracket_top.back", m_brackets->top_back, top, false );
            front( "bracket_bottom", m_brackets->top_front, bottom, true );
            back( "bracket_bottom.back", m_brackets->top_back, bottom, true );
        }
        m_structure.turn( m_result, bracketsfrom );
        // przegub 4450 w otworach uchwytów (przy konstrukcji), dalej urządzenie w stronę drutów
        // uchwyt z otworem rolki nad zerem (5040) zaczyna się niżej, rolka zostaje na wysokości z tablicy
        auto const pivot { m_structure.at( vec { pivotx, 0.0, m_height - m_device.mount_rise } ) };
        m_result.hinges.push_back( tensioner_hinge { "*", { pivot.x, pivot.y, pivot.z } } );
        m_fixedaxle = place_chain( m_device.mount, "mount", pivot, m_out, m_result ) + vec { 0.0, 0.0, m_device.mount_rise };
    }
    void front( std::string const &Role, std::string const &Part, vec const &At, bool const Upside ) { place_front( Role, Part, At, Upside, m_result ); }
    void back( std::string const &Role, std::string const &Part, vec const &At, bool const Upside ) {
        if( m_brackets != nullptr ) { place_back( Role, Part, At, Upside, *m_brackets, m_input, m_result ); }
    }
    // bez naciągu drutów: ramiona zabezpieczenia wyprostowane (prawie - wzór niżej liczy je pod kątem, przy pełnej długości kąt 0)
    void hang_straight() {
        auto constexpr kStraight { 0.9999 };
        if( m_series && false == m_device.series_arm_fixed.empty() ) {
            m_b = m_fixedaxle.x + m_device.small_spacing + m_device.series_bar_length + 2.0 * m_device.series_arm * kStraight + m_device.small_spacing;
        }
        else if( false == m_series && false == m_device.safety_fixed.empty() ) {
            m_b = m_fixedaxle.x + 2.0 * m_device.safety_arm * kStraight;
        }
        m_result.b = m_b;
    }
    void place_axles() {
        m_movingaxle = vec { m_series ? m_b - m_device.small_spacing : m_b, 0.0, m_height };
        m_movingbig = vec { m_b, 0.0, m_height };
        m_fixedsmall = m_fixedaxle + m_out * m_device.small_spacing;
        m_radius = 0.5 * m_pulley->diameter + 0.5 * m_device.rope_diameter;
        m_smallradius = m_series ? 0.5 * m_smallpulley->diameter + 0.5 * m_device.rope_diameter : m_radius;
        if( m_series ? m_movingaxle.x - m_fixedsmall.x < 2.0 * m_smallradius : m_movingaxle.x - m_fixedaxle.x < 2.0 * m_radius ) {
            m_result.warnings.emplace_back( "the pulleys overlap: the network pulled the moving one to the structure" );
        }
    }
    // rolka albo krążek obrócony wokół osi o Angle
    void spun( std::string const &Role, std::string const &Part, vec const &Axle, double const Angle ) {
        auto placement { placed( Role, Part, Axle ) };
        auto const c { std::cos( Angle ) };
        auto const s { std::sin( Angle ) };
        set_rotation( placement, vec { c, 0.0, -s }, vec { 0.0, 1.0, 0.0 }, vec { s, 0.0, c } );
        m_result.parts.push_back( placement );
    }
    // przesunięcie rolki ruchomej od położenia przy +10 °C
    double moving_travel() const {
        double b0 { m_b };
        double s0 { 0.0 };
        m_table->lookup( 10.0, m_input.distance, b0, s0 );
        return m_b - b0;
    }
    void place_series_pulleys() {
        auto const travel { moving_travel() };
        // lina przechodzi: mała ruchoma d, mała stała 2d, duża ruchoma 3d, duża stała 4d
        m_result.turn_moving_a = travel / m_smallradius;
        m_result.turn_fixed_a = 2.0 * travel / m_smallradius;
        m_result.turn_moving_b = 3.0 * travel / m_radius;
        m_result.turn_fixed_b = 4.0 * travel / m_radius;
        spun( "pulley_fixed", m_pulley->name, m_fixedaxle, m_result.turn_fixed_b );
        spun( "pulley_fixed_small", m_smallpulley->name, m_fixedsmall, m_result.turn_fixed_a );
        spun( "pulley_moving", m_smallpulley->name, m_movingaxle, m_result.turn_moving_a );
        spun( "pulley_moving_big", m_pulley->name, m_movingbig, m_result.turn_moving_b );
        // uchwyt stały: od osi dużej rolki; "~uchwyt" - odwrócony (użytkownik 2026-12-13, 4440 w 0471: zero modelu w zaczepie liny,
        // hole_2 w osi dużej rolki, hole_1 przy małej)
        if( false == m_device.fixed_holder.empty() ) {
            auto const reversed { m_device.fixed_holder.front() == '~' };
            auto const name { reversed ? m_device.fixed_holder.substr( 1 ) : m_device.fixed_holder };
            m_result.parts.push_back( reversed ? placed_along( "holder_fixed", name, m_fixedaxle + m_out * m_device.dead_end, m_out * -1.0 )
                                             : placed_along( "holder_fixed", name, m_fixedaxle, m_out ) );
        }
    }
    // krążki obracają się o linę przewiniętą od położenia przy +10 °C (bez wydłużenia). Przy przesunięciu rolki ruchomej
    // o d lina przechodzi kolejno: ruchoma A d, stała A 2d, ruchoma B 3d, stała B 4d (tyle jadą ciężary); wszystkie
    // krążki obracają się w tę samą stronę: przy rolce oddalającej się od konstrukcji lina cofa się w stronę zaczepu,
    // co w płaszczyźnie X-Z jest obrotem wokół +Y (Z w stronę X)
    void place_parallel_pulleys() {
        auto const travel { moving_travel() };
        auto const turn = [ & ]( double const Times ) { return Times * travel / m_radius; };
        auto const twin { m_pulley->grooves >= 2 && false == m_pulley->sheave.empty() };
        m_result.turn_moving_a = turn( 1.0 );
        m_result.turn_fixed_a = turn( 2.0 );
        m_result.turn_moving_b = turn( m_pulley->grooves >= 2 ? 3.0 : 1.0 );
        m_result.turn_fixed_b = turn( m_pulley->grooves >= 2 ? 4.0 : 2.0 );
        spun( "pulley_fixed", m_pulley->name, m_fixedaxle, m_result.turn_fixed_a );
        spun( "pulley_moving", m_pulley->name, m_movingaxle, m_result.turn_moving_a );
        if( twin ) {
            spun( "sheave_fixed", m_pulley->sheave, m_fixedaxle, m_result.turn_fixed_b );
            spun( "sheave_moving", m_pulley->sheave, m_movingaxle, m_result.turn_moving_b );
        }
    }

    // kierunek łańcucha do ostatniego podwieszenia albo poziomo; Short: cel za blisko albo za konstrukcją
    vec aim( vec const &From, double const *Target, bool &Short ) const {
        Short = false;
        if( false == m_input.aimed ) { return m_out; }
        vec const to { Target[ 0 ] - From.x, Target[ 1 ] - From.y, Target[ 2 ] - From.z };
        if( to.x < 1.0 ) { Short = true; return m_out; }
        return unit( to );
    }
    // to samo dla stawianego łańcucha, z jedną uwagą o złym celu
    vec aimed( vec const &From, double const *Target ) {
        bool tooshort;
        auto const way { aim( From, Target, tooshort ) };
        if( tooshort && false == m_warned ) {
            m_result.warnings.emplace_back( "the last suspension is behind or too close to the anchor, the wires are pulled level" );
            m_warned = true;
        }
        return way;
    }
    void lever_frame() {
        m_axispoint = m_movingaxle + m_pull * m_holderlength;
        m_across = m_pull;
        m_upward = vec { -m_pull.z, 0.0, m_pull.x };
    }
    vec holepoint( hole const &Hole ) const {
        // odwrócona dźwignia obraca się o 180 stopni wokół osi uchwytu (across): otwory zamieniają się góra-dół, a odsunięcie
        // otworów w stronę drutów zostaje w stronę drutów
        return m_axispoint + m_across * ( Hole.second - m_axishole->second ) + m_upward * ( m_sign * ( Hole.first - m_axishole->first ) );
    }
    vec secondhole( hole const &Hole ) const {
        vec const up { -m_secondpull.z, 0.0, m_secondpull.x };
        return m_secondaxispoint + m_secondpull * ( Hole.second - m_secondaxis->second ) + up * ( m_secondsign * ( Hole.first - m_secondaxis->first ) );
    }
    void second_frame() { if( m_cascade ) { m_secondaxispoint = holepoint( *m_contacthole ) + m_secondpull * m_cascadelength; } }
    // wypadkowa w płaszczyźnie X-Z; dźwignia nie przechyla się dalej niż do 45 stopni (dziwny cel - zostaje bliżej pionu)
    static bool flat_pull( vec const &Resultant, vec &Pull ) {
        vec const flat { Resultant.x, 0.0, Resultant.z };
        if( length( flat ) < 1e-9 || flat.x < std::abs( flat.z ) ) { return false; }
        Pull = unit( flat );
        return true;
    }
    // dźwignia: otwór osi na końcu uchwytu od rolki ruchomej; przy otworze liny niżej niż otwór przewodów odwrócona.
    // Dźwignia na sworzniu staje prostopadle do wypadkowej sił z obu łańcuchów, a uchwyt 4440 idzie wzdłuż tej
    // wypadkowej (pochylenie tylko w płaszczyźnie X-Z urządzenia; łańcuchy celują dalej w 3D). Otwory zależą od
    // pochylenia, a pochylenie od kierunków z otworów, więc kilka przybliżeń (cel daleko - zbiega się od razu)
    void aim_levers() {
        auto const flipped { m_messengerhole->first < m_contacthole->first };
        m_sign = flipped ? -1.0 : 1.0;
        m_result.messenger_tensions[ 0 ] = m_result.tension * m_first;
        m_result.messenger_tensions[ 1 ] = m_result.tension * m_second;
        m_result.messenger_tension = m_result.tension * m_ropeshare;
        m_result.contact_tension = m_result.tension - m_result.messenger_tension;
        for( auto const &link : m_device.holder ) { m_holderlength += link.length; }
        lever_frame();
        // druga dźwignia (szeregowo): oś na końcu łańcucha "cascade" z otworu przewodów pierwszej, wzdłuż wypadkowej drugiej
        m_secondsign = m_cascade && m_secondmessenger->first < m_secondcontact->first ? -1.0 : 1.0;
        for( auto const &link : m_device.cascade ) { m_cascadelength += link.length; }
        second_frame();
        if( m_input.aimed ) {
            for( int pass = 0; pass < 6; ++pass ) {
                auto const previous { m_pull };
                if( false == pull_levers() || ( length( m_pull - previous ) < 1e-6 && pass > 0 ) ) { break; }
            }
        }
        if( m_input.messenger_only ) { tilt_lever(); }
        m_result.lever_tilt = std::atan2( -m_pull.z, m_pull.x );
    }
    // jedno przybliżenie pochylenia dźwigni; false, gdy wypadkowa go nie daje
    bool pull_levers() {
        bool shortm;
        bool shortc;
        auto const wm { aim( holepoint( *m_messengerhole ), m_input.messenger_target.data(), shortm ) };
        vec wc;
        if( m_cascade ) {
            // druga dźwignia ciągnie pierwszą wzdłuż swojej wypadkowej
            auto const wm2 { aim( secondhole( *m_secondmessenger ), m_input.messenger_target.data(), shortm ) };
            auto const wc2 { aim( secondhole( *m_secondcontact ), m_input.contact_target.data(), shortc ) };
            flat_pull( wm2 * m_secondshare + wc2 * ( 1.0 - m_secondshare ), m_secondpull );
            wc = m_secondpull;
        }
        else { wc = aim( holepoint( *m_contacthole ), m_input.contact_target.data(), shortc ); }
        if( false == flat_pull( wm * m_messengershare + wc * ( 1.0 - m_messengershare ), m_pull ) ) { return false; }
        lever_frame();
        second_frame();
        return true;
    }
    // bez przewodów jezdnych nic nie ciągnie dolnego otworu: dźwignia obraca się wokół osi uchwytu, otwór liny w stronę drutów
    void tilt_lever() {
        auto const m { m_sign * ( m_messengerhole->first - m_axishole->first ) };
        auto const turn { m >= 0.0 ? 1.0 : -1.0 };
        auto const c { std::cos( std::numbers::pi / 4.0 ) };
        auto const s { std::sin( std::numbers::pi / 4.0 ) };
        auto const up { m_upward * c + m_across * ( s * turn ) };
        auto const side { m_across * c - m_upward * ( s * turn ) };
        m_upward = up;
        m_across = side;
    }
    void place_holder() {
        auto const from { m_result.parts.size() };
        place_chain( m_device.holder, "holder", m_movingaxle, m_pull, m_result );
        // rolki szeregowe: uchwyt 4440-5 odwrócony tyłem na przód względem uchwytu rolki stałej (Jan 2026-10-25) - obrót o 180
        // stopni wokół jego długiej osi
        if( m_series ) {
            for( auto k { from }; k < m_result.parts.size(); ++k ) {
                turn_half( m_result.parts[ k ] );
            }
        }
    }
    // ramiona 4600 w dół od osi rolek, obrócone - w górę
    double safety_side() const { return m_input.safety_up ? 1.0 : -1.0; }
    void place_safety() {
        if( m_series && false == m_device.series_arm_fixed.empty() ) { place_series_safety(); }
        if( false == m_series && false == m_device.safety_fixed.empty() ) { place_parallel_safety(); }
    }
    // zabezpieczenie rolek szeregowych: ramiona z osi małych rolek pochylone tak, żeby ich końce dzielił drążek
    void place_series_safety() {
        auto const offset { 0.5 * ( ( m_movingaxle.x - m_fixedsmall.x ) - m_device.series_bar_length ) };
        if( std::abs( offset ) < m_device.series_arm ) {
            auto const drop { std::sqrt( m_device.series_arm * m_device.series_arm - offset * offset ) };
            for( auto const side : { -1.0, 1.0 } ) {
                vec const aside { 0.0, side * m_device.safety_offset, 0.0 };
                auto const a { m_fixedsmall + aside };
                auto const b { m_movingaxle + aside };
                vec const lowa { a.x + offset, a.y, m_height + safety_side() * drop };
                vec const lowb { b.x - offset, b.y, m_height + safety_side() * drop };
                auto const role { std::string( side < 0.0 ? "safety_a" : "safety_b" ) };
                m_result.parts.push_back( placed_along( role + ".fixed", m_device.series_arm_fixed, a, lowa - a ) );
                m_result.parts.push_back( placed_along( role + ".moving", m_device.series_arm_moving, b, lowb - b ) );
                if( false == m_device.series_bar.empty() ) { m_result.parts.push_back( placed_along( role + ".bar", m_device.series_bar, lowa, lowb - lowa ) ); }
            }
        }
        else { m_result.warnings.emplace_back( "the pulleys are further apart than the safety arms reach" ); }
    }
    // zabezpieczenie: ramiona z osi obu rolek do wspólnej dolnej śruby, para po obu stronach rolek
    void place_parallel_safety() {
        auto const half { 0.5 * ( m_movingaxle.x - m_fixedaxle.x ) };
        if( half < m_device.safety_arm ) {
            auto const drop { std::sqrt( m_device.safety_arm * m_device.safety_arm - half * half ) };
            for( auto const side : { -1.0, 1.0 } ) {
                vec const offset { 0.0, side * m_device.safety_offset, 0.0 };
                vec const bolt { m_fixedaxle.x + half, offset.y, m_height + safety_side() * drop };
                auto const role { std::string( side < 0.0 ? "safety_a" : "safety_b" ) };
                m_result.parts.push_back( placed_along( role + ".fixed", m_device.safety_fixed, m_fixedaxle + offset, bolt - ( m_fixedaxle + offset ) ) );
                m_result.parts.push_back( placed_along( role + ".moving", m_device.safety_moving, m_movingaxle + offset, bolt - ( m_movingaxle + offset ) ) );
            }
        }
        else { m_result.warnings.emplace_back( "the pulleys are further apart than the safety arms reach" ); }
    }

    // model dźwigni (Jan): zero w otworze osi II, otwory na drutach odsunięte w -X modelu, czyli w stronę drutów;
    // -X modelu idzie więc w stronę drutów (obrót o 180 stopni wokół pionu), odwrócona dodatkowo o 180 wokół Y;
    // przechylona razem z układem across/upward
    void place_levers() {
        if( false == m_only ) {
            auto placement { placed( "lever", m_lever->name, holepoint( { 0.0, 0.0 } ) ) };
            // odwrócona (otwór liny niżej niż otwór przewodów): obrót o 180 stopni wokół osi uchwytu, nie wokół pionu - -X modelu
            // dalej w stronę drutów (Jan 2026-10-31: w YpC120-2C, YpC95-2C, YwsC120-2C była tyłem na przód)
            set_rotation( placement, m_across * -1.0, vec { 0.0, -m_sign, 0.0 }, m_upward * m_sign );
            m_result.parts.push_back( placement );
        }
        if( m_cascade ) {
            place_chain( m_device.cascade, "cascade", holepoint( *m_contacthole ), m_secondpull, m_result );
            auto placement { placed( "lever2", m_secondlever->name, secondhole( { 0.0, 0.0 } ) ) };
            set_rotation( placement, m_secondpull * -1.0, vec { 0.0, -m_secondsign, 0.0 }, vec { -m_secondpull.z, 0.0, m_secondpull.x } * m_secondsign );
            m_result.parts.push_back( placement );
        }
    }

    // uchwyt krańcowy liny nośnej: typu sieci albo urządzenia
    std::string const &messenger_clamp() const { return m_type.messenger_clamp.empty() ? m_device.messenger_clamp.name : m_type.messenger_clamp; }
    // łańcuchy do drutów: w stronę ostatniego podwieszenia (gdy podane), inaczej poziomo
    // lina nośna z otworu dźwigni do uchwytu krańcowego; Role: messenger albo messenger2
    void rope_chain( vec const &Start, std::vector<tensioner_link> const &Links, std::string const &Role, double *End, double const *Target ) {
        auto const way { aimed( Start, Target ) };
        auto end { place_chain( Links, Role, Start, way, m_result ) };
        if( auto const &clamp { messenger_clamp() }; false == clamp.empty() ) {
            m_result.parts.push_back( placed_along( Role + "_clamp", clamp, end, way ) );
            end = end + way * messenger_clamp_length( m_device, m_type );
        }
        copy_point( end, End );
    }
    void place_messengers() {
        // druga (dolna) lina nośna celuje o odstęp lin niżej niż pierwsza
        std::array<double, 3> const lowertarget { m_input.messenger_target[ 0 ], m_input.messenger_target[ 1 ], m_input.messenger_target[ 2 ] - m_input.messenger_stack };
        // izolatory rolkowe tylko w zwykłym złożeniu (szeregowo izolator jest w łańcuchu do drugiej dźwigni)
        if( m_only && m_onlymessenger && m_input.messengers >= 2 && false == m_device.messenger_equalizer.name.empty() ) { place_twin_messengers( lowertarget.data() ); }
        else if( false == m_only || m_onlymessenger ) {
            rope_chain( holepoint( *m_messengerhole ), m_input.old_messenger && false == m_cascade && false == m_device.messenger_old.empty() ? m_device.messenger_old : m_device.messenger, "messenger", m_result.messenger_end.data(), m_input.messenger_target.data() );
        }
        if( m_cascade ) { rope_chain( secondhole( *m_secondmessenger ), m_device.messenger2, "messenger2", m_result.messenger2_end.data(), lowertarget.data() ); }
    }
    // dwie liny z jednego urządzenia (sieć 32: dźwignia równoramienna 6403, 35: wyrównywacz 4410): jedna nad drugą
    void place_twin_messengers( double const *lowertarget ) {
        auto const start { holepoint( *m_messengerhole ) };
        auto const way { aimed( start, m_input.messenger_target.data() ) };
        auto end { place_chain( m_device.messenger, "messenger", start, way, m_result ) };
        vec const up { -way.x * way.z, -way.y * way.z, way.x * way.x + way.y * way.y };
        auto const across { unit( up ) };
        auto placement { placed_along( "messenger_equalizer", m_device.messenger_equalizer.name, end, way ) };
        if( false == m_device.messenger_equalizer_z ) { set_rotation( placement, way * -1.0, across, cross( way * -1.0, across ) ); }
        m_result.parts.push_back( placement );
        end = end + way * m_device.messenger_equalizer.length;
        auto const &clamp { messenger_clamp() };
        for( int k = 0; k < 2; ++k ) {
            auto const tag { std::format( "messenger_each.{}", k + 1 ) };
            // każda lina celuje w ostatnie podwieszenie osobno (rozstaw dźwigni 6403 zbiega się w przęśle)
            auto const from { end + across * ( ( k - 0.5 ) * m_device.messenger_spread ) };
            auto const own { aimed( from, k == 1 ? m_input.messenger_target.data() : lowertarget ) };
            auto at { place_chain( m_device.messenger_each, tag, from, own, m_result ) };
            if( false == clamp.empty() ) {
                m_result.parts.push_back( placed_along( std::format( "messenger_clamp.{}", k + 1 ), clamp, at, own ) );
                at = at + own * messenger_clamp_length( m_device, m_type );
            }
            copy_point( at, k == 1 ? m_result.messenger_end.data() : m_result.messenger2_end.data() );
        }
    }
    void place_contacts() {
        auto const contactfrom { m_result.parts.size() };
        auto const start { m_cascade ? secondhole( *m_secondcontact ) : holepoint( *m_contacthole ) };
        auto const way { aimed( start, m_input.contact_target.data() ) };
        auto const &links { m_input.old_contact && false == m_cascade && false == m_device.contact_old.empty() ? m_device.contact_old : m_device.contact };
        auto end { place_chain( links, "contact", start, way, m_result ) };
        auto const &clamp { m_input.old_fittings && false == m_device.contact_clamp_old.name.empty() ? m_device.contact_clamp_old : m_device.contact_clamp };
        for( std::size_t k = 0; auto at : equalized_contacts( end, way ) ) {
            ++k;
            if( false == clamp.name.empty() ) {
                m_result.parts.push_back( placed_along( std::format( "contact_clamp.{}", k ), clamp.name, at, way ) );
                at = at + way * clamp.length;
            }
            m_result.contact_ends.push_back( { at.x, at.y, at.z } );
        }
        // sama lina nośna (Jan 2026-12-06): bez izolatora, wyrównywacza i uchwytów przewodów jezdnych (końce zostają policzone)
        if( m_input.messenger_only ) { m_result.parts.erase( m_result.parts.begin() + static_cast<std::ptrdiff_t>( contactfrom ), m_result.parts.end() ); }
    }
    // początki przewodów za wyrównywaczem (jednego przewodu - koniec łańcucha)
    std::vector<vec> equalized_contacts( vec end, vec const &way ) {
        if( m_input.contacts < 2 || m_device.equalizer.name.empty() ) { return { end }; }
        std::vector<vec> ends;
        m_result.parts.push_back( placed_along( "equalizer", m_device.equalizer.name, end, way ) );
        end = end + way * m_device.equalizer.length;
        // rozstaw przewodów poziomo, w poprzek kierunku łańcucha
        auto const across { unit( vec { -way.y, way.x, 0.0 } ) };
        for( int k = 0; k < m_input.contacts; ++k ) {
            auto const offset { ( k - 0.5 * ( m_input.contacts - 1 ) ) * m_device.equalizer_spread };
            ends.push_back( end + across * offset );
        }
        return ends;
    }

    void rope_point( vec const &P ) { m_result.rope.push_back( { P.x, P.y, P.z } ); }
    void rope_arc( vec const &Center, double const Y, double const Radius, double const From, double const To ) {
        // kąt w płaszczyźnie X-Z od +X w stronę +Z; punkty co najwyżej co 5 stopni (gładka rura liny), bez pierwszego
        auto const steps { std::max( 1, static_cast<int>( std::ceil( std::abs( To - From ) / ( kPi / 36.0 ) - 1e-9 ) ) ) };
        for( int k = 1; k <= steps; ++k ) {
            auto const angle { From + ( To - From ) * k / steps };
            rope_point( vec { Center.x + Radius * std::cos( angle ), Y, Center.z + Radius * std::sin( angle ) } );
        }
    }
    // połowa odstępu rowków A i B krążka
    double groove() const { return m_pulley->grooves >= 2 ? 0.25 * m_pulley->width : 0.0; }
    // lina: koniec przy rolce stałej (dołem), żyły między rowkami A i B, wolny koniec z rolki stałej w dół
    void lay_rope() {
        if( m_series ) {
            // zaczep na uchwycie stałym, ukośnie pod małą ruchomą, wokół niej w górę, górą do małej stałej, wokół niej w dół,
            // dołem do dużej ruchomej, wokół niej w górę, górą do dużej stałej i z jej lewej strony w dół
            rope_point( vec { m_fixedaxle.x + m_device.dead_end, 0.0, m_height } );
            rope_point( vec { m_movingaxle.x, 0.0, m_height - m_smallradius } );
            rope_arc( m_movingaxle, 0.0, m_smallradius, -0.5 * kPi, 0.5 * kPi );
            rope_point( vec { m_fixedsmall.x, 0.0, m_height + m_smallradius } );
            rope_arc( m_fixedsmall, 0.0, m_smallradius, 0.5 * kPi, 1.5 * kPi );
            rope_point( vec { m_movingbig.x, 0.0, m_height - m_radius } );
            rope_arc( m_movingbig, 0.0, m_radius, -0.5 * kPi, 0.5 * kPi );
            rope_point( vec { m_fixedaxle.x, 0.0, m_height + m_radius } );
            rope_arc( m_fixedaxle, 0.0, m_radius, 0.5 * kPi, kPi );
            return;
        }
        double const ya { -groove() };
        double const yb { groove() };
        rope_point( vec { m_fixedaxle.x, 0.0, m_height - m_radius } );
        rope_point( vec { m_movingaxle.x, ya, m_height - m_radius } );
        rope_arc( m_movingaxle, ya, m_radius, -0.5 * kPi, 0.5 * kPi );
        rope_point( vec { m_fixedaxle.x, ya, m_height + m_radius } );
        rope_arc( m_fixedaxle, ya, m_radius, 0.5 * kPi, 1.5 * kPi );
        rope_point( vec { m_movingaxle.x, yb, m_height - m_radius } );
        rope_arc( m_movingaxle, yb, m_radius, -0.5 * kPi, 0.5 * kPi );
        rope_point( vec { m_fixedaxle.x, yb, m_height + m_radius } );
        rope_arc( m_fixedaxle, yb, m_radius, 0.5 * kPi, kPi );
    }

    // oś stosu: pod rolką stałą; z prowadnicą na uchwytach ustawia ją pierścień jeżdżący po osi prowadnicy (mount 5070 w hole_1
    // uchwytu, Jan 2026-10-24) - lina schodzi z rolki lekko ukośnie
    void choose_guide() {
        auto const turn { m_device.ring_turn * kPi / 180.0 };
        m_toward = vec { -std::cos( turn ), std::sin( turn ), 0.0 };
        // stara prowadnica 0454 (pierścienie 5060 na wspornikach 4550, pręty 5050): na życzenie, gdy urządzenie ma jej dane, a słup wsporniki
        m_ringbrackets = m_input.old_guide && false == m_device.old_ring.empty() && false == m_device.old_rings.empty() && false == m_input.pole.empty()
            ? m_device.ring_brackets_for( m_input.pole ) : nullptr;
        if( m_input.old_guide && m_ringbrackets == nullptr ) {
            if( m_device.old_ring.empty() ) { m_result.warnings.emplace_back( "the device has no old guide (0454); the tube guide is used" ); }
            else { m_result.warnings.emplace_back( "the structure has no brackets for the old guide (0454); the tube guide is used" ); }
        }
        m_oldguide = m_ringbrackets != nullptr && m_device.frame.empty();
        m_onbrackets = false == m_oldguide && m_brackets != nullptr && false == m_device.guide.empty() && false == m_device.ring.empty();
        m_onframe = m_onbrackets && false == m_device.frame.empty();
        // stos liczony w układzie konstrukcji (obrót na końcu): przy prowadnicy rurowej i przy starej
        m_instructure = m_onbrackets || m_oldguide;
        // na ramie 5090: prowadnica w otworze ramy, stos pod liną (Y 0) o ramię pierścienia od prowadnicy, przy konstrukcji albo dalej;
        // pierścień obrócony w stronę prowadnicy (Jan 2026-10-24)
        if( m_onframe ) {
            auto const offset { std::max( 0.0, m_device.ring_arm * m_device.ring_arm - m_device.frame_y * m_device.frame_y ) };
            vec const guide { m_brackets->hole_out + m_device.frame_length, m_device.frame_y, 0.0 };
            vec const stack { guide.x + m_device.frame_side * std::sqrt( offset ), 0.0, 0.0 };
            m_toward = unit( vec { guide.x - stack.x, guide.y - stack.y, 0.0 } );
        }
        place_column();
    }
    // oś stosu ciężarów.
    // z prowadnicą stos liczony w układzie konstrukcji (obrót na końcu), bez niej - pod rolką, w układzie urządzenia
    void place_column() {
        if( m_oldguide ) {
            // stara prowadnica: oś stosu w osi pierścieni, których mocowania siedzą w otworach wsporników (hole_out przed czołem)
            m_columnx = m_ringbrackets->hole_out - m_toward.x * m_device.old_ring_mount;
            m_columny = -m_toward.y * m_device.old_ring_mount;
        }
        else if( m_onbrackets ) {
            vec const guideaxis { m_onframe ? vec { m_brackets->hole_out + m_device.frame_length, m_device.frame_y, 0.0 } : vec { m_brackets->hole_out, 0.0, 0.0 } - m_toward * m_device.guide_mount };
            m_columnx = guideaxis.x - m_toward.x * m_device.ring_arm;
            m_columny = guideaxis.y - m_toward.y * m_device.ring_arm;
        }
        else {
            m_columnx = m_fixedaxle.x - m_radius;
            m_columny = groove();
        }
    }
    // pręt z ciężarami pod liną, łączniki między liną a prętem
    void place_stack() {
        double hangerlength { 0.0 };
        for( auto const &link : m_device.hanger ) { hangerlength += link.length; }
        vec const ropeend { m_columnx, m_columny, m_s + m_rodlength + hangerlength };
        if( ropeend.z > m_height - 0.05 ) { m_result.warnings.emplace_back( "the weights would hang above the pulley: rod or hangers too long for the table" ); }
        rope_point( m_instructure ? m_structure.at( ropeend ) : ropeend );
        place_chain( m_device.hanger, "hanger", ropeend, m_down, m_result );
        m_result.parts.push_back( placed( "rod", m_rodname, vec { m_columnx, m_columny, m_s } ) );
        auto z { m_s };
        int index { 0 };
        int turns { 0 }; // ciężary już leżące na pręcie (każdy kolejny obrócony o "turn" swojego rodzaju)
        for( auto const *weight : m_stack ) {
            ++index;
            auto const model { weight_model( *weight, index == static_cast<int>( m_stack.size() ) ) };
            auto placement { placed( std::format( "weight.{}", index ), model, vec { m_columnx, m_columny, z } ) };
            auto const angle { weight->turn * ( turns++ ) * kPi / 180.0 };
            set_rotation( placement, vec { std::cos( angle ), std::sin( angle ), 0.0 }, vec { -std::sin( angle ), std::cos( angle ), 0.0 }, vec { 0.0, 0.0, 1.0 } );
            m_result.parts.push_back( placement );
            z += weight->height;
        }
        if( z > m_s + m_rodlength ) { m_result.warnings.emplace_back( "the stack is higher than the rod" ); }
        m_ringz = m_device.ring_at < 0.0 ? z : m_s + std::min( m_device.ring_at, z - m_s );
    }
    // model ciężaru w jego kolorze (najwyższego - w osobnym, gdy podany)
    std::string weight_model( tensioner_weight const &Weight, bool const Top ) const {
        if( Weight.model.empty() ) { return Weight.name; }
        auto number { tensioner_color( Top && false == m_input.top_color.empty() ? m_input.top_color : m_input.color ) };
        if( number == 0 ) { number = 2; }
        number += Weight.offset;
        return std::format( "{}-{}{}", Weight.model, number < 10 ? "0" : "", number );
    }
    // pierścień prowadzący na stosie, prowadnica w osi jego przesuwu, w stronę konstrukcji
    // obrót wokół osi stosu: -X modelu (w stronę prowadnicy) idzie w kierunku toward
    tensioner_placement turned( std::string const &Role, std::string const &Part, vec const &At ) const {
        auto placement { placed( Role, Part, At ) };
        set_rotation( placement, m_toward * -1.0, vec { -m_toward.y, m_toward.x, 0.0 } * -1.0, vec { 0.0, 0.0, 1.0 } );
        return placement;
    }
    // prowadnica tylko na uchwytach konstrukcji (bez nich nie ma jej gdzie przykręcić) - wtedy też bez pierścienia
    void place_guide() {
        m_result.parts.push_back( turned( "ring", m_device.ring, vec { m_columnx, m_columny, m_ringz } ) );
        auto const guide { vec { m_columnx, m_columny, m_device.guide_bottom } + m_toward * ( m_device.ring.empty() ? 0.0 : m_device.ring_arm ) };
        m_result.parts.push_back( turned( "guide", m_device.guide, guide ) );
        m_result.has_guide = true;
        auto const at { guide + m_toward * m_device.guide_mount };
        std::array<double, 3> const mount { at.x, at.y, at.z };
        m_result.guide_mount = mount;
        m_result.guide_end = mount;
        m_result.guide_end[ 2 ] += m_device.guide_length;
        if( mount[ 0 ] < 0.0 ) { m_result.warnings.emplace_back( "the guide mounts are behind the face of the structure" ); }
        // uchwyty prowadnicy (karta 33-0455): dolny poz. 2 przy spodzie, górny poz. 1 przy końcu; otwory w mount / end
        // na ramach 5090: ramy w otworach uchwytów (środek słupa), stawia je i ich uchwyty jedno z dwóch urządzeń (owner)
        if( m_onframe && m_device.frame_owner ) { place_frames(); }
        if( false == m_onframe || m_device.frame_owner ) { place_guide_brackets( at ); }
        if( false == m_device.ring.empty() && ( m_ringz < m_device.guide_bottom || m_ringz > m_device.guide_bottom + m_device.guide_length ) ) {
            m_result.warnings.emplace_back( "the guide ring is off the guide" );
        }
        // mocowania prowadnicy w układzie urządzenia
        for( auto *guidepoint : { &m_result.guide_mount, &m_result.guide_end } ) {
            auto &point { *guidepoint };
            auto const p { m_structure.at( vec { point[ 0 ], point[ 1 ], point[ 2 ] } ) };
            point[ 0 ] = p.x; point[ 1 ] = p.y; point[ 2 ] = p.z;
        }
    }
    void place_frames() {
        for( auto const z : { m_result.guide_mount[ 2 ], m_result.guide_end[ 2 ] } ) {
            auto placement { placed_along( z == m_result.guide_mount[ 2 ] ? "frame_low" : "frame_high", m_device.frame, vec { m_brackets->hole_out, 0.0, z }, m_out ) };
            // dolna rama odwrócona o 180 stopni wokół swojej długiej osi (Jan 2026-10-25), jak dolny uchwyt
            if( z == m_result.guide_mount[ 2 ] ) {
                turn_half( placement );
            }
            m_result.parts.push_back( placement );
        }
    }
    void place_guide_brackets( vec const &at ) {
        // dolny odwrócony o 180 stopni (karta 33-0455): otwór nad zerem
        auto const y { m_onframe ? 0.0 : at.y };
        vec const low { 0.0, y, m_result.guide_mount[ 2 ] - m_brackets->hole_drop };
        vec const high { 0.0, y, m_result.guide_end[ 2 ] + m_brackets->hole_drop };
        front( "bracket_guide_low", m_brackets->bottom_front, low, true );
        back( "bracket_guide_low.back", m_brackets->bottom_back, low, true );
        front( "bracket_guide_high", m_brackets->top_front, high, false );
        back( "bracket_guide_high.back", m_brackets->top_back, high, false );
    }
    void place_old_guide() {
        // pierścienie nieruchome na zadanych wysokościach, stos przez nie przechodzi
        auto const lowest { *std::ranges::min_element( m_device.old_rings ) };
        int ringindex { 0 };
        for( auto const zr : m_device.old_rings ) {
            ++ringindex;
            auto const tag { std::to_string( ringindex ) };
            vec const centre { m_columnx, m_columny, zr };
            m_result.parts.push_back( turned( "old_ring." + tag, m_device.old_ring, centre ) );
            if( false == m_device.old_rod.empty() ) { place_old_rods( centre, tag ); }
            // wspornik: najniższy pierścień na dolnym (poz. 3), pozostałe na górnym (poz. 2); otwór pod zerem wspornika
            auto const islow { zr == lowest && m_device.old_rings.size() > 1 };
            vec const at { 0.0, m_columny + m_toward.y * m_device.old_ring_mount, zr + m_ringbrackets->hole_drop };
            front( "old_ring_bracket." + tag, islow ? m_ringbrackets->low_front : m_ringbrackets->high_front, at, false );
            back( "old_ring_bracket." + tag + ".back", islow ? m_ringbrackets->low_back : m_ringbrackets->high_back, at, false );
        }
        // stos Ø400 nie przejdzie przez pierścień Ø350 (karta 23-5060)
        for( auto const *weight : m_stack ) {
            if( weight->name.rfind( "6322", 0 ) == 0 ) { m_result.warnings.emplace_back( "the Ø400 weights don't fit through the old guide rings" ); break; }
        }
    }
    // pręty starej prowadnicy wokół osi stosu w układzie pierścienia (x' = -toward, jak turned()), wspornik pierścienia otworem w punkcie mount
    void place_old_rods( vec const &centre, std::string const &tag ) {
        vec const lx { m_toward * -1.0 };
        vec const ly { vec { -m_toward.y, m_toward.x, 0.0 } * -1.0 };
        for( int k = 0; k < m_device.old_rods; ++k ) {
            auto const angle { ( m_device.old_rod_turn + 360.0 * k / std::max( 1, m_device.old_rods ) ) * kPi / 180.0 };
            auto const c { std::cos( angle ) };
            auto const si { std::sin( angle ) };
            vec const ax { lx * c + ly * si };
            vec const ay { lx * -si + ly * c };
            auto const at { centre + ax * m_device.old_rod_at[ 0 ] + ay * m_device.old_rod_at[ 1 ] + vec { 0.0, 0.0, m_device.old_rod_at[ 2 ] } };
            auto placement { placed( std::format( "old_rod.{}.{}", tag, k + 1 ), m_device.old_rod, at ) };
            set_rotation( placement, ax, ay, vec { 0.0, 0.0, 1.0 } );
            m_result.parts.push_back( placement );
        }
    }

    tensioner_catalog const &m_catalog;
    tensioner_device const &m_device;
    tensioner_type const &m_type;
    tensioner_input const &m_input;
    tensioner_result &m_result;
    bool const m_only;                  // urządzenie tylko liny albo tylko przewodów
    bool const m_onlymessenger;
    bool const m_cascade;               // dwie dźwignie szeregowo
    bool const m_series;                // rolki szeregowe
    structure_frame const m_structure;
    vec const m_out { 1.0, 0.0, 0.0 };
    vec const m_down { 0.0, 0.0, -1.0 };
    // części z katalogu
    tensioner_table const *m_table { nullptr };
    tensioner_pulley const *m_pulley { nullptr };
    tensioner_pulley const *m_smallpulley { nullptr };
    tensioner_lever const *m_lever { nullptr };
    tensioner_lever const *m_secondlever { nullptr };
    hole const *m_messengerhole { nullptr };
    hole const *m_contacthole { nullptr };
    hole const *m_axishole { nullptr };
    hole const *m_secondmessenger { nullptr };
    hole const *m_secondcontact { nullptr };
    hole const *m_secondaxis { nullptr };
    tensioner_device::bracket_set const *m_brackets { nullptr };
    tensioner_device::ring_bracket_set const *m_ringbrackets { nullptr };
    std::string m_rodname;
    double m_rodlength { 0.0 };
    // położenie rolki ruchomej, spodu ciężarów i oś rolek
    double m_b { 0.0 };
    double m_s { 0.0 };
    double m_height { 0.0 };
    // stos ciężarów i podział naciągu
    std::vector<tensioner_weight const *> m_stack;
    double m_mass { 0.0 };
    double m_stackheight { 0.0 };
    double m_messengershare { 0.0 };
    double m_secondshare { 0.0 };
    double m_first { 0.0 };
    double m_second { 0.0 };
    double m_wires { 0.0 };
    double m_ropeshare { 0.0 };
    // osie rolek
    vec m_fixedaxle;
    vec m_fixedsmall;
    vec m_movingaxle;
    vec m_movingbig;
    double m_radius { 0.0 };
    double m_smallradius { 0.0 };
    // dźwignie
    double m_sign { 1.0 };
    double m_secondsign { 1.0 };
    double m_holderlength { 0.0 };
    double m_cascadelength { 0.0 };
    vec m_pull { 1.0, 0.0, 0.0 };       // kierunek uchwytu i wypadkowej, w płaszczyźnie X-Z
    // oś dźwigni i jej osie: across = wzdłuż pull, upward = wzdłuż dźwigni
    vec m_axispoint;
    vec m_across;
    vec m_upward;
    vec m_secondpull { 1.0, 0.0, 0.0 };
    vec m_secondaxispoint;
    bool m_warned { false };
    // prowadnica i oś stosu
    vec m_toward;                       // od osi stosu do prowadnicy
    bool m_oldguide { false };
    bool m_onbrackets { false };
    bool m_onframe { false };
    bool m_instructure { false };
    double m_columnx { 0.0 };
    double m_columny { 0.0 };
    double m_ringz { 0.0 };
};

} // namespace

bool solve_tensioner( tensioner_catalog const &Catalog, tensioner_device const &Device, tensioner_input const &Input, tensioner_result &Result ) {
    Result = tensioner_result();
    auto const *type { Device.type( Input.type ) };
    if( type == nullptr ) {
        Result.warnings.push_back( std::format( "device {} has no data for network type {}", Device.name, Input.type ) );
        return false;
    }
    if( Device.fixed ) { fixed_anchor( Device, *type, Input, Result ).solve(); return true; }
    if( Device.split ) { return solve_split( Catalog, Device, Input, Result ); }
    return weight_anchor( Catalog, Device, *type, Input, Result ).solve();
}

namespace {

// ścieżka liny bez powtórzonych punktów
std::vector<vec> rope_path( tensioner_result const &Result ) {
    std::vector<vec> points;
    for( auto const &point : Result.rope ) {
        vec const p { point[ 0 ], point[ 1 ], point[ 2 ] };
        if( points.empty() || length( p - points.back() ) > 1e-6 ) { points.push_back( p ); }
    }
    return points;
}

// ucha: zaczep ("eye") w skrajnym punkcie liny, zero ucha w stronę liny; rura zaczyna się i kończy w zerze ucha
void place_rope_eyes( std::string const &Eye, double const EyeLength, std::string const &Spacer, double const SpacerLength, std::vector<vec> &Points, tensioner_result &Result ) {
    auto const eye = [ & ]( std::string const &Role, vec const &Joint, vec const &Toward ) {
        auto const z { unit( Toward ) };
        auto const y { side_of( z ) };
        auto placement { placed( Role, Eye, Joint ) };
        // ucho obrócone o 90 stopni wokół liny względem pierwotnego (Jan 2026-10-25): płaszczyzna ucha pionowo
        set_rotation( placement, y, cross( y, z ) * -1.0, z );
        Result.parts.push_back( placement );
    };
    auto const n { Points.size() };
    auto const startdir { unit( Points[ 1 ] - Points[ 0 ] ) };
    auto const enddir { unit( Points[ n - 1 ] - Points[ n - 2 ] ) };
    auto const start { Points[ 0 ] + startdir * std::min( EyeLength, length( Points[ 1 ] - Points[ 0 ] ) ) };
    auto const end { Points[ n - 1 ] - enddir * std::min( EyeLength, length( Points[ n - 1 ] - Points[ n - 2 ] ) ) };
    eye( "rope_eye.1", start, startdir * -1.0 );
    eye( "rope_eye.2", end, enddir );
    // przekładka ślizgowa na sworzniu ucha przy pręcie: sworzeń wzdłuż X ucha (ucho płaskie w Y-Z modelu), w zaczepie
    if( false == Spacer.empty() ) {
        auto const z { unit( enddir ) };
        auto const pin { side_of( z ) };   // X ucha (obróconego o 90 stopni)
        auto placement { placed( "rope_spacer", Spacer, Points[ n - 1 ] - pin * ( 0.5 * SpacerLength ) ) };
        set_rotation( placement, z, cross( pin, z ), pin );
        Result.parts.push_back( placement );
    }
    Points.front() = start;
    Points.back() = end;
}

// rura liny: pierścienie przekroju w każdym punkcie ścieżki i trójkąty między nimi
class rope_tube {
public:
    rope_tube( std::vector<vec> const &Points, double const Radius, int const Sides, std::vector<tensioner_vertex> &Triangles )
        : points( Points ), radius( Radius ), count( Points.size() ), sides( std::max( 3, Sides ) ), along( Points.size() ), across( Points.size() ), triangles( Triangles ) {
        for( std::size_t k = 0; k < count; ++k ) { place_section( k ); }
    }
    void build() {
        triangles.reserve( triangles.size() + ( count - 1 ) * sides * 6 );
        for( std::size_t k = 0; k + 1 < count; ++k ) {
            for( int side = 0; side < sides; ++side ) { wall( k, side ); }
        }
        // zaślepki końców (Jan 2026-12-04: na końcach lin widać było dziurę): wachlarz z pierścienia, normalna wzdłuż osi na zewnątrz
        for( auto const last : { false, true } ) { cap( last ); }
    }

private:
    // pierścienie przekroju w każdym punkcie ścieżki, w płaszczyźnie dwusiecznej sąsiednich odcinków; oś odniesienia
    // przekroju przenoszona z punktu do punktu bez skręcania (rura się nie skręca na łukach)
    void place_section( std::size_t const k ) {
        auto const before { k > 0 ? unit( points[ k ] - points[ k - 1 ] ) : vec {} };
        auto const after { k + 1 < count ? unit( points[ k + 1 ] - points[ k ] ) : vec {} };
        if( k == 0 ) { along[ k ] = after; }
        else if( k + 1 == count ) { along[ k ] = before; }
        else { along[ k ] = unit( before + after ); }
        auto const reference { k == 0 ? side_of( along[ 0 ] ) : across[ k - 1 ] };
        across[ k ] = unit( reference - along[ k ] * dot( reference, along[ k ] ) );
    }
    void ring( std::size_t const Point, int const Side, vec &Position, vec &Normal ) const {
        auto const angle { 2.0 * kPi * ( Side % sides ) / sides };
        auto const &u { across[ Point ] };
        auto const v { cross( along[ Point ], u ) };
        Normal = u * std::cos( angle ) + v * std::sin( angle );
        Position = points[ Point ] + Normal * radius;
    }
    void emit( vec const &Position, vec const &Normal ) {
        triangles.push_back( { { Position.x, Position.y, Position.z }, { Normal.x, Normal.y, Normal.z } } );
    }
    void wall( std::size_t const k, int const side ) {
        vec p00;
        vec n00;
        vec p01;
        vec n01;
        vec p10;
        vec n10;
        vec p11;
        vec n11;
        ring( k, side, p00, n00 );
        ring( k, side + 1, p01, n01 );
        ring( k + 1, side, p10, n10 );
        ring( k + 1, side + 1, p11, n11 );
        emit( p00, n00 ); emit( p11, n11 ); emit( p10, n10 );
        emit( p00, n00 ); emit( p01, n01 ); emit( p11, n11 );
    }
    void cap( bool const last ) {
        auto const k { last ? count - 1 : 0 };
        auto const out { last ? along[ k ] : along[ k ] * -1.0 };
        for( int side = 0; side < sides; ++side ) {
            vec a;
            vec b;
            vec unused;
            ring( k, last ? side : side + 1, a, unused );
            ring( k, last ? side + 1 : side, b, unused );
            emit( points[ k ], out ); emit( a, out ); emit( b, out );
        }
    }

    std::vector<vec> const &points;
    double const radius;
    std::size_t const count;
    int const sides;
    std::vector<vec> along;
    std::vector<vec> across;
    std::vector<tensioner_vertex> &triangles;
};

} // namespace

void tensioner_rope_solid( tensioner_result &Result, double const Radius, int const Sides, std::string const &Eye, double const EyeLength, std::vector<tensioner_vertex> &Triangles,
    std::string const &Spacer, double const SpacerLength ) {
    auto points { rope_path( Result ) };
    if( points.size() < 2 || Radius <= 0.0 ) { return; }
    if( false == Eye.empty() && EyeLength > 1e-6 ) { place_rope_eyes( Eye, EyeLength, Spacer, SpacerLength, points, Result ); }
    rope_tube( points, Radius, Sides, Triangles ).build();
}

} // namespace catenary
