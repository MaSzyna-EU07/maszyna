/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "world/catenary_tensioner.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <memory>
#include <numbers>
#include <fstream>
#include <sstream>
#include <stdexcept>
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
    catch( std::logic_error const & ) { return false; }   // std::stod: std::invalid_argument, std::out_of_range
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

using Words = std::vector<std::string>;

// błędy wierszy katalogu: każdy ze źródłem i numerem swojego wiersza
struct LineErrors {
    std::string const &source;
    std::vector<std::string> &errors;
    int number { 0 };

    void report( std::string_view const text ) const { errors.push_back( std::format( "{}:{}: {}", source, number, text ) ); }
};

// pary "część długość" od pozycji from
void parseLinks( Words const &words, std::size_t const from, std::vector<tensioner_link> &links, LineErrors const &errors ) {
    for( auto k { from }; k + 1 < words.size(); k += 2 ) {
        tensioner_link link;
        link.name = words[ k ];
        if( auto const at { link.name.find( '@' ) }; at != std::string::npos ) {
            if( false == number_of( link.name.substr( at + 1 ), link.roll ) ) { errors.report( "bad roll in \"" + link.name + "\"" ); }
            link.name.erase( at );
        }
        if( false == number_of( words[ k + 1 ], link.length ) ) { errors.report( "bad length \"" + words[ k + 1 ] + "\"" ); return; }
        links.push_back( link );
    }
    if( ( words.size() - from ) % 2 != 0 ) { errors.report( "\"" + words[ 0 ] + "\": a part without a length" ); }
}

// tablica montażowa: wiersze między "table" a "endtable"

void checkTableRows( tensioner_table const &table, LineErrors const &errors ) {
    for( auto const &row : table.b ) {
        if( row.size() != table.temperatures.size() ) { errors.report( "table " + table.name + ": a row of b has a wrong number of values" ); }
    }
    for( auto const &row : table.s ) {
        if( row.size() != table.temperatures.size() ) { errors.report( "table " + table.name + ": a row of s has a wrong number of values" ); }
    }
}

void parseTemperatures( tensioner_table &table, Words const &words, LineErrors const &errors ) {
    table.temperatures.clear();
    for( std::size_t k = 1; k < words.size(); ++k ) {
        double value;
        if( number_of( words[ k ], value ) ) { table.temperatures.push_back( value ); }
        else { errors.report( "bad temperature \"" + words[ k ] + "\"" ); }
    }
}

void parseTableRow( tensioner_table &table, Words const &words, LineErrors const &errors ) {
    double distance;
    if( false == number_of( words[ 1 ], distance ) ) { errors.report( "bad distance \"" + words[ 1 ] + "\"" ); return; }
    std::vector<double> *target { nullptr };
    table.distances.push_back( distance );
    table.b.emplace_back();
    table.s.emplace_back();
    for( std::size_t k = 2; k < words.size(); ++k ) {
        if( words[ k ] == "b" ) { target = &table.b.back(); continue; }
        if( words[ k ] == "s" ) { target = &table.s.back(); continue; }
        double value;
        if( target == nullptr || false == number_of( words[ k ], value ) ) { errors.report( "bad value \"" + words[ k ] + "\"" ); continue; }
        target->push_back( value );
    }
}

// urządzenie: wiersze między "device" a "enddevice"

// series <mała rolka> <odstęp osi w bloku> <zaczep liny od osi dużej stałej> [holder <uchwyt stały>]
void parseSeries( tensioner_device &device, Words const &words, LineErrors const &errors ) {
    device.small_pulley = words[ 1 ];
    if( false == number_of( words[ 2 ], device.small_spacing ) || false == number_of( words[ 3 ], device.dead_end ) ) { errors.report( "series: bad numbers" ); }
    if( words.size() >= 6 && words[ 4 ] == "holder" ) { device.fixed_holder = words[ 5 ]; }
}

// messenger_equalizer <część> <długość> [spread <rozstaw lin>] [z]
void parseMessengerEqualizer( tensioner_device &device, Words const &words, LineErrors const &errors ) {
    device.messenger_equalizer.name = words[ 1 ];
    if( false == number_of( words[ 2 ], device.messenger_equalizer.length ) ) { errors.report( "bad length \"" + words[ 2 ] + "\"" ); }
    std::size_t k { 3 };
    while( k < words.size() ) {
        if( words[ k ] == "spread" && k + 1 < words.size() ) { number_of( words[ ++k ], device.messenger_spread ); }
        else if( words[ k ] == "z" ) { device.messenger_equalizer_z = true; }
        ++k;
    }
}

void parseOnly( tensioner_device &device, Words const &words, LineErrors const &errors ) {
    if( words[ 1 ] == "messenger" || words[ 1 ] == "contact" ) { device.only = words[ 1 ]; }
    else { errors.report( "only: messenger or contact" ); }
}

void parseSplit( tensioner_device &device, Words const &words, LineErrors const & ) {
    device.split_messenger = words[ 1 ];
    device.split_contact = words[ 2 ];
}

void parseFrame( tensioner_device &device, Words const &words, LineErrors const &errors ) {
    device.frame = words[ 1 ];
    double side { -1.0 };
    if( false == number_of( words[ 2 ], device.frame_length ) || false == number_of( words[ 3 ], device.frame_y ) || false == number_of( words[ 4 ], side ) ) { errors.report( "frame: bad numbers" ); }
    device.frame_side = side < 0.0 ? -1 : 1;
    device.frame_owner = words.size() >= 6 && words[ 5 ] == "owner";
}

void parseGuide( tensioner_device &device, Words const &words, LineErrors const &errors ) {
    device.guide = words[ 1 ];
    if( false == number_of( words[ 2 ], device.guide_length ) ) { errors.report( "bad guide length \"" + words[ 2 ] + "\"" ); }
    for( std::size_t k = 3; k + 1 < words.size(); k += 2 ) {
        if( words[ k ] == "mount" ) { number_of( words[ k + 1 ], device.guide_mount ); }
        else if( words[ k ] == "bottom" ) { number_of( words[ k + 1 ], device.guide_bottom ); }
        else { errors.report( "unknown guide keyword \"" + words[ k ] + "\"" ); }
    }
}

// jedno słowo kluczowe wpisu "brackets" na pozycji at, przesuwa at za jego wartości; false przy nieznanym
bool parseBracketsOption( tensioner_device::bracket_set &set, Words const &words, std::size_t &at, LineErrors const &errors ) {
    auto const &key { words[ at ] };
    if( ( key == "top" || key == "bottom" ) && at + 2 < words.size() ) {
        ( key == "top" ? set.top_front : set.bottom_front ) = words[ at + 1 ];
        ( key == "top" ? set.top_back : set.bottom_back ) = words[ at + 2 ];
        at += 3;
        return true;
    }
    if( key == "hole" && at + 2 < words.size() ) { number_of( words[ at + 1 ], set.hole_out ); number_of( words[ at + 2 ], set.hole_drop ); at += 3; return true; }
    if( key == "bolt" && at + 1 < words.size() ) { number_of( words[ at + 1 ], set.bolt ); at += 2; return true; }
    errors.report( "unknown brackets keyword \"" + key + "\"" );
    return false;
}

void parseBrackets( tensioner_device &device, Words const &words, LineErrors const &errors ) {
    tensioner_device::bracket_set set;
    std::size_t k { 1 };
    for( ; k < words.size() && words[ k ] != "top" && words[ k ] != "bottom" && words[ k ] != "hole" && words[ k ] != "bolt"; ++k ) {
        set.poles.push_back( words[ k ] );
    }
    auto known { true };
    while( known && k < words.size() ) { known = parseBracketsOption( set, words, k, errors ); }
    device.brackets.push_back( set );
}

void parsePivot( tensioner_device &device, Words const &words, LineErrors const & ) {
    number_of( words[ 1 ], device.pivot_top );
    number_of( words[ 2 ], device.pivot_bottom );
    if( words.size() >= 5 && words[ 3 ] == "rise" ) { number_of( words[ 4 ], device.mount_rise ); }
}

void parseRing( tensioner_device &device, Words const &words, LineErrors const &errors ) {
    device.ring = words[ 1 ];
    if( false == number_of( words[ 2 ], device.ring_arm ) ) { errors.report( "bad ring arm \"" + words[ 2 ] + "\"" ); }
    for( std::size_t k = 3; k + 1 < words.size(); k += 2 ) {
        if( words[ k ] == "turn" ) { number_of( words[ k + 1 ], device.ring_turn ); }
        else if( words[ k ] == "at" ) { number_of( words[ k + 1 ], device.ring_at ); }
        else { errors.report( "unknown ring keyword \"" + words[ k ] + "\"" ); }
    }
}

// <słowo kluczowe> <część> <długość>: uchwyt krańcowy albo wyrównywacz
void parseClamp( tensioner_link &link, Words const &words, LineErrors const &errors ) {
    link.name = words[ 1 ];
    if( false == number_of( words[ 2 ], link.length ) ) { errors.report( "bad length \"" + words[ 2 ] + "\"" ); }
}

void parseMessengerClamp( tensioner_device &device, Words const &words, LineErrors const &errors ) { parseClamp( device.messenger_clamp, words, errors ); }

void parseContactClamp( tensioner_device &device, Words const &words, LineErrors const &errors ) { parseClamp( device.contact_clamp, words, errors ); }

void parseContactClampOld( tensioner_device &device, Words const &words, LineErrors const &errors ) { parseClamp( device.contact_clamp_old, words, errors ); }

void parseEqualizer( tensioner_device &device, Words const &words, LineErrors const &errors ) {
    parseClamp( device.equalizer, words, errors );
    if( words.size() >= 5 && words[ 3 ] == "spread" ) { number_of( words[ 4 ], device.equalizer_spread ); }
}

// safety <ramię przy rolce stałej> <ramię przy ruchomej> <rozstaw otworów> <odsunięcie w bok>
void parseSafety( tensioner_device &device, Words const &words, LineErrors const & ) {
    device.safety_fixed = words[ 1 ];
    device.safety_moving = words[ 2 ];
    number_of( words[ 3 ], device.safety_arm );
    number_of( words[ 4 ], device.safety_offset );
}

void parseSafetySeries( tensioner_device &device, Words const &words, LineErrors const & ) {
    device.series_arm_fixed = words[ 1 ];
    device.series_arm_moving = words[ 2 ];
    device.series_bar = words[ 3 ];
    number_of( words[ 4 ], device.series_arm );
    number_of( words[ 5 ], device.series_bar_length );
    number_of( words[ 6 ], device.safety_offset );
}

void parseTitle( tensioner_device &device, Words const &words, LineErrors const & ) {
    device.title.clear();
    for( std::size_t k = 1; k < words.size(); ++k ) { device.title += ( k > 1 ? " " : "" ) + words[ k ]; }
}

bool isWeight( std::vector<tensioner_weight> const &weights, std::string const &name ) {
    return std::ranges::any_of( weights, [ &name ]( tensioner_weight const &weight ) { return weight.name == name; } );
}

// stos typu sieci od pozycji at: pary "ciężar liczba", dopóki słowo jest ciężarem z katalogu
void parseTypeStack( tensioner_type &type, Words const &words, std::size_t &at, std::vector<tensioner_weight> const &weights, LineErrors const &errors ) {
    while( at + 1 < words.size() && isWeight( weights, words[ at ] ) ) {
        double count;
        if( false == number_of( words[ at + 1 ], count ) ) { errors.report( "bad count \"" + words[ at + 1 ] + "\"" ); return; }
        type.stack.emplace_back( words[ at ], static_cast<int>( count ) );
        at += 2;
    }
}

// jedno słowo kluczowe wpisu "type" na pozycji at, przesuwa at za jego wartości; false przy nieznanym
bool parseTypeOption( tensioner_type &type, Words const &words, std::size_t &at, std::vector<tensioner_weight> const &weights, LineErrors const &errors ) {
    auto const &key { words[ at++ ] };
    if( key == "stack" ) { parseTypeStack( type, words, at, weights, errors ); return true; }
    if( key == "lever" && at + 2 < words.size() ) {
        type.messenger_hole = words[ at++ ];
        type.contact_hole = words[ at++ ];
        type.axis_hole = words[ at++ ];
        return true;
    }
    if( key == "second" && at + 2 < words.size() ) {
        type.second_messenger_hole = words[ at++ ];
        type.second_contact_hole = words[ at++ ];
        type.second_axis_hole = words[ at++ ];
        return true;
    }
    if( key == "rod" && at < words.size() ) { type.rod = words[ at++ ]; return true; }
    if( key == "clamp" && at < words.size() ) { type.messenger_clamp = words[ at++ ]; return true; }
    errors.report( "type " + words[ 1 ] + ": unknown keyword \"" + key + "\" (a weight has to be defined before the device)" );
    return false;
}

void parseType( tensioner_device &device, Words const &words, std::vector<tensioner_weight> const &weights, LineErrors const &errors ) {
    tensioner_type type;
    double code;
    if( false == number_of( words[ 1 ], code ) ) { errors.report( "bad type \"" + words[ 1 ] + "\"" ); return; }
    type.code = static_cast<int>( code );
    auto known { true };
    std::size_t k { 2 };
    while( known && k < words.size() ) { known = parseTypeOption( type, words, k, weights, errors ); }
    device.types.push_back( type );
}

// łańcuchy części urządzenia: słowo kluczowe i lista, do której wiersz dopisuje pary "część długość"
struct ChainKeyword {
    std::string_view word;
    std::vector<tensioner_link> tensioner_device::*links;
};

constexpr std::array chainKeywords {
    ChainKeyword { "mount", &tensioner_device::mount },
    ChainKeyword { "holder", &tensioner_device::holder },
    ChainKeyword { "hanger", &tensioner_device::hanger },
    ChainKeyword { "messenger", &tensioner_device::messenger },
    ChainKeyword { "contact", &tensioner_device::contact },
    ChainKeyword { "cascade", &tensioner_device::cascade },
    ChainKeyword { "messenger_each", &tensioner_device::messenger_each },
    ChainKeyword { "contact_each", &tensioner_device::contact_each },
    ChainKeyword { "messenger2", &tensioner_device::messenger2 },
    ChainKeyword { "messenger_old", &tensioner_device::messenger_old },
    ChainKeyword { "contact_old", &tensioner_device::contact_old } };

ChainKeyword const *chainKeywordOf( std::string_view const word ) {
    auto const found { std::ranges::find( chainKeywords, word, &ChainKeyword::word ) };
    return found != chainKeywords.end() ? std::to_address( found ) : nullptr;
}

// pozostałe wpisy urządzenia: słowo kluczowe, najmniejsza liczba słów wiersza i funkcja, która go czyta
struct DeviceKeyword {
    std::string_view word;
    std::size_t words;
    void ( *parse )( tensioner_device &, Words const &, LineErrors const & );
};

constexpr std::array deviceKeywords {
    DeviceKeyword { "series", 4, parseSeries },
    DeviceKeyword { "messenger_equalizer", 3, parseMessengerEqualizer },
    DeviceKeyword { "only", 2, parseOnly },
    DeviceKeyword { "split", 3, parseSplit },
    DeviceKeyword { "frame", 5, parseFrame },
    DeviceKeyword { "guide", 3, parseGuide },
    DeviceKeyword { "brackets", 2, parseBrackets },
    DeviceKeyword { "pivot", 3, parsePivot },
    DeviceKeyword { "ring", 3, parseRing },
    DeviceKeyword { "messenger_clamp", 3, parseMessengerClamp },
    DeviceKeyword { "contact_clamp", 3, parseContactClamp },
    DeviceKeyword { "contact_clamp_old", 3, parseContactClampOld },
    DeviceKeyword { "equalizer", 3, parseEqualizer },
    DeviceKeyword { "safety", 5, parseSafety },
    DeviceKeyword { "safety_series", 7, parseSafetySeries },
    DeviceKeyword { "title", 2, parseTitle } };

// wpis urządzenia o tym słowie kluczowym, gdy wiersz ma dość słów; nullptr dla nieznanego albo za krótkiego
DeviceKeyword const *deviceKeywordOf( std::string_view const word, std::size_t const count ) {
    auto const found { std::ranges::find_if( deviceKeywords, [ word, count ]( DeviceKeyword const &entry ) { return entry.word == word && count >= entry.words; } ) };
    return found != deviceKeywords.end() ? std::to_address( found ) : nullptr;
}

// wpisy poza tablicą i urządzeniem

void parseNetwork( Words const &words, std::map<std::string, int, std::less<>> &networks, LineErrors const &errors ) {
    double code;
    if( false == number_of( words[ 3 ], code ) ) { errors.report( "bad network code \"" + words[ 3 ] + "\"" ); return; }
    networks[ words[ 1 ] ] = static_cast<int>( code );
}

// wpis "table" w trakcie czytania: tablica i przesunięcia wartości tablicy wziętej z innej
struct TableEntry {
    tensioner_table table;
    double shiftB { 0.0 };
    double shiftS { 0.0 };
    bool derived { false };
};

// "formula <bn> <sn> <tn> <alfa>": cztery liczby
void parseTableFormula( tensioner_table &table, Words const &words, std::size_t const k, LineErrors const &errors ) {
    if( k + 4 < words.size() && number_of( words[ k + 1 ], table.bn ) && number_of( words[ k + 2 ], table.sn )
     && number_of( words[ k + 3 ], table.tn ) && number_of( words[ k + 4 ], table.alpha ) ) { table.formula = true; }
    else { errors.report( "table " + table.name + ": formula needs bn sn tn alpha" ); }
}

void copyBaseTable( tensioner_table &table, tensioner_table const *base, std::string const &name, LineErrors const &errors ) {
    if( base == nullptr ) { errors.report( "table " + table.name + ": no base table " + name + " before it" ); return; }
    table.temperatures = base->temperatures;
    table.distances = base->distances;
    table.b = base->b;
    table.s = base->s;
    table.formula = base->formula;
    table.bn = base->bn;
    table.sn = base->sn;
    table.tn = base->tn;
    table.alpha = base->alpha;
}

// jedno słowo kluczowe wpisu "table" z wartością, na pozycji k; zwraca, o ile słów dalej jest następne
std::size_t parseTableOption( TableEntry &entry, Words const &words, std::size_t const k, tensioner_catalog const &catalog, LineErrors const &errors ) {
    auto &table { entry.table };
    if( words[ k ] == "height" ) { number_of( words[ k + 1 ], table.height ); }
    else if( words[ k ] == "rod" ) { number_of( words[ k + 1 ], table.rod ); }
    else if( words[ k ] == "shift_b" ) { number_of( words[ k + 1 ], entry.shiftB ); }
    else if( words[ k ] == "shift_s" ) { number_of( words[ k + 1 ], entry.shiftS ); }
    else if( words[ k ] == "formula" ) {
        parseTableFormula( table, words, k, errors );
        return 5; // słowo i cztery liczby
    }
    else if( words[ k ] == "base" ) {
        entry.derived = true;
        copyBaseTable( table, catalog.table( words[ k + 1 ] ), words[ k + 1 ], errors );
    }
    else { errors.report( "table " + table.name + ": unknown keyword \"" + words[ k ] + "\"" ); }
    return 2;
}

void shiftRows( std::vector<std::vector<double>> &rows, double const shift ) {
    for( auto &row : rows ) { for( auto &value : row ) { value += shift; } }
}

// "table <nazwa> base <inna> shift_b <m> shift_s <m> ..." - jednowierszowa, wartości innej tablicy przesunięte
// o stałą (tablice 0011-6/-7/-8 różnią się od 0011-1 tylko położeniem nominalnym)
// zwraca true, gdy za wpisem idą wiersze tablicy
bool parseTable( Words const &words, tensioner_catalog const &catalog, std::vector<tensioner_table> &tables, LineErrors const &errors ) {
    TableEntry entry;
    entry.table.name = words[ 1 ];
    std::size_t k { 2 };
    while( k + 1 < words.size() ) { k += parseTableOption( entry, words, k, catalog, errors ); }
    if( entry.derived ) {
        shiftRows( entry.table.b, entry.shiftB );
        shiftRows( entry.table.s, entry.shiftS );
        entry.table.bn += entry.shiftB;
        entry.table.sn += entry.shiftS;
    }
    tables.push_back( entry.table );
    return false == entry.derived;
}

void parseWeight( Words const &words, std::vector<tensioner_weight> &weights, LineErrors const &errors ) {
    tensioner_weight weight;
    weight.name = words[ 1 ];
    for( std::size_t k = 2; k + 1 < words.size(); k += 2 ) {
        if( words[ k ] == "height" ) { number_of( words[ k + 1 ], weight.height ); }
        else if( words[ k ] == "mass" ) { number_of( words[ k + 1 ], weight.mass ); }
        else if( words[ k ] == "turn" ) { number_of( words[ k + 1 ], weight.turn ); }
        else if( words[ k ] == "model" ) { weight.model = words[ k + 1 ]; }
        else if( words[ k ] == "offset" ) { double value { 0.0 }; number_of( words[ k + 1 ], value ); weight.offset = static_cast<int>( value ); }
        else { errors.report( "weight " + weight.name + ": unknown keyword \"" + words[ k ] + "\"" ); }
    }
    weights.push_back( weight );
}

void parsePulley( Words const &words, std::vector<tensioner_pulley> &pulleys, LineErrors const &errors ) {
    tensioner_pulley pulley;
    pulley.name = words[ 1 ];
    for( std::size_t k = 2; k + 1 < words.size(); k += 2 ) {
        double value { 0.0 };
        number_of( words[ k + 1 ], value );
        if( words[ k ] == "diameter" ) { pulley.diameter = value; }
        else if( words[ k ] == "width" ) { pulley.width = value; }
        else if( words[ k ] == "grooves" ) { pulley.grooves = static_cast<int>( value ); }
        else if( words[ k ] == "sheave" ) { pulley.sheave = words[ k + 1 ]; }
        else { errors.report( "pulley " + pulley.name + ": unknown keyword \"" + words[ k ] + "\"" ); }
    }
    pulleys.push_back( pulley );
}

void parseLever( Words const &words, std::vector<tensioner_lever> &levers, LineErrors const &errors ) {
    tensioner_lever lever;
    lever.name = words[ 1 ];
    for( std::size_t k = 2; k < words.size(); ) {
        if( words[ k ] == "hole" && k + 3 < words.size() ) {
            double along;
            if( double aside; number_of( words[ k + 2 ], along ) && number_of( words[ k + 3 ], aside ) ) { lever.holes[ words[ k + 1 ] ] = { along, aside }; }
            else { errors.report( "lever " + lever.name + ": bad hole \"" + words[ k + 1 ] + "\"" ); }
            k += 4;
        }
        else { errors.report( "lever " + lever.name + ": unknown keyword \"" + words[ k ] + "\"" ); break; }
    }
    levers.push_back( lever );
}

void parsePart( Words const &words, std::map<std::string, double, std::less<>> &lengths, LineErrors const &errors ) {
    if( double value; number_of( words[ 3 ], value ) ) { lengths[ words[ 1 ] ] = value; }
    else { errors.report( "part " + words[ 1 ] + ": bad length" ); }
}

void parseDeviceKind( tensioner_device &device, std::string const &value, LineErrors const &errors ) {
    if( value == "fixed" ) { device.fixed = true; }
    else if( value == "split" ) { device.split = true; }
    else if( value != "weights" ) { errors.report( "device " + device.name + ": unknown kind \"" + value + "\"" ); }
}

// jedno słowo kluczowe wpisu "device" z wartością, na pozycji k; zwraca, o ile słów dalej jest następne
std::size_t parseDeviceOption( tensioner_device &device, Words const &words, std::size_t const k, LineErrors const &errors ) {
    auto const &key { words[ k ] };
    auto const &value { words[ k + 1 ] };
    if( key == "table" ) { device.table = value; }
    else if( key == "pulley" ) { device.pulley = value; }
    else if( key == "lever" ) { device.lever = value; }
    else if( key == "lever2" ) { device.lever2 = value; }
    else if( key == "rod" ) { device.rod = value; }
    else if( key == "kind" ) { parseDeviceKind( device, value, errors ); }
    else if( key == "rope" ) { device.rope = value; }
    else if( key == "rope_diameter" ) { number_of( value, device.rope_diameter ); }
    else if( key == "rope_eye" && k + 2 < words.size() ) { device.rope_eye = value; number_of( words[ k + 2 ], device.rope_eye_length ); return 3; }
    else if( key == "rope_spacer" && k + 2 < words.size() ) { device.rope_spacer = value; number_of( words[ k + 2 ], device.rope_spacer_length ); return 3; }
    else { errors.report( "device " + device.name + ": unknown keyword \"" + key + "\"" ); }
    return 2;
}

void parseDevice( tensioner_device &device, Words const &words, LineErrors const &errors ) {
    device.name = words[ 1 ];
    std::size_t k { 2 };
    while( k + 1 < words.size() ) { k += parseDeviceOption( device, words, k, errors ); }
}

// katalog w trakcie czytania: jego listy, do których dopisują wiersze, i otwarta tablica albo otwarte urządzenie
struct CatalogParser {
    tensioner_catalog const &catalog;
    std::vector<tensioner_table> &tables;
    std::vector<tensioner_weight> &weights;
    std::vector<tensioner_pulley> &pulleys;
    std::vector<tensioner_lever> &levers;
    std::vector<tensioner_device> &devices;
    std::map<std::string, double, std::less<>> &lengths;
    std::map<std::string, int, std::less<>> &networks;
    LineErrors errors;
    tensioner_table *table { nullptr };
    tensioner_device *device { nullptr };

    // tablica montażowa
    void tableLine( Words const &words ) {
        auto const &keyword { words[ 0 ] };
        if( keyword == "endtable" ) {
            checkTableRows( *table, errors );
            table = nullptr;
            return;
        }
        if( keyword == "temperatures" ) { parseTemperatures( *table, words, errors ); return; }
        if( keyword == "row" && words.size() > 2 ) { parseTableRow( *table, words, errors ); return; }
        errors.report( "unknown keyword \"" + keyword + "\" in a table" );
    }

    // urządzenie
    void deviceLine( Words const &words ) {
        auto const &keyword { words[ 0 ] };
        if( keyword == "enddevice" ) { device = nullptr; return; }
        if( auto const *chain { chainKeywordOf( keyword ) }; chain != nullptr ) { parseLinks( words, 1, device->*( chain->links ), errors ); return; }
        if( keyword == "type" && words.size() >= 2 ) { parseType( *device, words, weights, errors ); return; }
        if( auto const *entry { deviceKeywordOf( keyword, words.size() ) }; entry != nullptr ) { entry->parse( *device, words, errors ); return; }
        errors.report( "unknown keyword \"" + keyword + "\" in a device" );
    }

    void catalogLine( Words const &words ) {
        auto const &keyword { words[ 0 ] };
        auto const count { words.size() };
        if( keyword == "network" && count >= 4 && words[ 2 ] == "as" ) { parseNetwork( words, networks, errors ); return; }
        if( keyword == "table" && count >= 2 ) {
            if( parseTable( words, catalog, tables, errors ) ) { table = &tables.back(); }
            return;
        }
        if( keyword == "weight" && count >= 2 ) { parseWeight( words, weights, errors ); return; }
        if( keyword == "pulley" && count >= 2 ) { parsePulley( words, pulleys, errors ); return; }
        if( keyword == "lever" && count >= 2 ) { parseLever( words, levers, errors ); return; }
        if( keyword == "part" && count >= 4 && words[ 2 ] == "length" ) { parsePart( words, lengths, errors ); return; }
        if( keyword == "device" && count >= 2 ) {
            devices.emplace_back();
            device = &devices.back();
            parseDevice( *device, words, errors );
            return;
        }
        errors.report( "unknown keyword \"" + keyword + "\"" );
    }

    void parseLine( Words const &words ) {
        if( table != nullptr ) { tableLine( words ); }
        else if( device != nullptr ) { deviceLine( words ); }
        else { catalogLine( words ); }
    }

    void finish() const {
        if( table != nullptr ) { errors.report( "table " + table->name + " without endtable" ); }
        if( device != nullptr ) { errors.report( "device " + device->name + " without enddevice" ); }
    }
};

} // namespace

void tensioner_catalog::parse( std::vector<std::string> const &Lines, std::string const &Source, std::vector<std::string> &Errors ) {
    CatalogParser parser { *this, m_tables, m_weights, m_pulleys, m_levers, m_devices, m_lengths, m_networks, { Source, Errors } };
    for( auto const &text : Lines ) {
        ++parser.errors.number;
        auto const words { words_of( text ) };
        if( words.empty() ) { continue; }
        parser.parseLine( words );
    }
    parser.finish();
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

tensioner_lever const *tensioner_catalog::lever( std::string_view Name ) const {
    for( auto const &entry : m_levers ) { if( entry.name == Name ) { return &entry; } }
    return nullptr;
}
int tensioner_catalog::code_for( std::string const &Symbol, int const Code ) const {
    auto const found { m_networks.find( Symbol ) };
    return ( found != m_networks.end() ? found->second : Code );
}

tensioner_device const *tensioner_catalog::device( std::string_view Name ) const {
    for( auto const &entry : m_devices ) { if( entry.name == Name ) { return &entry; } }
    return nullptr;
}

namespace {

using Hole = std::pair<double, double>;

constexpr vec outward { 1.0, 0.0, 0.0 };
constexpr vec downward { 0.0, 0.0, -1.0 };
// urządzenie tylko liny albo tylko przewodów (kotwienie rozdzielone): bez dźwigni, wszystkie "otwory" w osi na końcu uchwytu
constexpr Hole nowhere { 0.0, 0.0 };

bool fail( tensioner_result &result, std::string const &text ) {
    result.warnings.push_back( text );
    return false;
}

// ostrzeżenie, którego jeszcze nie ma
void warnOnce( tensioner_result &result, std::string const &text ) {
    if( std::ranges::find( result.warnings, text ) == result.warnings.end() ) { result.warnings.push_back( text ); }
}

void copyPoint( vec const &p, double *out ) { out[ 0 ] = p.x; out[ 1 ] = p.y; out[ 2 ] = p.z; }

// obrót części o 180 stopni wokół jej długiej osi
void turnAboutLongAxis( tensioner_placement &placement ) {
    auto &r { placement.rotation };
    for( auto const column : { 1, 2 } ) { for( int row = 0; row < 3; ++row ) { r[ row * 3 + column ] = -r[ row * 3 + column ]; } }
}

double lengthOf( std::vector<tensioner_link> const &links ) {
    double total { 0.0 };
    for( auto const &link : links ) { total += link.length; }
    return total;
}

// kierunek łańcucha do ostatniego podwieszenia albo poziomo; tooShort: cel za blisko albo za konstrukcją
vec aim( tensioner_input const &input, vec const &from, double const *target, bool &tooShort ) {
    tooShort = false;
    if( false == input.aimed ) { return outward; }
    vec const to { target[ 0 ] - from.x, target[ 1 ] - from.y, target[ 2 ] - from.z };
    if( to.x < 1.0 ) { tooShort = true; return outward; }
    return unit( to );
}

// układ konstrukcji: obrócony o structure_angle wokół pionu przez zero (czoło); części konstrukcji liczone w nim, potem tu
struct StructureFrame {
    double angle;
    double ca;
    double sa;

    explicit StructureFrame( double const turn ) : angle { turn }, ca { std::cos( turn ) }, sa { std::sin( turn ) } {}

    vec onStructure( vec const &p ) const { return vec { ca * p.x - sa * p.y, sa * p.x + ca * p.y, p.z }; }
    // części od from: z układu konstrukcji do układu urządzenia
    void fix( std::vector<tensioner_placement> &parts, std::size_t const from ) const {
        if( angle == 0.0 ) { return; }
        for( auto k { from }; k < parts.size(); ++k ) {
            auto &part { parts[ k ] };
            auto const at { onStructure( vec { part.position[ 0 ], part.position[ 1 ], part.position[ 2 ] } ) };
            part.position[ 0 ] = at.x; part.position[ 1 ] = at.y; part.position[ 2 ] = at.z;
            for( int column = 0; column < 3; ++column ) {
                auto const axis { onStructure( vec { part.rotation[ column ], part.rotation[ 3 + column ], part.rotation[ 6 + column ] } ) };
                part.rotation[ column ] = axis.x; part.rotation[ 3 + column ] = axis.y; part.rotation[ 6 + column ] = axis.z;
            }
        }
    }
};

// konstrukcja, na której wisi urządzenie: jej układ i uchwyty, oraz cel łańcuchów do drutów
struct Mounting {
    tensioner_input const &input;
    tensioner_result &result;
    // uchwyty do konstrukcji: 4450 zaczyna się w otworach uchwytów, hole_out przed czołem
    tensioner_device::bracket_set const *brackets;
    double pivotx;
    StructureFrame frame;
    bool warned { false };

    // przód: -X modelu przed czoło (obrót o 180 stopni wokół pionu); upside: do góry nogami (otwór nad zerem)
    void front( std::string const &role, std::string const &part, vec const &at, bool const upside ) const {
        if( part.empty() ) { return; }
        auto placement { placed( role, part, at ) };
        if( upside ) { set_rotation( placement, vec { -1.0, 0.0, 0.0 }, vec { 0.0, 1.0, 0.0 }, vec { 0.0, 0.0, -1.0 } ); }
        else { set_rotation( placement, vec { -1.0, 0.0, 0.0 }, vec { 0.0, -1.0, 0.0 }, vec { 0.0, 0.0, 1.0 } ); }
        result.parts.push_back( placement );
    }
    // tył: na tylnej ścianie konstrukcji, -X modelu na zewnątrz (w -X urządzenia)
    void back( std::string const &role, std::string const &part, vec const &at, bool const upside ) const {
        if( part.empty() || brackets == nullptr ) { return; }
        auto const depth { input.depth ? input.depth( at.z ) : 0.0 };
        if( depth <= 0.0 ) { return; }
        auto placement { placed( role, part, vec { -depth, at.y, at.z } ) };
        if( upside ) { set_rotation( placement, vec { 1.0, 0.0, 0.0 }, vec { 0.0, -1.0, 0.0 }, vec { 0.0, 0.0, -1.0 } ); }
        result.parts.push_back( placement );
        if( depth > brackets->bolt + 1e-6 ) { warnOnce( result, "the bracket bolts are shorter than the structure is deep" ); }
    }
    // łańcuchy do drutów: w stronę ostatniego podwieszenia (gdy podane), inaczej poziomo
    vec aimed( vec const &from, double const *target ) {
        bool tooShort { false };
        auto const way { aim( input, from, target, tooShort ) };
        if( tooShort && false == warned ) {
            result.warnings.emplace_back( "the last suspension is behind or too close to the anchor, the wires are pulled level" );
            warned = true;
        }
        return way;
    }
};

Mounting mountingOf( tensioner_device const &device, tensioner_input const &input, tensioner_result &result ) {
    auto const *brackets { input.pole.empty() ? nullptr : device.brackets_for( input.pole ) };
    return { input, result, brackets, brackets != nullptr ? brackets->hole_out : 0.0, StructureFrame { input.structure_angle } };
}

// jeden łańcuch kotwienia stałego: od przegubu do liny albo do przewodów
struct FixedWires {
    std::string role;
    double height;
    double const *target;
    std::vector<tensioner_link> const &links;
    tensioner_link const &equalizer;
    int count;
    double spread;
    std::vector<tensioner_link> const &each;
    tensioner_link const &clamp;
    bool vertical;
};

// uchwyt pary wokół przegubu: górny wprost, dolny (upside) odwrócony, z tyłem po drugiej stronie konstrukcji
void fixedBracket( Mounting const &site, tensioner_device const &device, std::string const &role, double const height, bool const upside ) {
    auto const &brackets { *site.brackets };
    vec const at { 0.0, 0.0, upside ? height - device.pivot_bottom - brackets.hole_drop : height + device.pivot_top + brackets.hole_drop };
    auto const name { role + ( upside ? "_bottom" : "_top" ) };
    site.front( name, brackets.top_front, at, upside );
    auto const depth { site.input.depth ? site.input.depth( at.z ) : 0.0 };
    if( false == brackets.top_back.empty() && depth > 0.0 ) {
        auto placement { placed( name + ".back", brackets.top_back, vec { -depth, 0.0, at.z } ) };
        if( upside ) { set_rotation( placement, vec { 1.0, 0.0, 0.0 }, vec { 0.0, -1.0, 0.0 }, vec { 0.0, 0.0, -1.0 } ); }
        site.result.parts.push_back( placement );
        if( depth > brackets.bolt + 1e-6 ) { warnOnce( site.result, "the bracket bolts are shorter than the structure is deep" ); }
    }
}

// para uchwytów wokół przegubu na wysokości height (górny wprost, dolny odwrócony), z tyłem po drugiej stronie konstrukcji
void fixedBrackets( Mounting const &site, tensioner_device const &device, std::string const &role, double const height ) {
    if( site.brackets == nullptr ) { return; }
    auto const from { site.result.parts.size() };
    for( auto const upside : { false, true } ) { fixedBracket( site, device, role, height, upside ); }
    site.frame.fix( site.result.parts, from );
}

// początki drutów za łańcuchem: za wyrównywaczem każdy drut osobno
std::vector<vec> fixedStarts( FixedWires const &wires, vec end, vec const &way, tensioner_result &result ) {
    std::vector<vec> starts;
    if( wires.count >= 2 && false == wires.equalizer.name.empty() ) {
        // przewody obok siebie, liny jedna nad drugą (wyrównywacz obrócony o 90 stopni wokół łańcucha)
        vec const up { -way.x * way.z, -way.y * way.z, way.x * way.x + way.y * way.y };
        auto const across { wires.vertical ? unit( up ) : unit( vec { -way.y, way.x, 0.0 } ) };
        auto placement { placed_along( wires.role + "_equalizer", wires.equalizer.name, end, way ) };
        if( wires.vertical ) { set_rotation( placement, way * -1.0, across, cross( way * -1.0, across ) ); }
        result.parts.push_back( placement );
        end = end + way * wires.equalizer.length;
        for( int k = 0; k < wires.count; ++k ) { starts.push_back( end + across * ( ( k - 0.5 * ( wires.count - 1 ) ) * wires.spread ) ); }
    }
    else { starts.push_back( end ); }
    return starts;
}

// łańcuch od przegubu do drutów: przegub obraca się za drutami, za wyrównywaczem każdy drut osobno
void fixedWires( Mounting &site, tensioner_device const &device, FixedWires const &wires, std::vector<vec> &ends ) {
    fixedBrackets( site, device, "bracket_" + wires.role, wires.height );
    auto const start { site.frame.onStructure( vec { site.pivotx, 0.0, wires.height } ) };
    auto const way { site.aimed( start, wires.target ) };
    std::vector<tensioner_link> chain { device.mount.empty() ? std::vector<tensioner_link> {} : std::vector<tensioner_link> { device.mount.front() } };
    chain.insert( chain.end(), wires.links.begin(), wires.links.end() );
    auto const end { place_chain( chain, wires.role, start, way, site.result ) };
    auto const starts { fixedStarts( wires, end, way, site.result ) };
    for( std::size_t k = 0; k < starts.size(); ++k ) {
        auto const tag { std::format( "{}_each.{}", wires.role, k + 1 ) };
        // dwie liny nośne: górna celuje w linę przęsła, dolna o odstęp lin niżej
        auto own { way };
        if( wires.vertical && starts.size() == 2 && site.input.aimed ) {
            std::array const lower { wires.target[ 0 ], wires.target[ 1 ], wires.target[ 2 ] - ( k == 0 ? site.input.messenger_stack : 0.0 ) };
            own = site.aimed( starts[ k ], lower.data() );
        }
        auto at { place_chain( wires.each, tag, starts[ k ], own, site.result ) };
        if( false == wires.clamp.name.empty() ) {
            site.result.parts.push_back( placed_along( std::format( "{}_clamp.{}", wires.role, k + 1 ), wires.clamp.name, at, own ) );
            at = at + own * wires.clamp.length;
        }
        ends.push_back( at );
    }
}

// wysokości: przewody - podana albo ostatniego podwieszenia; lina - ostatniego podwieszenia albo 1,70 wyżej
double fixedContactHeight( tensioner_input const &input ) {
    if( input.height > 0.0 ) { return input.height; }
    return input.aimed ? input.contact_target[ 2 ] : 5.60;
}

double fixedMessengerHeight( tensioner_input const &input, double const contactHeight ) {
    if( input.rope_height > 0.0 ) { return input.rope_height; }
    if( false == input.aimed ) { return contactHeight + 1.70; }
    return input.messenger_target[ 2 ] + ( input.height > 0.0 ? input.height - input.contact_target[ 2 ] : 0.0 );
}

// kotwienie stałe: przegubowy uchwyt (4430) w parze uchwytów konstrukcji na wysokości liny i drugi na wysokości przewodów,
// łańcuchy do drutów wycelowane w ostatnie podwieszenie. Uchwyty w układzie konstrukcji (structure_angle) jak przy ciężarowym
bool solve_fixed( tensioner_device const &Device, tensioner_type const &Type, tensioner_input const &Input, tensioner_result &Result ) {
    Result.fixed = true;
    auto site { mountingOf( Device, Input, Result ) };
    auto const contactheight { fixedContactHeight( Input ) };
    auto const messengerheight { fixedMessengerHeight( Input, contactheight ) };
    Result.rope_height = messengerheight;
    Result.height = contactheight;
    std::vector<vec> ropes;
    std::vector<vec> contacts;
    auto messengerclamp { Device.messenger_clamp };
    if( false == Type.messenger_clamp.empty() ) { messengerclamp.name = Type.messenger_clamp; }
    // kotwienie samych przewodów (only contact, 0404): bez łańcucha liny
    if( Device.only != "contact" ) {
        fixedWires( site, Device, { "messenger", messengerheight, Input.messenger_target.data(), Device.messenger, Device.messenger_equalizer, Input.messengers, Device.equalizer_spread,
            Device.messenger_each, messengerclamp, true }, ropes );
    }
    auto const &clamp { Input.old_fittings && false == Device.contact_clamp_old.name.empty() ? Device.contact_clamp_old : Device.contact_clamp };
    // kotwienie środkowe: tylko lina kotwienia (only messenger)
    if( Device.only != "messenger" ) {
        fixedWires( site, Device, { "contact", contactheight, Input.contact_target.data(), Device.contact, Device.equalizer, Input.contacts, Device.equalizer_spread, Device.contact_each, clamp, false }, contacts );
    }
    // lina nośna przęsła to górna (dolna o odstęp lin niżej, jak w typie sieci)
    if( false == ropes.empty() ) { copyPoint( ropes.back(), Result.messenger_end.data() ); }
    if( ropes.size() >= 2 ) { copyPoint( ropes.front(), Result.messenger2_end.data() ); }
    for( auto const &end : contacts ) { Result.contact_ends.push_back( { end.x, end.y, end.z } ); }
    // obrys dla edytora: od czoła do końca przegubu, na wysokości przewodów
    Result.b = site.pivotx + ( Device.mount.empty() ? 0.0 : Device.mount.front().length );
    Result.s = contactheight;
    return true;
}

// kotwienie rozdzielone: urządzenie liny i urządzenie przewodów (albo ich odmiana dla typu sieci: <nazwa>-<cokolwiek>)
tensioner_device const *pickDevice( tensioner_catalog const &catalog, std::string const &name, int const type ) {
    if( auto const *exact { catalog.device( name ) }; exact != nullptr && exact->type( type ) != nullptr ) { return exact; }
    for( auto const &other : catalog.devices() ) {
        if( other.name.rfind( name + "-", 0 ) == 0 && other.type( type ) != nullptr ) { return &other; }
    }
    return nullptr;
}

// wynik kotwienia rozdzielonego: urządzenie liny, a do niego części, lina i naciąg urządzenia przewodów
void mergeSplit( tensioner_result const &rope, tensioner_result const &wires, tensioner_result &result ) {
    result = rope;
    for( auto part : wires.parts ) { part.role = "contact_device." + part.role; result.parts.push_back( part ); }
    result.rope2 = wires.rope;
    result.contact_ends = wires.contact_ends;
    result.contact_tension = wires.contact_tension;
    result.tension = rope.tension + wires.tension;
    result.nominal_tension = rope.nominal_tension + wires.nominal_tension;
    result.weights = rope.weights + wires.weights;
    result.grounded = rope.grounded || wires.grounded;
    for( auto const &warning : wires.warnings ) { warnOnce( result, warning ); }
}

bool solveSplit( tensioner_catalog const &catalog, tensioner_device const &device, tensioner_input const &input, tensioner_result &result ) {
    auto const *messengerdevice { pickDevice( catalog, device.split_messenger, input.type ) };
    auto const *contactdevice { pickDevice( catalog, device.split_contact, input.type ) };
    if( messengerdevice == nullptr || contactdevice == nullptr ) { return fail( result, std::format( "device {} has no messenger / contact device for network type {}", device.name, input.type ) ); }
    tensioner_result rope;
    tensioner_result wires;
    auto contactinput { input };
    contactinput.missing = 0;    // brakujące ciężary - ze stosu liny
    if( input.height > 0.0 ) {
        // wysokość podana dla rolek liny; przewody o tyle niżej, co w tablicach
        auto const *upper { catalog.table( messengerdevice->table ) };
        auto const *lower { catalog.table( contactdevice->table ) };
        if( upper != nullptr && lower != nullptr ) { contactinput.height = input.height - ( upper->height - lower->height ); }
    }
    if( false == solve_tensioner( catalog, *messengerdevice, input, rope ) ) { result = rope; return false; }
    if( false == solve_tensioner( catalog, *contactdevice, contactinput, wires ) ) { result = wires; return false; }
    mergeSplit( rope, wires, result );
    return true;
}

Hole const *holeOf( tensioner_lever const &lever, std::string const &name ) {
    auto const found { lever.holes.find( name ) };
    return found == lever.holes.end() ? nullptr : &found->second;
}

// otwory dźwigni: liny nośnej, przewodów i osi
struct LeverHoles {
    Hole const *messenger { nullptr };
    Hole const *contact { nullptr };
    Hole const *axis { nullptr };

    bool complete() const { return messenger != nullptr && contact != nullptr && axis != nullptr; }
};

// części urządzenia ciężarowego dla typu sieci, z katalogu
struct DeviceParts {
    tensioner_type const &type;
    tensioner_table const *table { nullptr };
    tensioner_pulley const *pulley { nullptr };
    tensioner_lever const *lever { nullptr };
    tensioner_lever const *secondLever { nullptr };
    LeverHoles holes;
    LeverHoles secondHoles;
    bool only { false };
    bool onlyMessenger { false };
    bool cascade { false };
    bool series { false };
    std::string rodName;
    double rodLength { 0.0 };
};

bool findLever( tensioner_catalog const &catalog, tensioner_device const &device, tensioner_result &result, DeviceParts &parts ) {
    // urządzenie tylko liny albo tylko przewodów (kotwienie rozdzielone): bez dźwigni, wszystkie "otwory" w osi na końcu uchwytu
    parts.only = false == device.only.empty();
    parts.onlyMessenger = device.only == "messenger";
    if( parts.only ) {
        parts.holes = { &nowhere, &nowhere, &nowhere };
        return true;
    }
    parts.lever = catalog.lever( device.lever );
    if( parts.lever == nullptr ) { return fail( result, "no lever " + device.lever ); }
    auto const &type { parts.type };
    parts.holes = { holeOf( *parts.lever, type.messenger_hole ), holeOf( *parts.lever, type.contact_hole ), holeOf( *parts.lever, type.axis_hole ) };
    if( false == parts.holes.complete() ) {
        return fail( result, "lever " + parts.lever->name + " has no hole " + type.messenger_hole + "/" + type.contact_hole + "/" + type.axis_hole );
    }
    return true;
}

// druga dźwignia (dźwignie szeregowo): lever2 urządzenia albo ta sama część co pierwsza
bool findSecondLever( tensioner_catalog const &catalog, tensioner_device const &device, tensioner_result &result, DeviceParts &parts ) {
    auto const &type { parts.type };
    parts.cascade = false == parts.only && false == type.second_axis_hole.empty();
    if( false == parts.cascade ) { return true; }
    parts.secondLever = catalog.lever( device.lever2.empty() ? device.lever : device.lever2 );
    if( parts.secondLever == nullptr ) { return fail( result, "no lever " + device.lever2 ); }
    auto const &lever { *parts.secondLever };
    parts.secondHoles = { holeOf( lever, type.second_messenger_hole ), holeOf( lever, type.second_contact_hole ), holeOf( lever, type.second_axis_hole ) };
    if( false == parts.secondHoles.complete() ) {
        return fail( result, "lever " + lever.name + " has no hole " + type.second_messenger_hole + "/" + type.second_contact_hole + "/" + type.second_axis_hole );
    }
    if( device.cascade.empty() || device.messenger2.empty() ) { return fail( result, "device " + device.name + " has no cascade/messenger2 chain for the second lever" ); }
    return true;
}

bool findParts( tensioner_catalog const &catalog, tensioner_device const &device, tensioner_result &result, DeviceParts &parts ) {
    parts.table = catalog.table( device.table );
    if( parts.table == nullptr ) { return fail( result, "no table " + device.table ); }
    parts.pulley = catalog.pulley( device.pulley );
    if( parts.pulley == nullptr ) { return fail( result, "no pulley " + device.pulley ); }
    if( false == findLever( catalog, device, result, parts ) ) { return false; }
    if( false == findSecondLever( catalog, device, result, parts ) ) { return false; }
    result.cascade = parts.cascade;
    parts.series = false == device.small_pulley.empty();
    parts.rodName = parts.type.rod.empty() ? device.rod : parts.type.rod;
    auto const found { catalog.part_lengths().find( parts.rodName ) };
    parts.rodLength = found != catalog.part_lengths().end() ? found->second : parts.table->rod;
    return true;
}

// położenie rolki ruchomej (b) i spodu ciężarów (s), oś rolek nad główką szyny (height)
struct Travel {
    double b { 0.0 };
    double s { 0.0 };
    double height { 0.0 };
};

// położenie z tablicy, trwałe wydłużenie sieci przesuwa rolkę do konstrukcji (ciężary 4 razy więcej)
Travel tableTravel( DeviceParts const &parts, tensioner_input const &input, tensioner_result &result ) {
    auto const &table { *parts.table };
    Travel position;
    if( false == table.lookup( input.temperature, input.distance, position.b, position.s ) ) {
        result.warnings.push_back( "temperature or distance outside table " + table.name + ", taken from its edge" );
    }
    position.b -= input.elongation;
    position.s -= 4.0 * input.elongation;
    // pręt innej długości niż w tablicy: spód ciężarów niżej o różnicę (uwaga 3 na karcie 0011-1), góra pręta na tej samej linie
    position.s -= parts.rodLength - table.rod;
    // urządzenie wyżej albo niżej na konstrukcji niż w tablicy: lina ta sama, ciężary przesunięte o tyle samo
    position.height = input.height > 0.0 ? input.height : table.height;
    position.s += position.height - table.height;
    return position;
}

// zawieszone ciężary, od dołu
struct WeightStack {
    std::vector<tensioner_weight const *> weights;
    double mass { 0.0 };
};

// stos ciężarów od dołu, brakujące z góry
bool stackWeights( tensioner_catalog const &catalog, tensioner_type const &type, tensioner_input const &input, tensioner_result &result, WeightStack &hung ) {
    auto &stack { hung.weights };
    for( auto const &[ name, count ] : type.stack ) {
        auto const *weight { catalog.weight( name ) };
        if( weight == nullptr ) { return fail( result, "no weight " + name ); }
        for( int k = 0; k < count; ++k ) { stack.push_back( weight ); }
    }
    double fullmass { 0.0 };
    for( auto const *weight : stack ) { fullmass += weight->mass; }
    for( int k = 0; k < input.missing && false == stack.empty(); ++k ) { stack.pop_back(); }
    double mass { 0.0 };
    double stackheight { 0.0 };
    for( auto const *weight : stack ) { mass += weight->mass; stackheight += weight->height; }
    result.weights = static_cast<int>( stack.size() );
    result.stack_height = stackheight;
    result.tension = 4.0 * mass * input.gravity;
    result.nominal_tension = 4.0 * fullmass * input.gravity;
    hung.mass = mass;
    return true;
}

// podział naciągu dźwignią: momenty względem osi; część naciągu na otworze liny
double shareOf( LeverHoles const &holes ) {
    auto const arm_m { std::abs( holes.messenger->first - holes.axis->first ) };
    auto const arm_c { std::abs( holes.contact->first - holes.axis->first ) };
    return arm_m + arm_c > 1e-9 ? arm_c / ( arm_m + arm_c ) : 0.5;
}

// części naciągu całej sieci: pierwsza lina, druga lina (szeregowo), przewody. Przesunięcia końców drutów przenoszą się na oś
// pierwszej dźwigni z tymi samymi wagami (dźwignia sztywna: oś = część·przesunięcie liny + reszta·przesunięcie drugiej strony)
struct Shares {
    double messenger { 0.0 };       // część naciągu na otworze liny pierwszej dźwigni
    double secondLever { 0.0 };     // i drugiej
    double first { 0.0 };
    double second { 0.0 };
    double wires { 0.0 };
    double rope { 0.0 };
};

double messengerShareOf( DeviceParts const &parts ) {
    if( false == parts.only ) { return shareOf( parts.holes ); }
    return parts.onlyMessenger ? 1.0 : 0.0;
}

Shares sharesOf( DeviceParts const &parts ) {
    Shares share;
    share.messenger = messengerShareOf( parts );
    share.secondLever = parts.cascade ? shareOf( parts.secondHoles ) : 0.0;
    share.first = share.messenger;
    share.second = parts.cascade ? ( 1.0 - share.messenger ) * share.secondLever : 0.0;
    share.wires = 1.0 - share.first - share.second;
    share.rope = share.first + share.second;
    return share;
}

// nadmiar długości zwisu przy mniejszym naciągu: liny i przewodów
struct SagShift {
    double messenger { 0.0 };
    double contact { 0.0 };
};

SagShift sagShiftOf( tensioner_input const &input, tensioner_result const &result, Shares const &share, double const run ) {
    auto const messenger0 { result.nominal_tension * share.rope };
    auto const messenger { result.tension * share.rope };
    auto const contact { result.tension * share.wires };
    SagShift shift;
    if( input.load > 0.0 && input.span > 0.0 && messenger0 > 0.0 && messenger + contact > 0.0 ) {
        auto const sag0 { input.load * input.span * input.span / ( 8.0 * messenger0 ) };
        auto const sagmessenger { sag0 * ( messenger0 + contact ) / ( messenger + contact ) };
        auto const sagcontact { sag0 * ( messenger0 - messenger ) / ( messenger + contact ) };
        auto const spans { run / input.span };
        shift.messenger = spans * 8.0 / ( 3.0 * input.span ) * ( sagmessenger * sagmessenger - sag0 * sag0 );
        shift.contact = spans * 8.0 / ( 3.0 * input.span ) * sagcontact * sagcontact;
    }
    return shift;
}

// mniejszy naciąg niż w tablicy: sieć krótsza o wydłużenie sprężyste od różnicy naciągów i o nadmiar długości zwisu.
// Wieszaki trzymają przewody pod liną, więc dodatkowy zwis jest wspólny i niesie go naciąg liny i przewodów razem:
// lina zwisa f0·(Hm0 + Hc)/(Hm + Hc), przewody (prosto przy pełnym naciągu) f0·(Hm0 − Hm)/(Hm + Hc), gdzie
// f0 = w·a²/(8·Hm0); nadmiar długości zwisu w przęśle 8·f²/(3·a), przęseł distance/a. Dwie liny szeregowo: każda ma połowę
// sztywności i swoją część naciągu
void shortenForLostTension( DeviceParts const &parts, Shares const &share, tensioner_input const &input, double const mass, tensioner_result &result, Travel &position ) {
    if( auto const lighter { mass > 0.0 && result.tension < result.nominal_tension && ( input.messenger_stiffness > 0.0 || input.contact_stiffness > 0.0 ) };
        false == lighter ) { return; }
    auto const run { std::max( 0.0, input.distance ) };
    auto const drop { result.nominal_tension - result.tension };
    auto const sag { sagShiftOf( input, result, share, run ) };
    // przesunięcie końca jednej grupy drutów o części Part naciągu i sztywności Stiffness
    auto const shift = [ drop, run ]( double const Part, double const Stiffness, double const Sag ) {
        return Part * ( ( Stiffness > 0.0 ? Part * drop * run / Stiffness : 0.0 ) + Sag );
    };
    if( parts.cascade ) {
        result.shortening = shift( share.first, 0.5 * input.messenger_stiffness, sag.messenger ) + shift( share.second, 0.5 * input.messenger_stiffness, sag.messenger );
    }
    else {
        result.shortening = shift( share.first, input.messenger_stiffness, sag.messenger );
    }
    result.shortening += shift( share.wires, input.contact_stiffness, sag.contact );
    position.b += result.shortening;
    position.s += 4.0 * result.shortening;
}

// ciężary nie zejdą niżej niż grunt: lina nie puści rolki bliżej konstrukcji, sieć traci naciąg
void restOnGround( tensioner_input const &input, tensioner_result &result, Travel &position ) {
    if( position.s < input.ground ) {
        position.b += ( input.ground - position.s ) / 4.0;
        position.s = input.ground;
        result.grounded = true;
        result.tension = 0.0;
        result.warnings.emplace_back( "the weights rest on the ground: the network has no tension from the device" );
    }
    result.b = position.b;
    result.s = position.s;

    result.height = position.height;
}

// rolka stała na uchwytach od czoła konstrukcji, rolka ruchoma w b
void placeMountBrackets( Mounting const &site, tensioner_device const &device, double const height ) {
    auto const bracketsfrom { site.result.parts.size() };
    if( auto const *brackets { site.brackets }; brackets != nullptr ) {
        // dwa uchwyty wokół 4450: górny za mount_top, dolny odwrócony za mount_bottom
        vec const top { 0.0, 0.0, height - device.mount_rise + device.pivot_top + brackets->hole_drop };
        vec const bottom { 0.0, 0.0, height - device.mount_rise - device.pivot_bottom - brackets->hole_drop };
        site.front( "bracket_top", brackets->top_front, top, false );
        site.back( "bracket_top.back", brackets->top_back, top, false );
        site.front( "bracket_bottom", brackets->top_front, bottom, true );
        site.back( "bracket_bottom.back", brackets->top_back, bottom, true );
    }
    site.frame.fix( site.result.parts, bracketsfrom );
}

// rolki: osie i promienie biegu liny
struct Pulleys {
    tensioner_pulley const *smallPulley { nullptr };
    vec fixedAxle;
    vec fixedSmall;
    vec movingAxle;
    vec movingBig;
    double radius { 0.0 };
    double smallRadius { 0.0 };
};

// krążek obrócony o angle wokół swojej osi
void placeSpun( tensioner_result &result, std::string const &role, std::string const &part, vec const &axle, double const angle ) {
    auto placement { placed( role, part, axle ) };
    auto const c { std::cos( angle ) };
    auto const s { std::sin( angle ) };
    set_rotation( placement, vec { c, 0.0, -s }, vec { 0.0, 1.0, 0.0 }, vec { s, 0.0, c } );
    result.parts.push_back( placement );
}

// o ile rolka ruchoma odjechała od położenia przy +10 °C (bez wydłużenia)
double travelFromTable( tensioner_table const &table, tensioner_input const &input, double const b ) {
    double b0 { b };
    double s0 { 0.0 };
    table.lookup( 10.0, input.distance, b0, s0 );
    return b - b0;
}

void placeSeriesPulleys( tensioner_device const &device, DeviceParts const &parts, Pulleys const &wheels, double const travel, tensioner_result &result ) {
    // lina przechodzi: mała ruchoma d, mała stała 2d, duża ruchoma 3d, duża stała 4d
    result.turn_moving_a = travel / wheels.smallRadius;
    result.turn_fixed_a = 2.0 * travel / wheels.smallRadius;
    result.turn_moving_b = 3.0 * travel / wheels.radius;
    result.turn_fixed_b = 4.0 * travel / wheels.radius;
    placeSpun( result, "pulley_fixed", parts.pulley->name, wheels.fixedAxle, result.turn_fixed_b );
    placeSpun( result, "pulley_fixed_small", wheels.smallPulley->name, wheels.fixedSmall, result.turn_fixed_a );
    placeSpun( result, "pulley_moving", wheels.smallPulley->name, wheels.movingAxle, result.turn_moving_a );
    placeSpun( result, "pulley_moving_big", parts.pulley->name, wheels.movingBig, result.turn_moving_b );
    if( false == device.fixed_holder.empty() ) { result.parts.push_back( placed_along( "holder_fixed", device.fixed_holder, wheels.fixedAxle, outward ) ); }
}

// krążki obracają się o linę przewiniętą od położenia przy +10 °C (bez wydłużenia). Przy przesunięciu rolki ruchomej
// o d lina przechodzi kolejno: ruchoma A d, stała A 2d, ruchoma B 3d, stała B 4d (tyle jadą ciężary); wszystkie
// krążki obracają się w tę samą stronę: przy rolce oddalającej się od konstrukcji lina cofa się w stronę zaczepu,
// co w płaszczyźnie X-Z jest obrotem wokół +Y (Z w stronę X)
void placeParallelPulleys( tensioner_pulley const &pulley, Pulleys const &wheels, double const travel, tensioner_result &result ) {
    auto const radius { wheels.radius };
    auto const turn = [ travel, radius ]( double const Times ) { return Times * travel / radius; };
    auto const twin { pulley.grooves >= 2 && false == pulley.sheave.empty() };
    result.turn_moving_a = turn( 1.0 );
    result.turn_fixed_a = turn( 2.0 );
    result.turn_moving_b = turn( pulley.grooves >= 2 ? 3.0 : 1.0 );
    result.turn_fixed_b = turn( pulley.grooves >= 2 ? 4.0 : 2.0 );
    placeSpun( result, "pulley_fixed", pulley.name, wheels.fixedAxle, result.turn_fixed_a );
    placeSpun( result, "pulley_moving", pulley.name, wheels.movingAxle, result.turn_moving_a );
    if( twin ) {
        placeSpun( result, "sheave_fixed", pulley.sheave, wheels.fixedAxle, result.turn_fixed_b );
        placeSpun( result, "sheave_moving", pulley.sheave, wheels.movingAxle, result.turn_moving_b );
    }
}

bool placePulleys( tensioner_catalog const &catalog, tensioner_device const &device, DeviceParts const &parts, Mounting const &site, Travel const &position, Pulleys &wheels ) {
    auto &result { site.result };
    auto const b { position.b };
    auto const height { position.height };
    auto const series { parts.series };
    // przegub 4450 w otworach uchwytów (przy konstrukcji), dalej urządzenie w stronę drutów
    // uchwyt z otworem rolki nad zerem (5040) zaczyna się niżej, rolka zostaje na wysokości z tablicy
    wheels.fixedAxle = place_chain( device.mount, "mount", site.frame.onStructure( vec { site.pivotx, 0.0, height - device.mount_rise } ), outward, result ) + vec { 0.0, 0.0, device.mount_rise };
    // rolki szeregowe: b to oś dużej ruchomej (skrajnej), uchwyt dźwigni zaczyna się na małej ruchomej
    wheels.smallPulley = series ? catalog.pulley( device.small_pulley ) : nullptr;
    if( series && wheels.smallPulley == nullptr ) { return fail( result, "no pulley " + device.small_pulley ); }
    wheels.movingAxle = vec { series ? b - device.small_spacing : b, 0.0, height };
    wheels.movingBig = vec { b, 0.0, height };
    wheels.fixedSmall = wheels.fixedAxle + outward * device.small_spacing;
    wheels.radius = 0.5 * parts.pulley->diameter + 0.5 * device.rope_diameter;
    wheels.smallRadius = series ? 0.5 * wheels.smallPulley->diameter + 0.5 * device.rope_diameter : wheels.radius;
    if( series ? wheels.movingAxle.x - wheels.fixedSmall.x < 2.0 * wheels.smallRadius : wheels.movingAxle.x - wheels.fixedAxle.x < 2.0 * wheels.radius ) {
        result.warnings.emplace_back( "the pulleys overlap: the network pulled the moving one to the structure" );
    }
    auto const travel { travelFromTable( *parts.table, site.input, b ) };
    if( series ) { placeSeriesPulleys( device, parts, wheels, travel, result ); }
    else { placeParallelPulleys( *parts.pulley, wheels, travel, result ); }
    return true;
}

void shareTension( Shares const &share, tensioner_result &result ) {
    result.messenger_tensions[ 0 ] = result.tension * share.first;
    result.messenger_tensions[ 1 ] = result.tension * share.second;
    result.messenger_tension = result.tension * share.rope;
    result.contact_tension = result.tension - result.messenger_tension;
}

// wypadkowa w płaszczyźnie X-Z; dźwignia nie przechyla się dalej niż do 45 stopni (dziwny cel - zostaje bliżej pionu)
bool flatPull( vec const &resultant, vec &pull ) {
    vec const flat { resultant.x, 0.0, resultant.z };
    if( length( flat ) < 1e-9 || flat.x < std::abs( flat.z ) ) { return false; }
    pull = unit( flat );
    return true;
}

// dźwignia: otwór osi na końcu uchwytu od rolki ruchomej; przy otworze liny niżej niż otwór przewodów odwrócona.
// Dźwignia na sworzniu staje prostopadle do wypadkowej sił z obu łańcuchów, a uchwyt 4440 idzie wzdłuż tej
// wypadkowej (pochylenie tylko w płaszczyźnie X-Z urządzenia; łańcuchy celują dalej w 3D). Otwory zależą od
// pochylenia, a pochylenie od kierunków z otworów, więc kilka przybliżeń (cel daleko - zbiega się od razu)
struct Levers {
    LeverHoles holes;
    LeverHoles secondHoles;
    bool cascade;
    vec movingAxle;
    double sign;
    double holderLength;
    // druga dźwignia (szeregowo): oś na końcu łańcucha "cascade" z otworu przewodów pierwszej, wzdłuż wypadkowej drugiej
    double secondSign;
    double cascadeLength;
    vec pull { outward };                       // kierunek uchwytu i wypadkowej, w płaszczyźnie X-Z
    // oś dźwigni i jej osie: across = wzdłuż pull, upward = wzdłuż dźwigni
    vec axisPoint;
    vec across;
    vec upward;
    vec secondPull { outward };
    vec secondAxisPoint;

    void leverFrame() {
        axisPoint = movingAxle + pull * holderLength;
        across = pull;
        upward = vec { -pull.z, 0.0, pull.x };
    }
    vec holePoint( Hole const &hole ) const {
        return axisPoint + across * ( sign * ( hole.second - holes.axis->second ) ) + upward * ( sign * ( hole.first - holes.axis->first ) );
    }
    vec secondHole( Hole const &hole ) const {
        vec const up { -secondPull.z, 0.0, secondPull.x };
        return secondAxisPoint + secondPull * ( secondSign * ( hole.second - secondHoles.axis->second ) ) + up * ( secondSign * ( hole.first - secondHoles.axis->first ) );
    }
    void secondFrame() { if( cascade ) { secondAxisPoint = holePoint( *holes.contact ) + secondPull * cascadeLength; } }
    // kierunek, w którym przewody (albo druga dźwignia) ciągną pierwszą
    vec contactWay( tensioner_input const &input, Shares const &share ) {
        bool tooShort { false };
        if( false == cascade ) { return aim( input, holePoint( *holes.contact ), input.contact_target.data(), tooShort ); }
        // druga dźwignia ciągnie pierwszą wzdłuż swojej wypadkowej
        auto const wm2 { aim( input, secondHole( *secondHoles.messenger ), input.messenger_target.data(), tooShort ) };
        auto const wc2 { aim( input, secondHole( *secondHoles.contact ), input.contact_target.data(), tooShort ) };
        flatPull( wm2 * share.secondLever + wc2 * ( 1.0 - share.secondLever ), secondPull );
        return secondPull;
    }
    // jedno przybliżenie pochylenia; false, gdy następne nic już nie zmieni
    bool tilt( tensioner_input const &input, Shares const &share, int const pass ) {
        bool tooShort { false };
        auto const previous { pull };
        auto const wm { aim( input, holePoint( *holes.messenger ), input.messenger_target.data(), tooShort ) };
        if( auto const wc { contactWay( input, share ) };
            false == flatPull( wm * share.messenger + wc * ( 1.0 - share.messenger ), pull ) ) { return false; }
        leverFrame();
        secondFrame();
        return false == ( length( pull - previous ) < 1e-6 && pass > 0 );
    }
};

Levers leversOf( tensioner_device const &device, DeviceParts const &parts, Pulleys const &wheels ) {
    auto const flipped { parts.holes.messenger->first < parts.holes.contact->first };
    auto const secondsign { parts.cascade && parts.secondHoles.messenger->first < parts.secondHoles.contact->first ? -1.0 : 1.0 };
    Levers levers { parts.holes, parts.secondHoles, parts.cascade, wheels.movingAxle, flipped ? -1.0 : 1.0, lengthOf( device.holder ), secondsign, lengthOf( device.cascade ) };
    levers.leverFrame();
    levers.secondFrame();
    return levers;
}

void tiltLevers( Levers &levers, tensioner_input const &input, Shares const &share ) {
    if( false == input.aimed ) { return; }
    int pass { 0 };
    while( pass < 6 && levers.tilt( input, share, pass ) ) { ++pass; }
}

void placeHolder( tensioner_device const &device, bool const series, vec const &movingAxle, vec const &pull, tensioner_result &result ) {
    auto const from { result.parts.size() };
    place_chain( device.holder, "holder", movingAxle, pull, result );
    // rolki szeregowe: uchwyt 4440-5 odwrócony tyłem na przód względem uchwytu rolki stałej (Jan 2026-10-25) - obrót o 180
    // stopni wokół jego długiej osi
    if( false == series ) { return; }
    for( auto k { from }; k < result.parts.size(); ++k ) { turnAboutLongAxis( result.parts[ k ] ); }
}

// zabezpieczenie rolek szeregowych: ramiona z osi małych rolek pochylone tak, żeby ich końce dzielił drążek
void placeSeriesSafety( tensioner_device const &device, Pulleys const &wheels, double const height, tensioner_result &result ) {
    auto const offset { 0.5 * ( ( wheels.movingAxle.x - wheels.fixedSmall.x ) - device.series_bar_length ) };
    if( std::abs( offset ) < device.series_arm ) {
        auto const drop { std::sqrt( device.series_arm * device.series_arm - offset * offset ) };
        for( auto const side : { -1.0, 1.0 } ) {
            vec const aside { 0.0, side * device.safety_offset, 0.0 };
            auto const a { wheels.fixedSmall + aside };
            auto const b { wheels.movingAxle + aside };
            vec const lowa { a.x + offset, a.y, height - drop };
            vec const lowb { b.x - offset, b.y, height - drop };
            auto const role { std::string( side < 0.0 ? "safety_a" : "safety_b" ) };
            result.parts.push_back( placed_along( role + ".fixed", device.series_arm_fixed, a, lowa - a ) );
            result.parts.push_back( placed_along( role + ".moving", device.series_arm_moving, b, lowb - b ) );
            if( false == device.series_bar.empty() ) { result.parts.push_back( placed_along( role + ".bar", device.series_bar, lowa, lowb - lowa ) ); }
        }
    }
    else { result.warnings.emplace_back( "the pulleys are further apart than the safety arms reach" ); }
}

// zabezpieczenie: ramiona z osi obu rolek do wspólnej dolnej śruby, para po obu stronach rolek
void placeSafety( tensioner_device const &device, Pulleys const &wheels, double const height, tensioner_result &result ) {
    auto const half { 0.5 * ( wheels.movingAxle.x - wheels.fixedAxle.x ) };
    if( half < device.safety_arm ) {
        auto const drop { std::sqrt( device.safety_arm * device.safety_arm - half * half ) };
        for( auto const side : { -1.0, 1.0 } ) {
            vec const offset { 0.0, side * device.safety_offset, 0.0 };
            vec const bolt { wheels.fixedAxle.x + half, offset.y, height - drop };
            auto const role { std::string( side < 0.0 ? "safety_a" : "safety_b" ) };
            result.parts.push_back( placed_along( role + ".fixed", device.safety_fixed, wheels.fixedAxle + offset, bolt - ( wheels.fixedAxle + offset ) ) );
            result.parts.push_back( placed_along( role + ".moving", device.safety_moving, wheels.movingAxle + offset, bolt - ( wheels.movingAxle + offset ) ) );
        }
    }
    else { result.warnings.emplace_back( "the pulleys are further apart than the safety arms reach" ); }
}

// model dźwigni (Jan): zero w otworze osi II, otwory na drutach odsunięte w -X modelu, czyli w stronę drutów;
// -X modelu idzie więc w stronę drutów (obrót o 180 stopni wokół pionu), odwrócona dodatkowo o 180 wokół Y;
// przechylona razem z układem across/upward
void placeLevers( tensioner_device const &device, DeviceParts const &parts, Levers const &levers, tensioner_result &result ) {
    if( false == parts.only ) {
        auto placement { placed( "lever", parts.lever->name, levers.holePoint( { 0.0, 0.0 } ) ) };
        set_rotation( placement, levers.across * -levers.sign, vec { 0.0, -1.0, 0.0 }, levers.upward * levers.sign );
        result.parts.push_back( placement );
    }
    if( parts.cascade ) {
        auto const &secondpull { levers.secondPull };
        place_chain( device.cascade, "cascade", levers.holePoint( *parts.holes.contact ), secondpull, result );
        auto placement { placed( "lever2", parts.secondLever->name, levers.secondHole( { 0.0, 0.0 } ) ) };
        set_rotation( placement, secondpull * -levers.secondSign, vec { 0.0, -1.0, 0.0 }, vec { -secondpull.z, 0.0, secondpull.x } * levers.secondSign );
        result.parts.push_back( placement );
    }
}

// łańcuchy od otworów dźwigni do drutów
struct WireChains {
    tensioner_device const &device;
    DeviceParts const &parts;
    Levers const &levers;
    Mounting &site;
    // druga (dolna) lina nośna celuje o odstęp lin niżej niż pierwsza
    std::array<double, 3> lowerTarget;

    std::string const &messengerClamp() const { return parts.type.messenger_clamp.empty() ? device.messenger_clamp.name : parts.type.messenger_clamp; }
    // lina nośna z otworu dźwigni do uchwytu krańcowego; role: messenger albo messenger2
    void ropeChain( vec const &start, std::vector<tensioner_link> const &links, std::string const &role, double *ending, double const *target ) const {
        auto const way { site.aimed( start, target ) };
        auto end { place_chain( links, role, start, way, site.result ) };
        if( auto const &clamp { messengerClamp() }; false == clamp.empty() ) {
            site.result.parts.push_back( placed_along( role + "_clamp", clamp, end, way ) );
            end = end + way * device.messenger_clamp.length;
        }
        ending[ 0 ] = end.x;
        ending[ 1 ] = end.y;
        ending[ 2 ] = end.z;
    }
    // dwie liny z jednego urządzenia (sieć 32: dźwignia równoramienna 6403, 35: wyrównywacz 4410): jedna nad drugą
    void twinRopes() const {
        auto &result { site.result };
        auto const start { levers.holePoint( *parts.holes.messenger ) };
        auto const way { site.aimed( start, site.input.messenger_target.data() ) };
        auto end { place_chain( device.messenger, "messenger", start, way, result ) };
        vec const up { -way.x * way.z, -way.y * way.z, way.x * way.x + way.y * way.y };
        auto const across { unit( up ) };
        auto placement { placed_along( "messenger_equalizer", device.messenger_equalizer.name, end, way ) };
        if( false == device.messenger_equalizer_z ) { set_rotation( placement, way * -1.0, across, cross( way * -1.0, across ) ); }
        result.parts.push_back( placement );
        end = end + way * device.messenger_equalizer.length;
        auto const &clamp { messengerClamp() };
        for( int k = 0; k < 2; ++k ) {
            auto const tag { std::format( "messenger_each.{}", k + 1 ) };
            // każda lina celuje w ostatnie podwieszenie osobno (rozstaw dźwigni 6403 zbiega się w przęśle)
            auto const from { end + across * ( ( k - 0.5 ) * device.messenger_spread ) };
            auto const own { site.aimed( from, k == 1 ? site.input.messenger_target.data() : lowerTarget.data() ) };
            auto at { place_chain( device.messenger_each, tag, from, own, result ) };
            if( false == clamp.empty() ) {
                result.parts.push_back( placed_along( std::format( "messenger_clamp.{}", k + 1 ), clamp, at, own ) );
                at = at + own * device.messenger_clamp.length;
            }
            copyPoint( at, ( k == 1 ? result.messenger_end : result.messenger2_end ).data() );
        }
    }
    // końce przewodów za łańcuchem: za wyrównywaczem każdy przewód osobno
    std::vector<vec> contactStarts( vec end, vec const &way ) const {
        auto const contacts { site.input.contacts };
        std::vector<vec> ends;
        if( contacts >= 2 && false == device.equalizer.name.empty() ) {
            site.result.parts.push_back( placed_along( "equalizer", device.equalizer.name, end, way ) );
            end = end + way * device.equalizer.length;
            // rozstaw przewodów poziomo, w poprzek kierunku łańcucha
            auto const across { unit( vec { -way.y, way.x, 0.0 } ) };
            for( int k = 0; k < contacts; ++k ) {
                auto const offset { ( k - 0.5 * ( contacts - 1 ) ) * device.equalizer_spread };
                ends.push_back( end + across * offset );
            }
        }
        else {
            ends.push_back( end );
        }
        return ends;
    }
    void contactChain() const {
        auto const &input { site.input };
        auto &result { site.result };
        auto const cascade { parts.cascade };
        auto const start { cascade ? levers.secondHole( *parts.secondHoles.contact ) : levers.holePoint( *parts.holes.contact ) };
        auto const way { site.aimed( start, input.contact_target.data() ) };
        auto const &links { input.old_contact && false == cascade && false == device.contact_old.empty() ? device.contact_old : device.contact };
        auto const ends { contactStarts( place_chain( links, "contact", start, way, result ), way ) };
        auto const &clamp { input.old_fittings && false == device.contact_clamp_old.name.empty() ? device.contact_clamp_old : device.contact_clamp };
        for( std::size_t k = 0; k < ends.size(); ++k ) {
            auto at { ends[ k ] };
            if( false == clamp.name.empty() ) {
                result.parts.push_back( placed_along( std::format( "contact_clamp.{}", k + 1 ), clamp.name, at, way ) );
                at = at + way * clamp.length;
            }
            result.contact_ends.push_back( { at.x, at.y, at.z } );
        }
    }
    void place() const {
        auto const &input { site.input };
        auto &result { site.result };
        auto const only { parts.only };
        auto const onlymessenger { parts.onlyMessenger };
        auto const cascade { parts.cascade };
        // izolatory rolkowe tylko w zwykłym złożeniu (szeregowo izolator jest w łańcuchu do drugiej dźwigni)
        if( only && onlymessenger && input.messengers >= 2 && false == device.messenger_equalizer.name.empty() ) {
            twinRopes();
        }
        else if( false == only || onlymessenger ) {
            auto const old { input.old_messenger && false == cascade && false == device.messenger_old.empty() };
            ropeChain( levers.holePoint( *parts.holes.messenger ), old ? device.messenger_old : device.messenger, "messenger", result.messenger_end.data(), input.messenger_target.data() );
        }
        if( cascade ) { ropeChain( levers.secondHole( *parts.secondHoles.messenger ), device.messenger2, "messenger2", result.messenger2_end.data(), lowerTarget.data() ); }
        if( false == only || false == onlymessenger ) { contactChain(); }
    }
};

void ropePoint( tensioner_result &result, vec const &p ) { result.rope.push_back( { p.x, p.y, p.z } ); }

// łuk liny wokół rolki, w płaszczyźnie y
void ropeArc( tensioner_result &result, vec const &center, double const y, double const radius, double const from, double const to ) {
    // kąt w płaszczyźnie X-Z od +X w stronę +Z; punkty co najwyżej co 5 stopni (gładka rura liny), bez pierwszego
    auto const steps { std::max( 1, static_cast<int>( std::ceil( std::abs( to - from ) / ( kPi / 36.0 ) - 1e-9 ) ) ) };
    for( int k = 1; k <= steps; ++k ) {
        auto const angle { from + ( to - from ) * k / steps };
        ropePoint( result, vec { center.x + radius * std::cos( angle ), y, center.z + radius * std::sin( angle ) } );
    }
}

// zaczep na uchwycie stałym, ukośnie pod małą ruchomą, wokół niej w górę, górą do małej stałej, wokół niej w dół,
// dołem do dużej ruchomej, wokół niej w górę, górą do dużej stałej i z jej lewej strony w dół
void seriesRope( tensioner_device const &device, Pulleys const &wheels, double const height, tensioner_result &result ) {
    auto const radius { wheels.radius };
    auto const smallradius { wheels.smallRadius };
    ropePoint( result, vec { wheels.fixedAxle.x + device.dead_end, 0.0, height } );
    ropePoint( result, vec { wheels.movingAxle.x, 0.0, height - smallradius } );
    ropeArc( result, wheels.movingAxle, 0.0, smallradius, -0.5 * kPi, 0.5 * kPi );
    ropePoint( result, vec { wheels.fixedSmall.x, 0.0, height + smallradius } );
    ropeArc( result, wheels.fixedSmall, 0.0, smallradius, 0.5 * kPi, 1.5 * kPi );
    ropePoint( result, vec { wheels.movingBig.x, 0.0, height - radius } );
    ropeArc( result, wheels.movingBig, 0.0, radius, -0.5 * kPi, 0.5 * kPi );
    ropePoint( result, vec { wheels.fixedAxle.x, 0.0, height + radius } );
    ropeArc( result, wheels.fixedAxle, 0.0, radius, 0.5 * kPi, kPi );
}

// lina: koniec przy rolce stałej (dołem), żyły między rowkami A i B, wolny koniec z rolki stałej w dół
void parallelRope( Pulleys const &wheels, double const height, double const groove, tensioner_result &result ) {
    auto const radius { wheels.radius };
    double const ya { -groove };
    double const yb { groove };
    ropePoint( result, vec { wheels.fixedAxle.x, 0.0, height - radius } );
    ropePoint( result, vec { wheels.movingAxle.x, ya, height - radius } );
    ropeArc( result, wheels.movingAxle, ya, radius, -0.5 * kPi, 0.5 * kPi );
    ropePoint( result, vec { wheels.fixedAxle.x, ya, height + radius } );
    ropeArc( result, wheels.fixedAxle, ya, radius, 0.5 * kPi, 1.5 * kPi );
    ropePoint( result, vec { wheels.movingAxle.x, yb, height - radius } );
    ropeArc( result, wheels.movingAxle, yb, radius, -0.5 * kPi, 0.5 * kPi );
    ropePoint( result, vec { wheels.fixedAxle.x, yb, height + radius } );
    ropeArc( result, wheels.fixedAxle, yb, radius, 0.5 * kPi, kPi );
}

// oś stosu: pod rolką stałą; z prowadnicą na uchwytach ustawia ją pierścień jeżdżący po osi prowadnicy (mount 5070 w hole_1
// uchwytu, Jan 2026-10-24) - lina schodzi z rolki lekko ukośnie
struct Column {
    vec toward;                 // od osi stosu do prowadnicy
    bool onBrackets { false };
    bool onFrame { false };
    double x { 0.0 };
    double y { 0.0 };
};

vec guideAxisOf( tensioner_device const &device, tensioner_device::bracket_set const *brackets, Column const &axis ) {
    if( axis.onFrame ) { return vec { brackets->hole_out + device.frame_length, device.frame_y, 0.0 }; }
    if( axis.onBrackets ) { return vec { brackets->hole_out, 0.0, 0.0 } - axis.toward * device.guide_mount; }
    return vec {};
}

Column columnOf( tensioner_device const &device, tensioner_device::bracket_set const *brackets, Pulleys const &wheels, double const yb ) {
    auto const turn { device.ring_turn * kPi / 180.0 };
    Column axis;
    axis.toward = vec { -std::cos( turn ), std::sin( turn ), 0.0 };
    axis.onBrackets = brackets != nullptr && false == device.guide.empty() && false == device.ring.empty();
    axis.onFrame = axis.onBrackets && false == device.frame.empty();
    // na ramie 5090: prowadnica w otworze ramy, stos pod liną (Y 0) o ramię pierścienia od prowadnicy, przy konstrukcji albo dalej;
    // pierścień obrócony w stronę prowadnicy (Jan 2026-10-24)
    if( axis.onFrame ) {
        auto const offset { std::max( 0.0, device.ring_arm * device.ring_arm - device.frame_y * device.frame_y ) };
        vec const guide { brackets->hole_out + device.frame_length, device.frame_y, 0.0 };
        vec const stack { guide.x + device.frame_side * std::sqrt( offset ), 0.0, 0.0 };
        axis.toward = unit( vec { guide.x - stack.x, guide.y - stack.y, 0.0 } );
    }
    auto const guideaxis { guideAxisOf( device, brackets, axis ) };
    // z prowadnicą stos liczony w układzie konstrukcji (fix na końcu), bez niej - pod rolką, w układzie urządzenia
    axis.x = axis.onBrackets ? guideaxis.x - axis.toward.x * device.ring_arm : wheels.fixedAxle.x - wheels.radius;
    axis.y = axis.onBrackets ? guideaxis.y - axis.toward.y * device.ring_arm : yb;
    return axis;
}

// model ciężaru w kolorze color
std::string weightModel( tensioner_weight const &weight, std::string const &color ) {
    if( weight.model.empty() ) { return weight.name; }
    auto number { tensioner_color( color ) };
    if( number == 0 ) { number = 2; }
    number += weight.offset;
    return std::format( "{}-{}{}", weight.model, number < 10 ? "0" : "", number );
}

// ciężary na pręcie od bottom w górę; zwraca wierzch stosu
double placeWeights( WeightStack const &hung, tensioner_input const &input, Column const &axis, double const bottom, tensioner_result &result ) {
    auto const &stack { hung.weights };
    auto z { bottom };
    int index { 0 };
    int turns { 0 }; // ciężary już leżące na pręcie (każdy kolejny obrócony o "turn" swojego rodzaju)
    for( auto const *weight : stack ) {
        ++index;
        auto const top { index == static_cast<int>( stack.size() ) };
        auto const &color { top && false == input.top_color.empty() ? input.top_color : input.color };
        auto placement { placed( std::format( "weight.{}", index ), weightModel( *weight, color ), vec { axis.x, axis.y, z } ) };
        auto const angle { weight->turn * ( turns++ ) * kPi / 180.0 };
        set_rotation( placement, vec { std::cos( angle ), std::sin( angle ), 0.0 }, vec { -std::sin( angle ), std::cos( angle ), 0.0 }, vec { 0.0, 0.0, 1.0 } );
        result.parts.push_back( placement );
        z += weight->height;
    }
    return z;
}

// pierścień prowadzący na stosie, prowadnica w osi jego przesuwu, w stronę konstrukcji
// obrót wokół osi stosu: -X modelu (w stronę prowadnicy) idzie w kierunku toward
tensioner_placement turnedToGuide( vec const &toward, std::string const &role, std::string const &part, vec const &at ) {
    auto placement { placed( role, part, at ) };
    set_rotation( placement, toward * -1.0, vec { -toward.y, toward.x, 0.0 } * -1.0, vec { 0.0, 0.0, 1.0 } );
    return placement;
}

// na ramach 5090: ramy w otworach uchwytów (środek słupa), stawia je i ich uchwyty jedno z dwóch urządzeń (owner)
void placeFrames( tensioner_device const &device, tensioner_device::bracket_set const &brackets, tensioner_result &result ) {
    for( auto const z : { result.guide_mount[ 2 ], result.guide_end[ 2 ] } ) {
        auto const low { z == result.guide_mount[ 2 ] };
        auto placement { placed_along( low ? "frame_low" : "frame_high", device.frame, vec { brackets.hole_out, 0.0, z }, outward ) };
        // dolna rama odwrócona o 180 stopni wokół swojej długiej osi (Jan 2026-10-25), jak dolny uchwyt
        if( low ) { turnAboutLongAxis( placement ); }
        result.parts.push_back( placement );
    }
}

// uchwyty prowadnicy (karta 33-0455): dolny poz. 2 przy spodzie, górny poz. 1 przy końcu; otwory w mount / end
void placeGuideBrackets( Mounting const &site, double const y ) {
    auto const &brackets { *site.brackets };
    // dolny odwrócony o 180 stopni (karta 33-0455): otwór nad zerem
    vec const low { 0.0, y, site.result.guide_mount[ 2 ] - brackets.hole_drop };
    vec const high { 0.0, y, site.result.guide_end[ 2 ] + brackets.hole_drop };
    site.front( "bracket_guide_low", brackets.bottom_front, low, true );
    site.back( "bracket_guide_low.back", brackets.bottom_back, low, true );
    site.front( "bracket_guide_high", brackets.top_front, high, false );
    site.back( "bracket_guide_high.back", brackets.top_back, high, false );
}

void placeGuide( tensioner_device const &device, Mounting const &site, Column const &axis, double const ringz ) {
    auto &result { site.result };
    auto const guide { vec { axis.x, axis.y, device.guide_bottom } + axis.toward * ( device.ring.empty() ? 0.0 : device.ring_arm ) };
    result.parts.push_back( turnedToGuide( axis.toward, "guide", device.guide, guide ) );
    result.has_guide = true;
    auto const at { guide + axis.toward * device.guide_mount };
    copyPoint( at, result.guide_mount.data() );
    copyPoint( at, result.guide_end.data() );
    result.guide_end[ 2 ] += device.guide_length;
    if( at.x < 0.0 ) { result.warnings.emplace_back( "the guide mounts are behind the face of the structure" ); }
    if( axis.onFrame && device.frame_owner ) { placeFrames( device, *site.brackets, result ); }
    if( false == axis.onFrame || device.frame_owner ) { placeGuideBrackets( site, axis.onFrame ? 0.0 : at.y ); }
    if( false == device.ring.empty() && ( ringz < device.guide_bottom || ringz > device.guide_bottom + device.guide_length ) ) {
        result.warnings.emplace_back( "the guide ring is off the guide" );
    }
    // mocowania prowadnicy w układzie urządzenia
    for( auto *point : { result.guide_mount.data(), result.guide_end.data() } ) {
        auto const p { site.frame.onStructure( vec { point[ 0 ], point[ 1 ], point[ 2 ] } ) };
        point[ 0 ] = p.x; point[ 1 ] = p.y; point[ 2 ] = p.z;
    }
}

// pręt z ciężarami pod liną, łączniki między liną a prętem
void placeStack( tensioner_device const &device, DeviceParts const &parts, Mounting const &site, Travel const &position, WeightStack const &hung, Column const &axis ) {
    auto &result { site.result };
    auto const s { position.s };
    auto const rodlength { parts.rodLength };
    auto const hangerlength { lengthOf( device.hanger ) };
    vec const ropeend { axis.x, axis.y, s + rodlength + hangerlength };
    if( ropeend.z > position.height - 0.05 ) { result.warnings.emplace_back( "the weights would hang above the pulley: rod or hangers too long for the table" ); }
    ropePoint( result, axis.onBrackets ? site.frame.onStructure( ropeend ) : ropeend );
    auto const stackfrom { result.parts.size() };
    place_chain( device.hanger, "hanger", ropeend, downward, result );
    result.parts.push_back( placed( "rod", parts.rodName, vec { axis.x, axis.y, s } ) );
    auto const z { placeWeights( hung, site.input, axis, s, result ) };
    if( z > s + rodlength ) { result.warnings.emplace_back( "the stack is higher than the rod" ); }
    auto const ringz { device.ring_at < 0.0 ? z : s + std::min( device.ring_at, z - s ) };
    // prowadnica tylko na uchwytach konstrukcji (bez nich nie ma jej gdzie przykręcić) - wtedy też bez pierścienia
    if( false == axis.onBrackets ) { return; }
    result.parts.push_back( turnedToGuide( axis.toward, "ring", device.ring, vec { axis.x, axis.y, ringz } ) );
    placeGuide( device, site, axis, ringz );
    site.frame.fix( result.parts, stackfrom );
}

// urządzenie ciężarowe: rolki na uchwytach konstrukcji, dźwignia z łańcuchami do drutów, lina i stos ciężarów
bool solveWeighted( tensioner_catalog const &catalog, tensioner_device const &device, tensioner_type const &type, tensioner_input const &input, tensioner_result &result ) {
    DeviceParts parts { type };
    if( false == findParts( catalog, device, result, parts ) ) { return false; }
    auto position { tableTravel( parts, input, result ) };
    WeightStack hung;
    if( false == stackWeights( catalog, type, input, result, hung ) ) { return false; }
    auto const share { sharesOf( parts ) };
    shortenForLostTension( parts, share, input, hung.mass, result, position );
    restOnGround( input, result, position );
    auto site { mountingOf( device, input, result ) };
    placeMountBrackets( site, device, position.height );
    Pulleys wheels;
    if( false == placePulleys( catalog, device, parts, site, position, wheels ) ) { return false; }
    shareTension( share, result );
    auto levers { leversOf( device, parts, wheels ) };
    tiltLevers( levers, input, share );
    result.lever_tilt = std::atan2( -levers.pull.z, levers.pull.x );
    placeHolder( device, parts.series, wheels.movingAxle, levers.pull, result );
    if( parts.series && false == device.series_arm_fixed.empty() ) { placeSeriesSafety( device, wheels, position.height, result ); }
    if( false == parts.series && false == device.safety_fixed.empty() ) { placeSafety( device, wheels, position.height, result ); }
    placeLevers( device, parts, levers, result );
    WireChains const chains { device, parts, levers, site, { input.messenger_target[ 0 ], input.messenger_target[ 1 ], input.messenger_target[ 2 ] - input.messenger_stack } };
    chains.place();
    auto const groove { parts.pulley->grooves >= 2 ? 0.25 * parts.pulley->width : 0.0 };
    if( parts.series ) { seriesRope( device, wheels, position.height, result ); }
    else { parallelRope( wheels, position.height, groove, result ); }
    placeStack( device, parts, site, position, hung, columnOf( device, site.brackets, wheels, groove ) );
    return true;
}

} // namespace

bool solve_tensioner( tensioner_catalog const &Catalog, tensioner_device const &Device, tensioner_input const &Input, tensioner_result &Result ) {
    Result = tensioner_result();
    auto const *type { Device.type( Input.type ) };
    if( type == nullptr ) { return fail( Result, std::format( "device {} has no data for network type {}", Device.name, Input.type ) ); }
    if( Device.fixed ) { return solve_fixed( Device, *type, Input, Result ); }
    if( Device.split ) { return solveSplit( Catalog, Device, Input, Result ); }
    return solveWeighted( Catalog, Device, *type, Input, Result );
}

void tensioner_rope_solid( tensioner_result &Result, double const Radius, int const Sides, std::string const &Eye, double const EyeLength, std::vector<tensioner_vertex> &Triangles,
    std::string const &Spacer, double const SpacerLength ) {
    std::vector<vec> points;
    for( auto const &point : Result.rope ) {
        vec const p { point[ 0 ], point[ 1 ], point[ 2 ] };
        if( points.empty() || length( p - points.back() ) > 1e-6 ) { points.push_back( p ); }
    }
    if( points.size() < 2 || Radius <= 0.0 ) { return; }
    // ucha: zaczep ("eye") w skrajnym punkcie liny, zero ucha w stronę liny; rura zaczyna się i kończy w zerze ucha
    if( false == Eye.empty() && EyeLength > 1e-6 ) {
        auto const eye = [ & ]( std::string const &Role, vec const &Joint, vec const &Toward ) {
            auto const z { unit( Toward ) };
            auto const y { side_of( z ) };
            auto placement { placed( Role, Eye, Joint ) };
            // ucho obrócone o 90 stopni wokół liny względem pierwotnego (Jan 2026-10-25): płaszczyzna ucha pionowo
            set_rotation( placement, y, cross( y, z ) * -1.0, z );
            Result.parts.push_back( placement );
        };
        auto const n { points.size() };
        auto const startdir { unit( points[ 1 ] - points[ 0 ] ) };
        auto const enddir { unit( points[ n - 1 ] - points[ n - 2 ] ) };
        auto const start { points[ 0 ] + startdir * std::min( EyeLength, length( points[ 1 ] - points[ 0 ] ) ) };
        auto const end { points[ n - 1 ] - enddir * std::min( EyeLength, length( points[ n - 1 ] - points[ n - 2 ] ) ) };
        eye( "rope_eye.1", start, startdir * -1.0 );
        eye( "rope_eye.2", end, enddir );
        // przekładka ślizgowa na sworzniu ucha przy pręcie: sworzeń wzdłuż X ucha (ucho płaskie w Y-Z modelu), w zaczepie
        if( false == Spacer.empty() ) {
            auto const z { unit( enddir ) };
            auto const pin { side_of( z ) };   // X ucha (obróconego o 90 stopni)
            auto placement { placed( "rope_spacer", Spacer, points[ n - 1 ] - pin * ( 0.5 * SpacerLength ) ) };
            set_rotation( placement, z, cross( pin, z ), pin );
            Result.parts.push_back( placement );
        }
        points.front() = start;
        points.back() = end;
    }
    // pierścienie przekroju w każdym punkcie ścieżki, w płaszczyźnie dwusiecznej sąsiednich odcinków; oś odniesienia
    // przekroju przenoszona z punktu do punktu bez skręcania (rura się nie skręca na łukach)
    auto const count { points.size() };
    auto const sides { std::max( 3, Sides ) };
    std::vector<vec> along( count );
    std::vector<vec> across( count );
    for( std::size_t k = 0; k < count; ++k ) {
        auto const before { k > 0 ? unit( points[ k ] - points[ k - 1 ] ) : vec {} };
        auto const after { k + 1 < count ? unit( points[ k + 1 ] - points[ k ] ) : vec {} };
        if( k == 0 ) { along[ k ] = after; }
        else if( k + 1 == count ) { along[ k ] = before; }
        else { along[ k ] = unit( before + after ); }
        auto const reference { k == 0 ? side_of( along[ 0 ] ) : across[ k - 1 ] };
        across[ k ] = unit( reference - along[ k ] * dot( reference, along[ k ] ) );
    }
    auto const ring = [ & ]( std::size_t const Point, int const Side, vec &Position, vec &Normal ) {
        auto const angle { 2.0 * kPi * ( Side % sides ) / sides };
        auto const &u { across[ Point ] };
        auto const v { cross( along[ Point ], u ) };
        Normal = u * std::cos( angle ) + v * std::sin( angle );
        Position = points[ Point ] + Normal * Radius;
    };
    auto const emit = [ & ]( vec const &Position, vec const &Normal ) {
        Triangles.push_back( { { Position.x, Position.y, Position.z }, { Normal.x, Normal.y, Normal.z } } );
    };
    Triangles.reserve( Triangles.size() + ( count - 1 ) * sides * 6 );
    for( std::size_t k = 0; k + 1 < count; ++k ) {
        for( int side = 0; side < sides; ++side ) {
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
    }
}

} // namespace catenary
