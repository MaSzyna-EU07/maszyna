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
#include <span>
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

// position for the linear interpolation in a rising table; Index and Fraction between Index and Index + 1. false outside the range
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
// component of a vector: 0 - x, 1 - y, 2 - z
double component( vec const &A, int const Index ) {
    if( Index == 0 ) { return A.x; }
    if( Index == 1 ) { return A.y; }
    return A.z;
}

// rotation: the columns are the axes of the part in the axes of the device
void set_rotation( tensioner_placement &Placement, vec const &X, vec const &Y, vec const &Z ) {
    std::array const axes { X, Y, Z };
    for( int row = 0; row < 3; ++row ) {
        for( int column = 0; column < 3; ++column ) {
            auto const &axis { axes[ column ] };
            Placement.rotation[ row * 3 + column ] = component( axis, row );
        }
    }
}

// axis Y of a part along Y of the device as far as possible, perpendicular to Direction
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

// linear part: it goes in -X of the part (models by Jan: 4440 with hole_1 at -X), so -X of the part in the direction Direction
tensioner_placement placed_along( std::string const &Role, std::string const &Part, vec const &At, vec const &Direction ) {
    auto placement { placed( Role, Part, At ) };
    auto const x { unit( Direction ) * -1.0 };
    auto const y { side_of( x ) * -1.0 };
    set_rotation( placement, x, y, cross( x, y ) );
    return placement;
}

// chain of linear parts from From in the direction Direction; returns its end
vec place_chain( std::vector<tensioner_link> const &Links, std::string const &Role, vec From, vec const &Direction, tensioner_result &Result ) {
    auto const step { unit( Direction ) };
    int index { 0 };
    for( auto const &link : Links ) {
        // "~part": a reversed part - its zero (pin_a) at the end of this section, it goes back (the holder 4440 at the moving pulley)
        auto const reversed { false == link.name.empty() && link.name[ 0 ] == '~' };
        auto const name { reversed ? link.name.substr( 1 ) : link.name };
        auto const end { From + step * link.length };
        auto placement { placed_along( std::format( "{}.{}", Role, ++index ), name, reversed ? end : From, reversed ? step * -1.0 : step ) };
        if( link.roll != 0.0 ) {
            // rotation about the axis of the part (column X): Y and Z turn in their plane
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

// reading of the catalogue: the file, the number of the line and the list of the errors
struct catalog_reader {
    std::string const &source;
    std::vector<std::string> &errors;
    int number { 0 };

    void report( std::string const &Text ) const { errors.push_back( std::format( "{}:{}: {}", source, number, Text ) ); }
    // pairs "part length" from the position From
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

// end of an assembly table: rows b and s with one value for each temperature; a row with another number of values is
// reported and dropped as a whole, because lookup() reads b and s of each distance at the indices of the temperatures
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

// row of an assembly table; false - the end of the table (endtable)
bool table_line( catalog_reader const &Reader, std::vector<std::string> const &Words, tensioner_table &Table ) {
    auto const &keyword { Words[ 0 ] };
    if( keyword == "endtable" ) { table_end( Reader, Table ); return false; }
    if( keyword == "temperatures" ) { table_temperatures( Reader, Words, Table ); return true; }
    if( keyword == "row" && Words.size() > 2 ) { table_row( Reader, Words, Table ); return true; }
    Reader.report( "unknown keyword \"" + keyword + "\" in a table" );
    return true;
}

// line in the content of a device
struct device_context {
    catalog_reader const &reader;
    std::vector<std::string> const &words;
    tensioner_device &device;
    std::vector<tensioner_weight> const &weights;   // weights defined so far
};

void device_series( device_context &Context ) {
    auto const &words { Context.words };
    auto &device { Context.device };
    // series <small pulley> <spacing of the axes in the block> <attachment of the rope from the axis of the large fixed one> [holder [~]<fixed holder>] (~ - reversed: zero at the attachment of the rope)
    device.series.pulley = words[ 1 ];
    if( false == number_of( words[ 2 ], device.series.spacing ) || false == number_of( words[ 3 ], device.series.dead_end ) ) { Context.reader.report( "series: bad numbers" ); }
    if( words.size() >= 6 && words[ 4 ] == "holder" ) { device.series.holder = words[ 5 ]; }
}

void device_messenger_equalizer( device_context &Context ) {
    auto const &words { Context.words };
    auto &device { Context.device };
    // messenger_equalizer <part> <length> [spread <spacing of the messenger wires>] [z]
    device.fittings.messenger_equalizer.name = words[ 1 ];
    if( false == number_of( words[ 2 ], device.fittings.messenger_equalizer.length ) ) { Context.reader.report( "bad length \"" + words[ 2 ] + "\"" ); }
    std::size_t k { 3 };
    while( k < words.size() ) {
        if( words[ k ] == "spread" && k + 1 < words.size() ) { number_of( words[ ++k ], device.fittings.messenger_spread ); }
        else if( words[ k ] == "z" ) { device.fittings.messenger_equalizer_z = true; }
        ++k;
    }
}

void device_only( device_context &Context ) {
    if( auto const &words { Context.words }; words[ 1 ] == "messenger" || words[ 1 ] == "contact" ) { Context.device.split.only = words[ 1 ]; }
    else { Context.reader.report( "only: messenger or contact" ); }
}

void device_split( device_context &Context ) {
    Context.device.split.messenger = Context.words[ 1 ];
    Context.device.split.contact = Context.words[ 2 ];
}

void device_frame( device_context &Context ) {
    auto const &words { Context.words };
    auto &device { Context.device };
    device.frame.part = words[ 1 ];
    double side { -1.0 };
    if( false == number_of( words[ 2 ], device.frame.length ) || false == number_of( words[ 3 ], device.frame.y ) || false == number_of( words[ 4 ], side ) ) { Context.reader.report( "frame: bad numbers" ); }
    device.frame.side = side < 0.0 ? -1 : 1;
    device.frame.owner = words.size() >= 6 && words[ 5 ] == "owner";
}

void device_guide( device_context &Context ) {
    auto const &words { Context.words };
    auto &device { Context.device };
    device.guide.part = words[ 1 ];
    if( false == number_of( words[ 2 ], device.guide.length ) ) { Context.reader.report( "bad guide length \"" + words[ 2 ] + "\"" ); }
    for( std::size_t k = 3; k + 1 < words.size(); k += 2 ) {
        if( words[ k ] == "mount" ) { number_of( words[ k + 1 ], device.guide.mount ); }
        else if( words[ k ] == "bottom" ) { number_of( words[ k + 1 ], device.guide.bottom ); }
        else { Context.reader.report( "unknown guide keyword \"" + words[ k ] + "\"" ); }
    }
}

// word of the description of the brackets from K; false - unknown, the next words are not read
bool bracket_key( device_context const &Context, tensioner_brackets &Set, std::size_t &K ) {
    auto const &words { Context.words };
    auto const &key { words[ K ] };
    if( ( key == "top" || key == "bottom" ) && K + 2 < words.size() ) {
        // "-": without this part (a holder without a back, e.g. 4570 on lattice masts)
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
    tensioner_brackets set;
    std::size_t k { 1 };
    for( ; k < words.size() && words[ k ] != "top" && words[ k ] != "bottom" && words[ k ] != "hole" && words[ k ] != "bolt"; ++k ) {
        set.poles.push_back( words[ k ] );
    }
    while( k < words.size() ) {
        if( false == bracket_key( Context, set, k ) ) { break; }
    }
    Context.device.brackets.push_back( set );
}

// word of the description of the old guide from K; false - unknown, the next words are not read
bool old_guide_key( device_context &Context, std::size_t &K ) {
    auto const &words { Context.words };
    auto &device { Context.device };
    auto const &key { words[ K ] };
    if( key == "rings" ) {
        ++K;
        double z { 0.0 };
        while( K < words.size() && number_of( words[ K ], z ) ) { device.old_guide.rings.push_back( z ); ++K; }
        return true;
    }
    if( key == "rod" && K + 4 < words.size() ) {
        device.old_guide.rod = words[ K + 1 ];
        for( int axis = 0; axis < 3; ++axis ) {
            if( false == number_of( words[ K + 2 + axis ], device.old_guide.rod_at[ axis ] ) ) { Context.reader.report( "old_guide: bad rod position" ); }
        }
        K += 5;
        return true;
    }
    if( key == "count" && K + 1 < words.size() ) {
        double count { 4.0 };
        number_of( words[ K + 1 ], count );
        device.old_guide.rods = std::max( 0, static_cast<int>( count + 0.5 ) );
        K += 2;
        return true;
    }
    if( key == "turn" && K + 1 < words.size() ) { number_of( words[ K + 1 ], device.old_guide.rod_turn ); K += 2; return true; }
    Context.reader.report( "unknown old_guide keyword \"" + key + "\"" );
    return false;
}

// old guide 0454: "old_guide <ring> <mount> rings <z>... rod <rod> <x> <y> <z> [count <n>] [turn <degrees>]"
void device_old_guide( device_context &Context ) {
    auto const &words { Context.words };
    auto &device { Context.device };
    device.old_guide.ring = words[ 1 ];
    if( false == number_of( words[ 2 ], device.old_guide.ring_mount ) ) { Context.reader.report( "old_guide: bad ring mount \"" + words[ 2 ] + "\"" ); }
    device.old_guide.rings.clear();
    for( std::size_t k = 3; k < words.size(); ) {
        if( false == old_guide_key( Context, k ) ) { break; }
    }
    if( device.old_guide.rings.empty() ) { Context.reader.report( "old_guide: no ring heights (\"rings <z>...\")" ); }
}

// word of the description of the brackets of the rings from K; false - unknown, the next words are not read
bool ring_bracket_key( device_context const &Context, tensioner_ring_brackets &Set, std::size_t &K ) {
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

// brackets of the rings of the old guide: "ring_brackets <masts...> [hole <before the face> <under the zero>] low <front> <back> high <front> <back>"
void device_ring_brackets( device_context &Context ) {
    auto const &words { Context.words };
    tensioner_ring_brackets set;
    std::size_t k { 1 };
    for( ; k < words.size() && words[ k ] != "low" && words[ k ] != "high" && words[ k ] != "hole"; ++k ) {
        set.poles.push_back( words[ k ] );
    }
    while( k < words.size() ) {
        if( false == ring_bracket_key( Context, set, k ) ) { break; }
    }
    Context.device.old_guide.brackets.push_back( set );
}

void device_pivot( device_context &Context ) {
    auto const &words { Context.words };
    auto &device { Context.device };
    number_of( words[ 1 ], device.pivot.top );
    number_of( words[ 2 ], device.pivot.bottom );
    if( words.size() >= 5 && words[ 3 ] == "rise" ) { number_of( words[ 4 ], device.pivot.rise ); }
}

void device_ring( device_context &Context ) {
    auto const &words { Context.words };
    auto &device { Context.device };
    device.guide.ring = words[ 1 ];
    if( false == number_of( words[ 2 ], device.guide.ring_arm ) ) { Context.reader.report( "bad ring arm \"" + words[ 2 ] + "\"" ); }
    for( std::size_t k = 3; k + 1 < words.size(); k += 2 ) {
        if( words[ k ] == "turn" ) { number_of( words[ k + 1 ], device.guide.ring_turn ); }
        else if( words[ k ] == "at" ) { number_of( words[ k + 1 ], device.guide.ring_at ); }
        else { Context.reader.report( "unknown ring keyword \"" + words[ k ] + "\"" ); }
    }
}

void device_beam( device_context &Context ) {
    auto const &words { Context.words };
    auto &device { Context.device };
    device.beam.clamp = words[ 1 ];
    device.beam.shackle.name = words[ 3 ];
    if( false == number_of( words[ 2 ], device.beam.reach ) || false == number_of( words[ 4 ], device.beam.shackle.length ) ) { Context.reader.report( "bad beam fitting" ); }
}

tensioner_link &clamp_link_of( tensioner_device &Device, std::string_view const Keyword ) {
    if( Keyword == "messenger_clamp" ) { return Device.fittings.messenger_clamp; }
    if( Keyword == "contact_clamp" ) { return Device.fittings.contact_clamp; }
    if( Keyword == "contact_clamp_old" ) { return Device.fittings.contact_clamp_old; }
    return Device.fittings.equalizer;
}

void device_clamp( device_context &Context ) {
    auto const &words { Context.words };
    auto &device { Context.device };
    auto const &keyword { words[ 0 ] };
    auto &link { clamp_link_of( device, keyword ) };
    link.name = words[ 1 ];
    if( false == number_of( words[ 2 ], link.length ) ) { Context.reader.report( "bad length \"" + words[ 2 ] + "\"" ); }
    if( keyword == "equalizer" && words.size() >= 5 && words[ 3 ] == "spread" ) { number_of( words[ 4 ], device.fittings.equalizer_spread ); }
}

void device_safety( device_context &Context ) {
    auto const &words { Context.words };
    auto &device { Context.device };
    // safety <arm at the fixed pulley> <arm at the moving one> <spacing of the holes> <distance to the side>
    device.safety.arm_fixed = words[ 1 ];
    device.safety.arm_moving = words[ 2 ];
    number_of( words[ 3 ], device.safety.arm );
    number_of( words[ 4 ], device.safety.offset );
}

void device_safety_series( device_context &Context ) {
    auto const &words { Context.words };
    auto &device { Context.device };
    device.series.arm_fixed = words[ 1 ];
    device.series.arm_moving = words[ 2 ];
    device.series.bar = words[ 3 ];
    number_of( words[ 4 ], device.series.arm );
    number_of( words[ 5 ], device.series.bar_length );
    number_of( words[ 6 ], device.safety.offset );
}

void device_title( device_context &Context ) {
    auto const &words { Context.words };
    auto &device { Context.device };
    device.title.clear();
    for( std::size_t k = 1; k < words.size(); ++k ) { device.title += ( k > 1 ? " " : "" ) + words[ k ]; }
}

// "stack <weight> <number>...": pairs, as long as the word is the name of a defined weight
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

// word of the description of a type from K; false - unknown, the next words are not read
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

// keyword of a device, the least number of words in its line and what reads it
struct device_key {
    std::string_view name;
    std::size_t words;
    void ( *read )( device_context & );
};

constexpr auto kDeviceKeys { std::to_array<device_key>( {
    { "mount", 0, []( device_context &Context ) { Context.reader.links_of( Context.words, 1, Context.device.chains.mount ); } },
    { "holder", 0, []( device_context &Context ) { Context.reader.links_of( Context.words, 1, Context.device.chains.holder ); } },
    { "hanger", 0, []( device_context &Context ) { Context.reader.links_of( Context.words, 1, Context.device.chains.hanger ); } },
    { "messenger", 0, []( device_context &Context ) { Context.reader.links_of( Context.words, 1, Context.device.chains.messenger ); } },
    { "contact", 0, []( device_context &Context ) { Context.reader.links_of( Context.words, 1, Context.device.chains.contact ); } },
    { "cascade", 0, []( device_context &Context ) { Context.reader.links_of( Context.words, 1, Context.device.chains.cascade ); } },
    { "series", 4, device_series },
    { "messenger_each", 0, []( device_context &Context ) { Context.reader.links_of( Context.words, 1, Context.device.chains.messenger_each ); } },
    { "contact_each", 0, []( device_context &Context ) { Context.reader.links_of( Context.words, 1, Context.device.chains.contact_each ); } },
    { "messenger_equalizer", 3, device_messenger_equalizer },
    { "only", 2, device_only },
    { "split", 3, device_split },
    { "frame", 5, device_frame },
    { "messenger2", 0, []( device_context &Context ) { Context.reader.links_of( Context.words, 1, Context.device.chains.messenger2 ); } },
    { "guide", 3, device_guide },
    { "brackets", 2, device_brackets },
    { "old_guide", 3, device_old_guide },
    { "ring_brackets", 2, device_ring_brackets },
    { "pivot", 3, device_pivot },
    { "ring", 3, device_ring },
    { "messenger_old", 0, []( device_context &Context ) { Context.reader.links_of( Context.words, 1, Context.device.chains.messenger_old ); } },
    { "contact_old", 0, []( device_context &Context ) { Context.reader.links_of( Context.words, 1, Context.device.chains.contact_old ); } },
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

// line of a device; false - the end of the device (enddevice)
bool device_line( device_context &Context ) {
    auto const &keyword { Context.words[ 0 ] };
    if( keyword == "enddevice" ) { return false; }
    if( auto const found { std::ranges::find( kDeviceKeys, std::string_view { keyword }, &device_key::name ) }; found != kDeviceKeys.end() && Context.words.size() >= found->words ) { found->read( Context ); }
    else { Context.reader.report( "unknown keyword \"" + keyword + "\" in a device" ); }
    return true;
}

// line "device <name> <key> <value>..."
void device_kind( catalog_reader const &Reader, tensioner_device &Device, std::string const &Value ) {
    if( Value == "fixed" ) { Device.fixed = true; }
    else if( Value == "split" ) { Device.split.joined = true; }
    else if( Value != "weights" ) { Reader.report( "device " + Device.name + ": unknown kind \"" + Value + "\"" ); }
}

void device_header( catalog_reader const &Reader, std::vector<std::string> const &Words, tensioner_device &Device ) {
    std::size_t k { 2 };
    while( k + 1 < Words.size() ) {
        auto const &key { Words[ k ] };
        auto const &value { Words[ k + 1 ] };
        if( key == "table" ) { Device.table = value; }
        else if( key == "pulley" ) { Device.pulley = value; }
        else if( key == "lever" ) { Device.levers.first = value; }
        else if( key == "lever2" ) { Device.levers.second = value; }
        else if( key == "rod" ) { Device.rod = value; }
        else if( key == "kind" ) { device_kind( Reader, Device, value ); }
        else if( key == "rope" ) { Device.rope.name = value; }
        else if( key == "rope_diameter" ) { number_of( value, Device.rope.diameter ); }
        else if( key == "rope_eye" && k + 2 < Words.size() ) { Device.rope.eye = value; number_of( Words[ k + 2 ], Device.rope.eye_length ); ++k; }
        else if( key == "rope_spacer" && k + 2 < Words.size() ) { Device.rope.spacer = value; number_of( Words[ k + 2 ], Device.rope.spacer_length ); ++k; }
        else { Reader.report( "device " + Device.name + ": unknown keyword \"" + key + "\"" ); }
        k += 2;
    }
}

// "formula <bn> <sn> <tn> <alpha>": four numbers
void table_formula( catalog_reader const &Reader, std::vector<std::string> const &Words, std::size_t const K, tensioner_table &Entry ) {
    if( K + 4 < Words.size() && number_of( Words[ K + 1 ], Entry.bn ) && number_of( Words[ K + 2 ], Entry.sn )
     && number_of( Words[ K + 3 ], Entry.tn ) && number_of( Words[ K + 4 ], Entry.alpha ) ) { Entry.formula = true; }
    else { Reader.report( "table " + Entry.name + ": formula needs bn sn tn alpha" ); }
}

// "base <other>": the values of another, earlier table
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

// line "table <name> ..."; true for a derived table, without rows of its own
bool catalog_table( catalog_reader const &Reader, std::vector<std::string> const &Words, tensioner_catalog const &Catalog, tensioner_table &Entry ) {
    // "table <name> base <other> shift_b <m> shift_s <m> ..." - in a single line, the values of another table shifted
    // by a constant (the tables 0011-6/-7/-8 differ from 0011-1 only in the nominal position)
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
            k += 3; // the loop adds another 2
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

// lists of the catalogue which take the entries outside tables and devices
struct catalog_lists {
    std::vector<tensioner_table> &tables;
    std::vector<tensioner_weight> &weights;
    std::vector<tensioner_pulley> &pulleys;
    std::vector<tensioner_lever> &levers;
    std::vector<tensioner_device> &devices;
    std::map<std::string, double, std::less<>> &lengths;
    std::map<std::string, int, std::less<>> &networks;
};

// line outside a table and a device; Table and Device - the table or the device opened with it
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
        // assembly table
        if( table != nullptr ) {
            if( false == table_line( reader, words, *table ) ) { table = nullptr; }
            continue;
        }
        // device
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
tensioner_brackets const *tensioner_device::brackets_for( std::string const &Pole ) const {
    tensioner_brackets const *best { nullptr };
    std::size_t length { 0 };
    for( auto const &set : brackets ) {
        for( auto const &pole : set.poles ) {
            if( Pole.rfind( pole, 0 ) == 0 && ( best == nullptr || pole.size() > length ) ) { best = &set; length = pole.size(); }
        }
    }
    return best;
}

tensioner_ring_brackets const *tensioner_device::ring_brackets_for( std::string const &Pole ) const {
    tensioner_ring_brackets const *best { nullptr };
    std::size_t length { 0 };
    for( auto const &set : old_guide.brackets ) {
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
        return false == Device.fixed && false == Device.split.joined && Device.split.only.empty() && Device.name.find( '-' ) == std::string::npos; } );
    for( auto const &whole : wholes ) {
        add_half( whole, true );
        add_half( whole, false );
    }
}

namespace {

// stack for the part Share of the tension: weights are taken away from the top (all of 27 kg), those at the bottom stay the same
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

// types of a half of a lever: the stack divided between the messenger wire and the contact wires, the tension at a hole inversely to its arm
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

// types of the catenary of the device Split which Into doesn't have yet, with the rod of this device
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
    half.split.only = ( Messenger ? "messenger" : "contact" );
    if( device( half.name ) != nullptr ) { return; }    // it is in the data
    half.types = half_types( Whole, lever( Whole.levers.first ), Messenger );
    // catenaries with split stacks only: the stacks of the halves with weights of the same diameter (ring), with their rod; two messenger wires through
    // a lever or an equalizer - a separate device ("-m-32", "-m-35"), chosen by itself as in 0482
    std::vector<tensioner_device> variants;
    for( auto const &other : m_devices ) {
        if( other.split.only != half.split.only || other.fixed || other.frame.part.empty() || other.guide.ring != Whole.guide.ring ) { continue; }
        auto variant { half };
        auto const twin { false == other.fittings.messenger_equalizer.name.empty() };
        if( twin ) {
            variant.name += other.name.substr( other.name.rfind( '-' ) );
            variant.types.clear();
            variant.chains.messenger = other.chains.messenger;
            variant.fittings.messenger_equalizer = other.fittings.messenger_equalizer;
            variant.fittings.messenger_equalizer_z = other.fittings.messenger_equalizer_z;
            variant.fittings.messenger_spread = other.fittings.messenger_spread;
            variant.chains.messenger_each = other.chains.messenger_each;
        }
        add_split_types( other, twin ? variant : half );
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

// length of the end clamp of the messenger wire: of the one replaced by the type of the catenary, when the catalogue knows it, otherwise of the clamp of the device
double messenger_clamp_length( tensioner_device const &Device, tensioner_type const &Type ) {
    if( Type.messenger_clamp.empty() || Type.messenger_clamp_length <= 0.0 ) { return Device.fittings.messenger_clamp.length; }
    return Type.messenger_clamp_length;
}

// rotation of the axes of the support relative to the device: by an angle about the vertical through zero (the face); the parts of the support are computed in them, then brought here
struct structure_frame {
    explicit structure_frame( double const Angle ) : angle( Angle ), ca( std::cos( Angle ) ), sa( std::sin( Angle ) ) {}
    vec at( vec const &P ) const { return vec { ca * P.x - sa * P.y, sa * P.x + ca * P.y, P.z }; }
    // parts from the number From from the axes of the support to the axes of the device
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

// a warning of the same text only once
void warn_once( tensioner_result &Result, std::string const &Text ) {
    if( std::ranges::find( Result.warnings, Text ) == Result.warnings.end() ) { Result.warnings.push_back( Text ); }
}

// holder on the face of the support: -X of the model before the face (rotation by 180 degrees about the vertical); Upside: upside down (the hole over the zero)
void place_front( std::string const &Role, std::string const &Part, vec const &At, bool const Upside, tensioner_result &Result ) {
    if( Part.empty() ) { return; }
    auto placement { placed( Role, Part, At ) };
    if( Upside ) { set_rotation( placement, vec { -1.0, 0.0, 0.0 }, vec { 0.0, 1.0, 0.0 }, vec { 0.0, 0.0, -1.0 } ); }
    else { set_rotation( placement, vec { -1.0, 0.0, 0.0 }, vec { 0.0, -1.0, 0.0 }, vec { 0.0, 0.0, 1.0 } ); }
    Result.parts.push_back( placement );
}

// back of a holder: on the back wall of the support, -X of the model outwards (in -X of the device)
void place_back( std::string const &Role, std::string const &Part, vec const &At, bool const Upside, tensioner_brackets const &Brackets,
    tensioner_input const &Input, tensioner_result &Result ) {
    if( Part.empty() ) { return; }
    auto const depth { Input.depth ? Input.depth( At.z ) : 0.0 };
    if( depth <= 0.0 ) { return; }
    auto placement { placed( Role, Part, vec { -depth, At.y, At.z } ) };
    if( Upside ) { set_rotation( placement, vec { 1.0, 0.0, 0.0 }, vec { 0.0, -1.0, 0.0 }, vec { 0.0, 0.0, -1.0 } ); }
    Result.parts.push_back( placement );
    if( depth > Brackets.bolt + 1e-6 ) { warn_once( Result, "the bracket bolts are shorter than the structure is deep" ); }
}

// part turned by 180 degrees about its long axis
void
turn_half( tensioner_placement &Part ) {
    auto &r { Part.rotation };
    for( auto const column : { 1, 2 } ) { for( int row = 0; row < 3; ++row ) { r[ row * 3 + column ] = -r[ row * 3 + column ]; } }
}

// fixed anchoring: a pivoting holder (4430) in a pair of holders of the support at the height of the messenger wire and another one at the height of the contact wires,
// chains to the wires aimed at the last suspension. The holders in the axes of the support (structure_angle) as with a weight anchoring
class fixed_anchor {
public:
    fixed_anchor( tensioner_device const &Device, tensioner_type const &Type, tensioner_input const &Input, tensioner_result &Result )
        : m_device( Device ), m_type( Type ), m_input( Input ), m_result( Result ), m_structure( Input.structure_angle ),
          m_brackets( Input.pole.empty() || Input.beam ? nullptr : Device.brackets_for( Input.pole ) ),
          m_pivotx( m_brackets != nullptr ? m_brackets->hole_out : 0.0 ) {}

    void solve() {
        m_result.fixed = true;
        // heights: the contact wires - the given one or of the last suspension; the messenger wire - of the last suspension or 1.70 higher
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
        auto messengerclamp { m_device.fittings.messenger_clamp };
        if( false == m_type.messenger_clamp.empty() ) { messengerclamp.name = m_type.messenger_clamp; }
        messengerclamp.length = messenger_clamp_length( m_device, m_type );
        // anchoring of the contact wires alone (only contact, 0404): without the chain of the messenger wire; two messenger wires beyond messenger_equalizer in its spacing
        if( m_device.split.only != "contact" ) {
            wires( { "messenger", messengerheight, m_input.messenger_target.data(), m_device.chains.messenger, m_device.fittings.messenger_equalizer, m_input.messengers, m_device.fittings.messenger_spread,
                m_device.chains.messenger_each, messengerclamp, true }, ropes );
        }
        auto const &clamp { m_input.old_fittings && false == m_device.fittings.contact_clamp_old.name.empty() ? m_device.fittings.contact_clamp_old : m_device.fittings.contact_clamp };
        // midpoint anchoring: only the rope of the anchoring (only messenger)
        if( m_device.split.only != "messenger" ) {
            wires( { "contact", contactheight, m_input.contact_target.data(), m_device.chains.contact, m_device.fittings.equalizer, m_input.contacts, m_device.fittings.equalizer_spread, m_device.chains.contact_each, clamp, false }, contacts );
        }
        // the messenger wire of the span is the upper one (the lower one is lower by their distance, as in the type of the catenary)
        if( false == ropes.empty() ) { copy_point( ropes.back(), m_result.messenger_end.data() ); }
        if( ropes.size() >= 2 ) { copy_point( ropes.front(), m_result.messenger2_end.data() ); }
        for( auto const &end : contacts ) { m_result.contact_ends.push_back( { end.x, end.y, end.z } ); }
        // outline for the editor: from the face to the end of the joint, at the height of the contact wires
        m_result.b = m_pivotx + ( m_device.chains.mount.empty() ? 0.0 : m_device.chains.mount.front().length );
        m_result.s = contactheight;
    }

private:
    // one group of wires: the messenger wire (wires) or the contact wires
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
        bool vertical;                  // wires one above the other
    };

    // under a beam (0463): the holder at zero, both chains from its eye on shackles
    void place_beam_clamp() {
        auto clamp { placed( "bracket_beam", m_device.beam.clamp, vec { 0.0, 0.0, 0.0 } ) };
        set_rotation( clamp, vec { 0.0, -1.0, 0.0 }, vec { 1.0, 0.0, 0.0 }, vec { 0.0, 0.0, 1.0 } );
        m_result.parts.push_back( clamp );
        m_beameye = m_out * ( m_input.beam_reach > 0.0 ? m_input.beam_reach : m_device.beam.reach );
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
    // pair of holders around the joint at the height Height (the upper one straight, the lower one reversed), with a back on the other side of the support
    void pair( std::string const &Role, double const Height ) {
        if( m_brackets == nullptr ) { return; }
        auto const from { m_result.parts.size() };
        for( auto const upside : { false, true } ) {
            vec const at { 0.0, 0.0, upside ? Height - m_device.pivot.bottom - m_brackets->hole_drop : Height + m_device.pivot.top + m_brackets->hole_drop };
            auto const name { Role + ( upside ? "_bottom" : "_top" ) };
            place_front( name, m_brackets->top_front, at, upside, m_result );
            place_back( name + ".back", m_brackets->top_back, at, upside, *m_brackets, m_input, m_result );
        }
        m_structure.turn( m_result, from );
    }
    // chain from the joint to the wires: the joint turns after the wires, beyond the equalizer each wire separately
    void wires( wire_group const &Group, std::vector<vec> &Ends ) {
        pair( "bracket_" + Group.role, Group.height );
        auto const start { m_input.beam ? m_beameye : m_structure.at( vec { m_pivotx, 0.0, Group.height } ) };
        m_result.hinges.push_back( tensioner_hinge { Group.role, { start.x, start.y, start.z } } );
        auto const way { aimed( start, Group.target ) };
        std::vector<tensioner_link> chain;
        if( m_input.beam ) { chain.push_back( m_device.beam.shackle ); }
        else if( false == m_device.chains.mount.empty() ) { chain.push_back( m_device.chains.mount.front() ); }
        chain.insert( chain.end(), Group.links.begin(), Group.links.end() );
        auto const end { place_chain( chain, Group.role, start, way, m_result ) };
        auto const starts { equalized( Group, end, way ) };
        for( std::size_t k = 0; k < starts.size(); ++k ) {
            auto const tag { std::format( "{}_each.{}", Group.role, k + 1 ) };
            // two messenger wires: the upper one aims at the wire of the span, the lower one lower by their distance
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
    // beginnings of the wires beyond the equalizer (of a single wire - the end of the chain)
    std::vector<vec> equalized( wire_group const &Group, vec const &End, vec const &way ) {
        if( Group.count < 2 || Group.equalizer.name.empty() ) { return { End }; }
        // contact wires side by side, messenger wires one above the other (the equalizer turned by 90 degrees about the chain)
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
    tensioner_brackets const *const m_brackets;
    double const m_pivotx;
    vec const m_out { 1.0, 0.0, 0.0 };
    vec m_beameye { 0.0, 0.0, 0.0 };
    bool m_warned { false };
};

// split anchoring: the device of the messenger wire or the device of the contact wires (or their variant for a type of the catenary: <name>-<anything>)
tensioner_device const *split_device( tensioner_catalog const &Catalog, std::string const &Name, int const Type ) {
    if( auto const *exact { Catalog.device( Name ) }; exact != nullptr && exact->type( Type ) != nullptr ) { return exact; }
    for( auto const &other : Catalog.devices() ) {
        if( other.name.rfind( Name + "-", 0 ) == 0 && other.type( Type ) != nullptr ) { return &other; }
    }
    return nullptr;
}

// split anchoring: the device of the messenger wire and the device of the contact wires computed separately, the result together
bool solve_split( tensioner_catalog const &Catalog, tensioner_device const &Device, tensioner_input const &Input, tensioner_result &Result ) {
    auto const *messengerdevice { split_device( Catalog, Device.split.messenger, Input.type ) };
    auto const *contactdevice { split_device( Catalog, Device.split.contact, Input.type ) };
    if( messengerdevice == nullptr || contactdevice == nullptr ) {
        Result.warnings.push_back( std::format( "device {} has no messenger / contact device for network type {}", Device.name, Input.type ) );
        return false;
    }
    tensioner_result rope;
    tensioner_result wires;
    auto contactinput { Input };
    contactinput.missing = 0;    // missing weights - from the stack of the messenger wire
    if( Input.height > 0.0 ) {
        // height given for the pulleys of the messenger wire; the contact wires lower by as much as in the tables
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

constexpr vec kOutward { 1.0, 0.0, 0.0 };   // towards the wires
constexpr vec kDown { 0.0, 0.0, -1.0 };

// weight device: its data and what of them holds for the whole of it, with the result which its parts fill
struct anchor_card {
    anchor_card( tensioner_catalog const &Catalog, tensioner_device const &Device, tensioner_type const &Type, tensioner_input const &Input, tensioner_result &Result )
        : catalog( Catalog ), device( Device ), type( Type ), input( Input ), result( Result ),
          only( false == Device.split.only.empty() ), onlymessenger( Device.split.only == "messenger" ),
          cascade( false == only && false == Type.second_axis_hole.empty() ), series( false == Device.series.pulley.empty() ),
          structure( Input.structure_angle ), brackets( Input.pole.empty() ? nullptr : Device.brackets_for( Input.pole ) ) {}

    bool fail( std::string const &Text ) const {
        result.warnings.push_back( Text );
        return false;
    }
    void front( std::string const &Role, std::string const &Part, vec const &At, bool const Upside ) const { place_front( Role, Part, At, Upside, result ); }
    void back( std::string const &Role, std::string const &Part, vec const &At, bool const Upside ) const {
        if( brackets != nullptr ) { place_back( Role, Part, At, Upside, *brackets, input, result ); }
    }
    void rope_point( vec const &P ) const { result.rope.push_back( { P.x, P.y, P.z } ); }

    tensioner_catalog const &catalog;
    tensioner_device const &device;
    tensioner_type const &type;
    tensioner_input const &input;
    tensioner_result &result;
    bool const only;                    // device of the messenger wire alone or of the contact wires alone
    bool const onlymessenger;
    bool const cascade;                 // two levers in series
    bool const series;                  // pulleys in series
    structure_frame const structure;
    tensioner_brackets const *const brackets;   // holders on the support, when the mast has them
};

using lever_hole = std::pair<double, double>;

// lever with the holes the type of the catenary takes
struct lever_holes {
    // division of the tension by the lever: moments about its axis; the part of the tension at the hole of the messenger wire
    double share() const {
        auto const arm_m { std::abs( messenger->first - axis->first ) };
        auto const arm_c { std::abs( contact->first - axis->first ) };
        return arm_m + arm_c > 1e-9 ? arm_c / ( arm_m + arm_c ) : 0.5;
    }
    tensioner_lever const *lever { nullptr };
    lever_hole const *messenger { nullptr };
    lever_hole const *contact { nullptr };
    lever_hole const *axis { nullptr };
};

// parts of the tension: of the messenger wire at the first and at the second lever, and of the whole catenary - the first messenger wire, the second one, the contact wires,
// both messenger wires
struct tension_shares {
    double lever { 0.0 };
    double second_lever { 0.0 };
    double first { 0.0 };
    double second { 0.0 };
    double wires { 0.0 };
    double rope { 0.0 };
};

// balance of a weight device: the stack against the tension of the wires, the position of the moving pulley and of the bottom of the weights
class anchor_balance {
public:
    explicit anchor_balance( anchor_card const &Card ) : m_card( Card ) {}

    bool find_table() {
        m_table = m_card.catalog.table( m_card.device.table );
        return m_table != nullptr || m_card.fail( "no table " + m_card.device.table );
    }
    // levers with their holes
    bool find_levers() {
        // device of the messenger wire alone or of the contact wires alone (split anchoring): without a lever, all the "holes" on the axis at the end of the holder
        if( m_card.only ) {
            static lever_hole const nowhere { 0.0, 0.0 };
            m_lever = { nullptr, &nowhere, &nowhere, &nowhere };
            return true;
        }
        auto const &levers { m_card.device.levers };
        auto const &type { m_card.type };
        if( false == find_lever( levers.first, { type.messenger_hole, type.contact_hole, type.axis_hole }, m_lever ) ) { return false; }
        if( false == m_card.cascade ) { return true; }
        // second lever (levers in series): lever2 of the device or the same part as the first one
        if( false == find_lever( levers.second.empty() ? levers.first : levers.second, { type.second_messenger_hole, type.second_contact_hole, type.second_axis_hole }, m_secondlever ) ) { return false; }
        if( m_card.device.chains.cascade.empty() || m_card.device.chains.messenger2.empty() ) { return m_card.fail( "device " + m_card.device.name + " has no cascade/messenger2 chain for the second lever" ); }
        return true;
    }
    // position from the table, a permanent elongation of the catenary moves the pulley towards the support (the weights 4 times more)
    void read_table() {
        m_rodname = m_card.type.rod.empty() ? m_card.device.rod : m_card.type.rod;
        auto const found { m_card.catalog.part_lengths().find( m_rodname ) };
        m_rodlength = found != m_card.catalog.part_lengths().end() ? found->second : m_table->rod;
        if( false == m_table->lookup( m_card.input.temperature, m_card.input.distance, m_b, m_s ) ) {
            m_card.result.warnings.push_back( "temperature or distance outside table " + m_table->name + ", taken from its edge" );
        }
        m_b -= m_card.input.elongation;
        m_s -= 4.0 * m_card.input.elongation;
        // rod of another length than in the table: the bottom of the weights lower by the difference (note 3 on the card 0011-1), the top of the rod on the same rope
        m_s -= m_rodlength - m_table->rod;
        // device higher or lower on the support than in the table: the same rope, the weights moved by the same amount
        m_height = ( m_card.input.height > 0.0 ? m_card.input.height : m_table->height ) + m_card.input.shift;
        m_s += m_height - m_table->height;
    }
    // stack of weights from the bottom, the missing ones from the top
    bool stack_weights() {
        for( auto const &[ name, count ] : m_card.type.stack ) {
            auto const *weight { m_card.catalog.weight( name ) };
            if( weight == nullptr ) { return m_card.fail( "no weight " + name ); }
            for( int k = 0; k < count; ++k ) { m_stack.push_back( weight ); }
        }
        double fullmass { 0.0 };
        for( auto const *weight : m_stack ) { fullmass += weight->mass; }
        for( int k = 0; k < m_card.input.missing && false == m_stack.empty(); ++k ) { m_stack.pop_back(); }
        for( auto const *weight : m_stack ) { m_mass += weight->mass; m_stackheight += weight->height; }
        m_card.result.weights = static_cast<int>( m_stack.size() );
        m_card.result.stack_height = m_stackheight;
        m_card.result.tension = 4.0 * m_mass * m_card.input.weight_of_kilogram;
        m_card.result.nominal_tension = 4.0 * fullmass * m_card.input.weight_of_kilogram;
        return true;
    }
    void share_tension() {
        if( m_card.only ) { m_shares.lever = m_card.onlymessenger ? 1.0 : 0.0; }
        else { m_shares.lever = m_lever.share(); }
        m_shares.second_lever = m_card.cascade ? m_secondlever.share() : 0.0;
        // parts of the tension of the whole catenary: the first messenger wire, the second one (in series), the contact wires. The shifts of the ends of the wires go to the axis
        // of the first lever with the same weights (rigid lever: axis = part·shift of the messenger wire + rest·shift of the other side)
        m_shares.first = m_shares.lever;
        m_shares.second = m_card.cascade ? ( 1.0 - m_shares.lever ) * m_shares.second_lever : 0.0;
        m_shares.wires = 1.0 - m_shares.first - m_shares.second;
        m_shares.rope = m_shares.first + m_shares.second;
    }
    // tension lower than in the table: the catenary shorter by the elastic elongation of the difference of the tensions and by the excess of length of the sag.
    // The droppers hold the contact wires under the messenger wire, so the additional sag is common and is carried by the tension of the messenger and the contact wires together:
    // the messenger wire sags by f0·(Hm0 + Hc)/(Hm + Hc), the contact wires (straight with the full tension) by f0·(Hm0 − Hm)/(Hm + Hc), where
    // f0 = w·a²/(8·Hm0); the excess of length of the sag in a span 8·f²/(3·a), the number of spans distance/a. Two messenger wires in series: each has half
    // of the stiffness and its own part of the tension
    void shorten() {
        if( m_mass <= 0.0 || m_card.result.tension >= m_card.result.nominal_tension || ( m_card.input.messenger_stiffness <= 0.0 && m_card.input.contact_stiffness <= 0.0 ) ) { return; }
        auto const length { std::max( 0.0, m_card.input.distance ) };
        auto const drop { m_card.result.nominal_tension - m_card.result.tension };
        auto const messenger0 { m_card.result.nominal_tension * m_shares.rope };
        auto const messenger { m_card.result.tension * m_shares.rope };
        auto const contact { m_card.result.tension * m_shares.wires };
        double sagmessengershift { 0.0 };
        double sagcontactshift { 0.0 };
        if( m_card.input.load > 0.0 && m_card.input.span > 0.0 && messenger0 > 0.0 && messenger + contact > 0.0 ) {
            auto const sag0 { m_card.input.load * m_card.input.span * m_card.input.span / ( 8.0 * messenger0 ) };
            auto const sagmessenger { sag0 * ( messenger0 + contact ) / ( messenger + contact ) };
            auto const sagcontact { sag0 * ( messenger0 - messenger ) / ( messenger + contact ) };
            auto const spans { length / m_card.input.span };
            sagmessengershift = spans * 8.0 / ( 3.0 * m_card.input.span ) * ( sagmessenger * sagmessenger - sag0 * sag0 );
            sagcontactshift = spans * 8.0 / ( 3.0 * m_card.input.span ) * sagcontact * sagcontact;
        }
        // shift of the end of one group of wires with the part Part of the tension and the stiffness Stiffness
        auto const shift = [ & ]( double const Part, double const Stiffness, double const Sag ) {
            return Part * ( ( Stiffness > 0.0 ? Part * drop * length / Stiffness : 0.0 ) + Sag );
        };
        if( m_card.cascade ) {
            m_card.result.shortening = shift( m_shares.first, 0.5 * m_card.input.messenger_stiffness, sagmessengershift ) + shift( m_shares.second, 0.5 * m_card.input.messenger_stiffness, sagmessengershift );
        }
        else {
            m_card.result.shortening = shift( m_shares.first, m_card.input.messenger_stiffness, sagmessengershift );
        }
        m_card.result.shortening += shift( m_shares.wires, m_card.input.contact_stiffness, sagcontactshift );
        m_b += m_card.result.shortening;
        m_s += 4.0 * m_card.result.shortening;
    }
    // the weights don't go lower than the ground, and with a tubular guide on holders - than the ring at the lower end of the guide (Jan, 2026-11-25:
    // the stack rests on the lowest position on the guide, not on the ground): the rope doesn't let the pulley nearer to the support, the catenary loses its tension
    void rest_weights() {
        auto const onguide { false == m_card.input.old_guide && false == m_card.input.pole.empty() && m_card.device.brackets_for( m_card.input.pole ) != nullptr
                             && false == m_card.device.guide.part.empty() && false == m_card.device.guide.ring.empty() };
        auto const ringoffset { m_card.device.guide.ring_at < 0.0 ? m_stackheight : std::min( m_card.device.guide.ring_at, m_stackheight ) };
        auto const lowest { onguide ? std::max( m_card.input.ground, m_card.device.guide.bottom - ringoffset ) : m_card.input.ground };
        m_card.result.lowest = lowest;
        if( m_s < lowest ) {
            m_b += ( lowest - m_s ) / 4.0;
            m_s = lowest;
            m_card.result.grounded = true;
            m_card.result.tension = 0.0;
            if( onguide && lowest > m_card.input.ground ) { m_card.result.warnings.emplace_back( "the weights rest on the bottom of the guide: the network has no tension from the device" ); }
            else { m_card.result.warnings.emplace_back( "the weights rest on the ground: the network has no tension from the device" ); }
        }
    }

    tensioner_table const &table() const { return *m_table; }
    lever_holes const &lever() const { return m_lever; }
    lever_holes const &second_lever() const { return m_secondlever; }
    tension_shares const &shares() const { return m_shares; }
    std::string const &rod() const { return m_rodname; }
    double rod_length() const { return m_rodlength; }
    double b() const { return m_b; }
    double bottom() const { return m_s; }
    double height() const { return m_height; }
    std::span<tensioner_weight const *const> weights() const { return m_stack; }

private:
    // lever Name with its holes Names: of the messenger wire, of the contact wires and of the axis
    bool find_lever( std::string const &Name, std::array<std::string, 3> const &Names, lever_holes &Holes ) const {
        Holes.lever = m_card.catalog.lever( Name );
        if( Holes.lever == nullptr ) { return m_card.fail( "no lever " + Name ); }
        auto const hole_of = [ &holes = Holes.lever->holes ]( std::string const &Hole ) {
            auto const found { holes.find( Hole ) };
            return found == holes.end() ? nullptr : &found->second;
        };
        Holes.messenger = hole_of( Names[ 0 ] );
        Holes.contact = hole_of( Names[ 1 ] );
        Holes.axis = hole_of( Names[ 2 ] );
        if( Holes.messenger == nullptr || Holes.contact == nullptr || Holes.axis == nullptr ) {
            return m_card.fail( "lever " + Holes.lever->name + " has no hole " + Names[ 0 ] + "/" + Names[ 1 ] + "/" + Names[ 2 ] );
        }
        return true;
    }

    anchor_card const &m_card;
    tensioner_table const *m_table { nullptr };
    lever_holes m_lever;
    lever_holes m_secondlever;
    std::string m_rodname;
    double m_rodlength { 0.0 };
    // position of the moving pulley, of the bottom of the weights and the axis of the pulleys
    double m_b { 0.0 };
    double m_s { 0.0 };
    double m_height { 0.0 };
    // stack of weights and division of the tension
    std::vector<tensioner_weight const *> m_stack;
    double m_mass { 0.0 };
    double m_stackheight { 0.0 };
    tension_shares m_shares;
};

// pulleys of a weight device with their holders on the support, the safety device between them and the rope over them
class anchor_pulleys {
public:
    anchor_pulleys( anchor_card const &Card, anchor_balance const &Balance ) : m_card( Card ), m_balance( Balance ) {}

    bool find_pulley() {
        m_pulley = m_card.catalog.pulley( m_card.device.pulley );
        return m_pulley != nullptr || m_card.fail( "no pulley " + m_card.device.pulley );
    }
    // pulleys in series: b is the axis of the large moving one (the outermost), the holder of the lever begins at the small moving one
    bool find_small_pulley() {
        m_smallpulley = m_card.series ? m_card.catalog.pulley( m_card.device.series.pulley ) : nullptr;
        return false == m_card.series || m_smallpulley != nullptr || m_card.fail( "no pulley " + m_card.device.series.pulley );
    }
    // fixed pulley on the holders from the face of the support, the moving pulley at b
    // holders on the support: 4450 begins in the holes of the holders, hole_out before the face
    void place_mount() {
        m_b = m_balance.b();
        m_height = m_balance.height();
        auto const pivotx { m_card.brackets != nullptr ? m_card.brackets->hole_out : 0.0 };
        auto const bracketsfrom { m_card.result.parts.size() };
        if( m_card.brackets != nullptr ) {
            // two holders around 4450: the upper one behind mount_top, the lower one reversed behind mount_bottom
            vec const top { 0.0, 0.0, m_height - m_card.device.pivot.rise + m_card.device.pivot.top + m_card.brackets->hole_drop };
            vec const bottom { 0.0, 0.0, m_height - m_card.device.pivot.rise - m_card.device.pivot.bottom - m_card.brackets->hole_drop };
            m_card.front( "bracket_top", m_card.brackets->top_front, top, false );
            m_card.back( "bracket_top.back", m_card.brackets->top_back, top, false );
            m_card.front( "bracket_bottom", m_card.brackets->top_front, bottom, true );
            m_card.back( "bracket_bottom.back", m_card.brackets->top_back, bottom, true );
        }
        m_card.structure.turn( m_card.result, bracketsfrom );
        // joint 4450 in the holes of the holders (at the support), the device goes on from it towards the wires
        // a holder with the hole of the pulley over its zero (5040) begins lower, the pulley stays at the height of the table
        auto const pivot { m_card.structure.at( vec { pivotx, 0.0, m_height - m_card.device.pivot.rise } ) };
        m_card.result.hinges.push_back( tensioner_hinge { "*", { pivot.x, pivot.y, pivot.z } } );
        m_fixedaxle = place_chain( m_card.device.chains.mount, "mount", pivot, kOutward, m_card.result ) + vec { 0.0, 0.0, m_card.device.pivot.rise };
    }
    // without the tension of the wires: the arms of the safety device are straight (almost - the formula below computes them at an angle, 0 with the full length)
    void hang_straight() {
        auto constexpr kStraight { 0.9999 };
        if( two_arms() ) {
            m_b = m_fixedaxle.x + 2.0 * m_card.device.series.spacing + 2.0 * m_card.device.safety.arm * kStraight;
        }
        else if( m_card.series && false == m_card.device.series.arm_fixed.empty() ) {
            m_b = m_fixedaxle.x + m_card.device.series.spacing + m_card.device.series.bar_length + 2.0 * m_card.device.series.arm * kStraight + m_card.device.series.spacing;
        }
        else if( false == m_card.series && false == m_card.device.safety.arm_fixed.empty() ) {
            m_b = m_fixedaxle.x + 2.0 * m_card.device.safety.arm * kStraight;
        }
        m_card.result.b = m_b;
    }
    void place_axles() {
        m_movingaxle = vec { m_card.series ? m_b - m_card.device.series.spacing : m_b, 0.0, m_height };
        m_movingbig = vec { m_b, 0.0, m_height };
        m_fixedsmall = m_fixedaxle + kOutward * m_card.device.series.spacing;
        m_radius = 0.5 * m_pulley->diameter + 0.5 * m_card.device.rope.diameter;
        m_smallradius = m_card.series ? 0.5 * m_smallpulley->diameter + 0.5 * m_card.device.rope.diameter : m_radius;
        if( m_card.series ? m_movingaxle.x - m_fixedsmall.x < 2.0 * m_smallradius : m_movingaxle.x - m_fixedaxle.x < 2.0 * m_radius ) {
            m_card.result.warnings.emplace_back( "the pulleys overlap: the network pulled the moving one to the structure" );
        }
    }
    void place_series_pulleys() const {
        auto const travel { moving_travel() };
        // the rope passes: small moving d, small fixed 2d, large moving 3d, large fixed 4d
        m_card.result.turn_moving_a = travel / m_smallradius;
        m_card.result.turn_fixed_a = 2.0 * travel / m_smallradius;
        m_card.result.turn_moving_b = 3.0 * travel / m_radius;
        m_card.result.turn_fixed_b = 4.0 * travel / m_radius;
        spun( "pulley_fixed", m_pulley->name, m_fixedaxle, m_card.result.turn_fixed_b );
        spun( "pulley_fixed_small", m_smallpulley->name, m_fixedsmall, m_card.result.turn_fixed_a );
        spun( "pulley_moving", m_smallpulley->name, m_movingaxle, m_card.result.turn_moving_a );
        spun( "pulley_moving_big", m_pulley->name, m_movingbig, m_card.result.turn_moving_b );
        // fixed holder: from the axis of the large pulley; "~holder" - reversed (user 2026-12-13, 4440 in 0471: the zero of the model at the attachment of the rope,
        // hole_2 on the axis of the large pulley, hole_1 at the small one)
        if( false == m_card.device.series.holder.empty() ) {
            auto const reversed { m_card.device.series.holder.front() == '~' };
            auto const name { reversed ? m_card.device.series.holder.substr( 1 ) : m_card.device.series.holder };
            m_card.result.parts.push_back( reversed ? placed_along( "holder_fixed", name, m_fixedaxle + kOutward * m_card.device.series.dead_end, kOutward * -1.0 )
                                             : placed_along( "holder_fixed", name, m_fixedaxle, kOutward ) );
        }
    }
    // the sheaves turn by the rope which passed from the position at +10 °C (without its elongation). When the moving pulley moves
    // by d the rope passes in order: moving A d, fixed A 2d, moving B 3d, fixed B 4d (so much go the weights); all
    // the sheaves turn the same way: with the pulley going away from the support the rope goes back towards its attachment,
    // which in the plane X-Z is a rotation about +Y (Z towards X)
    void place_parallel_pulleys() const {
        auto const travel { moving_travel() };
        auto const turn = [ & ]( double const Times ) { return Times * travel / m_radius; };
        auto const twin { m_pulley->grooves >= 2 && false == m_pulley->sheave.empty() };
        m_card.result.turn_moving_a = turn( 1.0 );
        m_card.result.turn_fixed_a = turn( 2.0 );
        m_card.result.turn_moving_b = turn( m_pulley->grooves >= 2 ? 3.0 : 1.0 );
        m_card.result.turn_fixed_b = turn( m_pulley->grooves >= 2 ? 4.0 : 2.0 );
        spun( "pulley_fixed", m_pulley->name, m_fixedaxle, m_card.result.turn_fixed_a );
        spun( "pulley_moving", m_pulley->name, m_movingaxle, m_card.result.turn_moving_a );
        if( twin ) {
            spun( "sheave_fixed", m_pulley->sheave, m_fixedaxle, m_card.result.turn_fixed_b );
            spun( "sheave_moving", m_pulley->sheave, m_movingaxle, m_card.result.turn_moving_b );
        }
    }
    void place_safety() const {
        if( two_arms() ) { place_two_arms( m_fixedsmall ); }
        else if( m_card.series && false == m_card.device.series.arm_fixed.empty() ) { place_series_safety(); }
        if( false == m_card.series && false == m_card.device.safety.arm_fixed.empty() ) { place_two_arms( m_fixedaxle ); }
    }
    // half of the distance of the grooves A and B of a sheave
    double groove() const { return m_pulley->grooves >= 2 ? 0.25 * m_pulley->width : 0.0; }
    // rope: its end at the fixed pulley (at the bottom), strands between the grooves A and B, the free end from the fixed pulley down
    void lay_rope() const {
        if( m_card.series ) {
            // attachment on the fixed holder, obliquely under the small moving one, around it upwards, over the top to the small fixed one, around it downwards,
            // at the bottom to the large moving one, around it upwards, over the top to the large fixed one and down from its left side
            m_card.rope_point( vec { m_fixedaxle.x + m_card.device.series.dead_end, 0.0, m_height } );
            m_card.rope_point( vec { m_movingaxle.x, 0.0, m_height - m_smallradius } );
            rope_arc( m_movingaxle, 0.0, m_smallradius, -0.5 * kPi, 0.5 * kPi );
            m_card.rope_point( vec { m_fixedsmall.x, 0.0, m_height + m_smallradius } );
            rope_arc( m_fixedsmall, 0.0, m_smallradius, 0.5 * kPi, 1.5 * kPi );
            m_card.rope_point( vec { m_movingbig.x, 0.0, m_height - m_radius } );
            rope_arc( m_movingbig, 0.0, m_radius, -0.5 * kPi, 0.5 * kPi );
            m_card.rope_point( vec { m_fixedaxle.x, 0.0, m_height + m_radius } );
            rope_arc( m_fixedaxle, 0.0, m_radius, 0.5 * kPi, kPi );
            return;
        }
        double const ya { -groove() };
        double const yb { groove() };
        m_card.rope_point( vec { m_fixedaxle.x, 0.0, m_height - m_radius } );
        m_card.rope_point( vec { m_movingaxle.x, ya, m_height - m_radius } );
        rope_arc( m_movingaxle, ya, m_radius, -0.5 * kPi, 0.5 * kPi );
        m_card.rope_point( vec { m_fixedaxle.x, ya, m_height + m_radius } );
        rope_arc( m_fixedaxle, ya, m_radius, 0.5 * kPi, 1.5 * kPi );
        m_card.rope_point( vec { m_movingaxle.x, yb, m_height - m_radius } );
        rope_arc( m_movingaxle, yb, m_radius, -0.5 * kPi, 0.5 * kPi );
        m_card.rope_point( vec { m_fixedaxle.x, yb, m_height + m_radius } );
        rope_arc( m_fixedaxle, yb, m_radius, 0.5 * kPi, kPi );
    }

    vec const &fixed_axle() const { return m_fixedaxle; }
    vec const &moving_axle() const { return m_movingaxle; }
    double radius() const { return m_radius; }

private:
    // pulley or sheave turned about its axis by Angle
    void spun( std::string const &Role, std::string const &Part, vec const &Axle, double const Angle ) const {
        auto placement { placed( Role, Part, Axle ) };
        auto const c { std::cos( Angle ) };
        auto const s { std::sin( Angle ) };
        set_rotation( placement, vec { c, 0.0, -s }, vec { 0.0, 1.0, 0.0 }, vec { s, 0.0, c } );
        m_card.result.parts.push_back( placement );
    }
    // shift of the moving pulley from the position at +10 °C
    double moving_travel() const {
        double b0 { m_b };
        double s0 { 0.0 };
        m_balance.table().lookup( 10.0, m_card.input.distance, b0, s0 );
        return m_b - b0;
    }
    // arms 4600 down from the axes of the pulleys, turned - up
    double safety_side() const { return m_card.input.safety_up ? 1.0 : -1.0; }
    // pulleys in series with the safety device of two arms, chosen on the anchoring; a device without it in the data keeps the one with a bar
    bool two_arms() const {
        auto const &input { m_card.input };
        if( false == m_card.series || m_card.device.safety.arm_fixed.empty() ) { return false; }
        if( false == m_card.only ) { return input.two_arms_messenger && input.two_arms_contact; }
        return m_card.onlymessenger ? input.two_arms_messenger : input.two_arms_contact;
    }
    // safety device of pulleys in series: arms from the axes of the small pulleys inclined so that their ends are the length of the bar apart
    void place_series_safety() const {
        if( auto const offset { 0.5 * ( ( m_movingaxle.x - m_fixedsmall.x ) - m_card.device.series.bar_length ) }; std::abs( offset ) < m_card.device.series.arm ) {
            auto const drop { std::sqrt( m_card.device.series.arm * m_card.device.series.arm - offset * offset ) };
            for( auto const side : { -1.0, 1.0 } ) {
                vec const aside { 0.0, side * m_card.device.safety.offset, 0.0 };
                auto const a { m_fixedsmall + aside };
                auto const b { m_movingaxle + aside };
                vec const lowa { a.x + offset, a.y, m_height + safety_side() * drop };
                vec const lowb { b.x - offset, b.y, m_height + safety_side() * drop };
                auto const role { std::string( side < 0.0 ? "safety_a" : "safety_b" ) };
                m_card.result.parts.push_back( placed_along( role + ".fixed", m_card.device.series.arm_fixed, a, lowa - a ) );
                m_card.result.parts.push_back( placed_along( role + ".moving", m_card.device.series.arm_moving, b, lowb - b ) );
                if( false == m_card.device.series.bar.empty() ) { m_card.result.parts.push_back( placed_along( role + ".bar", m_card.device.series.bar, lowa, lowb - lowa ) ); }
            }
        }
        else { m_card.result.warnings.emplace_back( "the pulleys are further apart than the safety arms reach" ); }
    }
    // safety device: arms from the axes of the fixed pulley given and of the moving one to a common lower screw, a pair on both sides of the pulleys
    void place_two_arms( vec const &Fixed ) const {
        if( auto const half { 0.5 * ( m_movingaxle.x - Fixed.x ) }; half < m_card.device.safety.arm ) {
            auto const drop { std::sqrt( m_card.device.safety.arm * m_card.device.safety.arm - half * half ) };
            for( auto const side : { -1.0, 1.0 } ) {
                vec const offset { 0.0, side * m_card.device.safety.offset, 0.0 };
                vec const bolt { Fixed.x + half, offset.y, m_height + safety_side() * drop };
                auto const role { std::string( side < 0.0 ? "safety_a" : "safety_b" ) };
                m_card.result.parts.push_back( placed_along( role + ".fixed", m_card.device.safety.arm_fixed, Fixed + offset, bolt - ( Fixed + offset ) ) );
                m_card.result.parts.push_back( placed_along( role + ".moving", m_card.device.safety.arm_moving, m_movingaxle + offset, bolt - ( m_movingaxle + offset ) ) );
            }
        }
        else { m_card.result.warnings.emplace_back( "the pulleys are further apart than the safety arms reach" ); }
    }
    void rope_arc( vec const &Center, double const Y, double const Radius, double const From, double const To ) const {
        // angle in the plane X-Z from +X towards +Z; points at most every 5 degrees (a smooth tube of the rope), without the first one
        auto const steps { std::max( 1, static_cast<int>( std::ceil( std::abs( To - From ) / ( kPi / 36.0 ) - 1e-9 ) ) ) };
        for( int k = 1; k <= steps; ++k ) {
            auto const angle { From + ( To - From ) * k / steps };
            m_card.rope_point( vec { Center.x + Radius * std::cos( angle ), Y, Center.z + Radius * std::sin( angle ) } );
        }
    }

    anchor_card const &m_card;
    anchor_balance const &m_balance;
    tensioner_pulley const *m_pulley { nullptr };
    tensioner_pulley const *m_smallpulley { nullptr };
    // position of the moving pulley and the axis of the pulleys
    double m_b { 0.0 };
    double m_height { 0.0 };
    vec m_fixedaxle;
    vec m_fixedsmall;
    vec m_movingaxle;
    vec m_movingbig;
    double m_radius { 0.0 };
    double m_smallradius { 0.0 };
};

// lever of a weight device (or two in series) on its holder and the chains from it to the wires
class anchor_levers {
public:
    anchor_levers( anchor_card const &Card, anchor_balance const &Balance, anchor_pulleys const &Pulleys )
        : m_card( Card ), m_pulleys( Pulleys ), m_lever( Balance.lever() ), m_secondlever( Balance.second_lever() ), m_shares( Balance.shares() ) {}

    // lever: the hole of its axis at the end of the holder from the moving pulley; reversed when the hole of the messenger wire is lower than the hole of the contact wires.
    // The lever on its pin stands perpendicular to the resultant of the forces of both chains, and the holder 4440 goes along this
    // resultant (tilted only in the plane X-Z of the device; the chains still aim in 3D). The holes depend on the
    // tilt, and the tilt on the directions from the holes, hence a few approximations (the target is far - it converges at once)
    void aim_levers() {
        auto const flipped { m_lever.messenger->first < m_lever.contact->first };
        m_sign = flipped ? -1.0 : 1.0;
        m_card.result.messenger_tensions[ 0 ] = m_card.result.tension * m_shares.first;
        m_card.result.messenger_tensions[ 1 ] = m_card.result.tension * m_shares.second;
        m_card.result.messenger_tension = m_card.result.tension * m_shares.rope;
        m_card.result.contact_tension = m_card.result.tension - m_card.result.messenger_tension;
        for( auto const &link : m_card.device.chains.holder ) { m_holderlength += link.length; }
        lever_frame();
        // second lever (in series): its axis at the end of the chain "cascade" from the hole of the contact wires of the first one, along the resultant of the second one
        m_secondsign = m_card.cascade && m_secondlever.messenger->first < m_secondlever.contact->first ? -1.0 : 1.0;
        for( auto const &link : m_card.device.chains.cascade ) { m_cascadelength += link.length; }
        second_frame();
        if( m_card.input.aimed ) {
            for( int pass = 0; pass < 6; ++pass ) {
                if( auto const previous { m_pull }; false == pull_levers() || ( length( m_pull - previous ) < 1e-6 && pass > 0 ) ) { break; }
            }
        }
        if( m_card.input.messenger_only ) { tilt_lever(); }
        m_card.result.lever_tilt = std::atan2( -m_pull.z, m_pull.x );
    }
    void place_holder() const {
        auto const from { m_card.result.parts.size() };
        place_chain( m_card.device.chains.holder, "holder", m_pulleys.moving_axle(), m_pull, m_card.result );
        // pulleys in series: the holder 4440-5 back to front relative to the holder of the fixed pulley (Jan, 2026-10-25) - a rotation by 180
        // degrees about its long axis
        if( m_card.series ) {
            for( auto k { from }; k < m_card.result.parts.size(); ++k ) {
                turn_half( m_card.result.parts[ k ] );
            }
        }
    }
    // model of a lever (Jan): zero in the hole of the axis II, the holes on the wires moved in -X of the model, i.e. towards the wires;
    // so -X of the model goes towards the wires (rotation by 180 degrees about the vertical), a reversed one additionally turned by 180 about Y;
    // tilted together with the axes across/upward
    void place_levers() const {
        if( false == m_card.only ) {
            auto placement { placed( "lever", m_lever.lever->name, holepoint( { 0.0, 0.0 } ) ) };
            // reversed (the hole of the messenger wire lower than the hole of the contact wires): a rotation by 180 degrees about the axis of the holder, not about the vertical - -X of the model
            // still towards the wires (Jan, 2026-10-31: in YpC120-2C, YpC95-2C, YwsC120-2C it was back to front)
            set_rotation( placement, m_across * -1.0, vec { 0.0, -m_sign, 0.0 }, m_upward * m_sign );
            m_card.result.parts.push_back( placement );
        }
        if( m_card.cascade ) {
            place_chain( m_card.device.chains.cascade, "cascade", holepoint( *m_lever.contact ), m_secondpull, m_card.result );
            auto placement { placed( "lever2", m_secondlever.lever->name, secondhole( { 0.0, 0.0 } ) ) };
            set_rotation( placement, m_secondpull * -1.0, vec { 0.0, -m_secondsign, 0.0 }, vec { -m_secondpull.z, 0.0, m_secondpull.x } * m_secondsign );
            m_card.result.parts.push_back( placement );
        }
    }
    void place_messengers() {
        // the second (lower) messenger wire aims lower than the first one by their distance
        std::array<double, 3> const lowertarget { m_card.input.messenger_target[ 0 ], m_card.input.messenger_target[ 1 ], m_card.input.messenger_target[ 2 ] - m_card.input.messenger_stack };
        // roller insulators only in an ordinary assembly (in series the insulator is in the chain to the second lever)
        if( m_card.only && m_card.onlymessenger && m_card.input.messengers >= 2 && false == m_card.device.fittings.messenger_equalizer.name.empty() ) { place_twin_messengers( lowertarget.data() ); }
        else if( false == m_card.only || m_card.onlymessenger ) {
            rope_chain( holepoint( *m_lever.messenger ), m_card.input.old_messenger && false == m_card.cascade && false == m_card.device.chains.messenger_old.empty() ? m_card.device.chains.messenger_old : m_card.device.chains.messenger, "messenger", m_card.result.messenger_end.data(), m_card.input.messenger_target.data() );
        }
        if( m_card.cascade ) { rope_chain( secondhole( *m_secondlever.messenger ), m_card.device.chains.messenger2, "messenger2", m_card.result.messenger2_end.data(), lowertarget.data() ); }
    }
    void place_contacts() {
        auto const contactfrom { m_card.result.parts.size() };
        auto const start { m_card.cascade ? secondhole( *m_secondlever.contact ) : holepoint( *m_lever.contact ) };
        auto const way { aimed( start, m_card.input.contact_target.data() ) };
        auto const &links { m_card.input.old_contact && false == m_card.cascade && false == m_card.device.chains.contact_old.empty() ? m_card.device.chains.contact_old : m_card.device.chains.contact };
        auto end { place_chain( links, "contact", start, way, m_card.result ) };
        auto const &clamp { m_card.input.old_fittings && false == m_card.device.fittings.contact_clamp_old.name.empty() ? m_card.device.fittings.contact_clamp_old : m_card.device.fittings.contact_clamp };
        for( std::size_t k = 0; auto at : equalized_contacts( end, way ) ) {
            ++k;
            if( false == clamp.name.empty() ) {
                m_card.result.parts.push_back( placed_along( std::format( "contact_clamp.{}", k ), clamp.name, at, way ) );
                at = at + way * clamp.length;
            }
            m_card.result.contact_ends.push_back( { at.x, at.y, at.z } );
        }
        // messenger wire alone (Jan, 2026-12-06): without the insulator, the equalizer and the clamps of the contact wires (their ends are still computed)
        if( m_card.input.messenger_only ) { m_card.result.parts.erase( m_card.result.parts.begin() + static_cast<std::ptrdiff_t>( contactfrom ), m_card.result.parts.end() ); }
    }

private:
    // direction of a chain to the last suspension or horizontal; Short: the target too near or behind the support
    vec aim( vec const &From, double const *Target, bool &Short ) const {
        Short = false;
        if( false == m_card.input.aimed ) { return kOutward; }
        vec const to { Target[ 0 ] - From.x, Target[ 1 ] - From.y, Target[ 2 ] - From.z };
        if( to.x < 1.0 ) { Short = true; return kOutward; }
        return unit( to );
    }
    // the same for a chain being put, with a single warning about a wrong target
    vec aimed( vec const &From, double const *Target ) {
        bool tooshort;
        auto const way { aim( From, Target, tooshort ) };
        if( tooshort && false == m_warned ) {
            m_card.result.warnings.emplace_back( "the last suspension is behind or too close to the anchor, the wires are pulled level" );
            m_warned = true;
        }
        return way;
    }
    void lever_frame() {
        m_axispoint = m_pulleys.moving_axle() + m_pull * m_holderlength;
        m_across = m_pull;
        m_upward = vec { -m_pull.z, 0.0, m_pull.x };
    }
    vec holepoint( lever_hole const &Hole ) const {
        // a reversed lever is turned by 180 degrees about the axis of the holder (across): the holes change top and bottom, and the shift
        // of the holes towards the wires remains towards the wires
        return m_axispoint + m_across * ( Hole.second - m_lever.axis->second ) + m_upward * ( m_sign * ( Hole.first - m_lever.axis->first ) );
    }
    vec secondhole( lever_hole const &Hole ) const {
        vec const up { -m_secondpull.z, 0.0, m_secondpull.x };
        return m_secondaxispoint + m_secondpull * ( Hole.second - m_secondlever.axis->second ) + up * ( m_secondsign * ( Hole.first - m_secondlever.axis->first ) );
    }
    void second_frame() { if( m_card.cascade ) { m_secondaxispoint = holepoint( *m_lever.contact ) + m_secondpull * m_cascadelength; } }
    // resultant in the plane X-Z; the lever doesn't tilt further than to 45 degrees (a strange target - it stays nearer to the vertical)
    static bool flat_pull( vec const &Resultant, vec &Pull ) {
        vec const flat { Resultant.x, 0.0, Resultant.z };
        if( length( flat ) < 1e-9 || flat.x < std::abs( flat.z ) ) { return false; }
        Pull = unit( flat );
        return true;
    }
    // one approximation of the tilt of the lever; false when the resultant doesn't give it
    bool pull_levers() {
        bool shortm;
        bool shortc;
        auto const wm { aim( holepoint( *m_lever.messenger ), m_card.input.messenger_target.data(), shortm ) };
        vec wc;
        if( m_card.cascade ) {
            // the second lever pulls the first one along its resultant
            auto const wm2 { aim( secondhole( *m_secondlever.messenger ), m_card.input.messenger_target.data(), shortm ) };
            auto const wc2 { aim( secondhole( *m_secondlever.contact ), m_card.input.contact_target.data(), shortc ) };
            flat_pull( wm2 * m_shares.second_lever + wc2 * ( 1.0 - m_shares.second_lever ), m_secondpull );
            wc = m_secondpull;
        }
        else { wc = aim( holepoint( *m_lever.contact ), m_card.input.contact_target.data(), shortc ); }
        if( false == flat_pull( wm * m_shares.lever + wc * ( 1.0 - m_shares.lever ), m_pull ) ) { return false; }
        lever_frame();
        second_frame();
        return true;
    }
    // without contact wires nothing pulls the lower hole: the lever turns about the axis of the holder, the hole of the messenger wire towards the wires
    void tilt_lever() {
        auto const m { m_sign * ( m_lever.messenger->first - m_lever.axis->first ) };
        auto const turn { m >= 0.0 ? 1.0 : -1.0 };
        auto const c { std::cos( std::numbers::pi / 4.0 ) };
        auto const s { std::sin( std::numbers::pi / 4.0 ) };
        auto const up { m_upward * c + m_across * ( s * turn ) };
        auto const side { m_across * c - m_upward * ( s * turn ) };
        m_upward = up;
        m_across = side;
    }
    // end clamp of the messenger wire: of the type of the catenary or of the device
    std::string const &messenger_clamp() const { return m_card.type.messenger_clamp.empty() ? m_card.device.fittings.messenger_clamp.name : m_card.type.messenger_clamp; }
    // chains to the wires: towards the last suspension (when given), otherwise horizontal
    // messenger wire from the hole of the lever to its end clamp; Role: messenger or messenger2
    void rope_chain( vec const &Start, std::vector<tensioner_link> const &Links, std::string const &Role, double *End, double const *Target ) {
        auto const way { aimed( Start, Target ) };
        auto end { place_chain( Links, Role, Start, way, m_card.result ) };
        if( auto const &clamp { messenger_clamp() }; false == clamp.empty() ) {
            m_card.result.parts.push_back( placed_along( Role + "_clamp", clamp, end, way ) );
            end = end + way * messenger_clamp_length( m_card.device, m_card.type );
        }
        copy_point( end, End );
    }
    // two messenger wires from a single device (catenary 32: lever with equal arms 6403, 35: equalizer 4410): one above the other
    void place_twin_messengers( double const *lowertarget ) {
        auto const start { holepoint( *m_lever.messenger ) };
        auto const way { aimed( start, m_card.input.messenger_target.data() ) };
        auto end { place_chain( m_card.device.chains.messenger, "messenger", start, way, m_card.result ) };
        vec const up { -way.x * way.z, -way.y * way.z, way.x * way.x + way.y * way.y };
        auto const across { unit( up ) };
        auto placement { placed_along( "messenger_equalizer", m_card.device.fittings.messenger_equalizer.name, end, way ) };
        if( false == m_card.device.fittings.messenger_equalizer_z ) { set_rotation( placement, way * -1.0, across, cross( way * -1.0, across ) ); }
        m_card.result.parts.push_back( placement );
        end = end + way * m_card.device.fittings.messenger_equalizer.length;
        auto const &clamp { messenger_clamp() };
        for( int k = 0; k < 2; ++k ) {
            auto const tag { std::format( "messenger_each.{}", k + 1 ) };
            // each messenger wire aims at the last suspension separately (the spacing of the lever 6403 converges in the span)
            auto const from { end + across * ( ( k - 0.5 ) * m_card.device.fittings.messenger_spread ) };
            auto const own { aimed( from, k == 1 ? m_card.input.messenger_target.data() : lowertarget ) };
            auto at { place_chain( m_card.device.chains.messenger_each, tag, from, own, m_card.result ) };
            if( false == clamp.empty() ) {
                m_card.result.parts.push_back( placed_along( std::format( "messenger_clamp.{}", k + 1 ), clamp, at, own ) );
                at = at + own * messenger_clamp_length( m_card.device, m_card.type );
            }
            copy_point( at, k == 1 ? m_card.result.messenger_end.data() : m_card.result.messenger2_end.data() );
        }
    }
    // beginnings of the contact wires beyond the equalizer (of a single contact wire - the end of the chain)
    std::vector<vec> equalized_contacts( vec end, vec const &way ) const {
        if( m_card.input.contacts < 2 || m_card.device.fittings.equalizer.name.empty() ) { return { end }; }
        std::vector<vec> ends;
        m_card.result.parts.push_back( placed_along( "equalizer", m_card.device.fittings.equalizer.name, end, way ) );
        end = end + way * m_card.device.fittings.equalizer.length;
        // spacing of the contact wires horizontal, across the direction of the chain
        auto const across { unit( vec { -way.y, way.x, 0.0 } ) };
        for( int k = 0; k < m_card.input.contacts; ++k ) {
            auto const offset { ( k - 0.5 * ( m_card.input.contacts - 1 ) ) * m_card.device.fittings.equalizer_spread };
            ends.push_back( end + across * offset );
        }
        return ends;
    }

    anchor_card const &m_card;
    anchor_pulleys const &m_pulleys;
    lever_holes const &m_lever;
    lever_holes const &m_secondlever;
    tension_shares const &m_shares;
    double m_sign { 1.0 };
    double m_secondsign { 1.0 };
    double m_holderlength { 0.0 };
    double m_cascadelength { 0.0 };
    vec m_pull { 1.0, 0.0, 0.0 };       // direction of the holder and of the resultant, in the plane X-Z
    // axis of the lever and its directions: across = along pull, upward = along the lever
    vec m_axispoint;
    vec m_across;
    vec m_upward;
    vec m_secondpull { 1.0, 0.0, 0.0 };
    vec m_secondaxispoint;
    bool m_warned { false };
};

// stack of weights of a weight device on its rod, with the guide it slides on
class anchor_stack {
public:
    anchor_stack( anchor_card const &Card, anchor_balance const &Balance, anchor_pulleys const &Pulleys ) : m_card( Card ), m_balance( Balance ), m_pulleys( Pulleys ) {}

    // the end of the rope, the rod with the weights and the guide; computed in the axes of the support, when it has a guide on it
    void place() {
        choose_guide();
        auto const stackfrom { m_card.result.parts.size() };
        place_stack();
        if( m_onbrackets ) { place_guide(); }
        if( m_oldguide ) { place_old_guide(); }
        if( m_instructure ) { m_card.structure.turn( m_card.result, stackfrom ); }
    }

private:
    // axis of the stack: under the fixed pulley; with a guide on holders it is set by the ring sliding along the axis of the guide (mount 5070 in hole_1
    // of the holder, Jan, 2026-10-24) - the rope leaves the pulley slightly obliquely
    void choose_guide() {
        auto const turn { m_card.device.guide.ring_turn * kPi / 180.0 };
        m_toward = vec { -std::cos( turn ), std::sin( turn ), 0.0 };
        // old guide 0454 (rings 5060 on brackets 4550, rods 5050): on request, when the device has its data and the mast the brackets
        m_ringbrackets = m_card.input.old_guide && false == m_card.device.old_guide.ring.empty() && false == m_card.device.old_guide.rings.empty() && false == m_card.input.pole.empty()
            ? m_card.device.ring_brackets_for( m_card.input.pole ) : nullptr;
        if( m_card.input.old_guide && m_ringbrackets == nullptr ) {
            if( m_card.device.old_guide.ring.empty() ) { m_card.result.warnings.emplace_back( "the device has no old guide (0454); the tube guide is used" ); }
            else { m_card.result.warnings.emplace_back( "the structure has no brackets for the old guide (0454); the tube guide is used" ); }
        }
        m_oldguide = m_ringbrackets != nullptr && m_card.device.frame.part.empty();
        m_onbrackets = false == m_oldguide && m_card.brackets != nullptr && false == m_card.device.guide.part.empty() && false == m_card.device.guide.ring.empty();
        m_onframe = m_onbrackets && false == m_card.device.frame.part.empty();
        // stack computed in the axes of the support (rotation at the end): with the tubular guide and with the old one
        m_instructure = m_onbrackets || m_oldguide;
        // on the frame 5090: the guide in the hole of the frame, the stack under the rope (Y 0) by the arm of the ring from the guide, at the support or further;
        // the ring turned towards the guide (Jan, 2026-10-24)
        if( m_onframe ) {
            auto const offset { std::max( 0.0, m_card.device.guide.ring_arm * m_card.device.guide.ring_arm - m_card.device.frame.y * m_card.device.frame.y ) };
            vec const guide { m_card.brackets->hole_out + m_card.device.frame.length, m_card.device.frame.y, 0.0 };
            vec const stack { guide.x + m_card.device.frame.side * std::sqrt( offset ), 0.0, 0.0 };
            m_toward = unit( vec { guide.x - stack.x, guide.y - stack.y, 0.0 } );
        }
        place_column();
    }
    // rod with the weights under the rope, links between the rope and the rod
    void place_stack() {
        double hangerlength { 0.0 };
        for( auto const &link : m_card.device.chains.hanger ) { hangerlength += link.length; }
        vec const ropeend { m_columnx, m_columny, m_balance.bottom() + m_balance.rod_length() + hangerlength };
        if( ropeend.z > m_balance.height() - 0.05 ) { m_card.result.warnings.emplace_back( "the weights would hang above the pulley: rod or hangers too long for the table" ); }
        m_card.rope_point( m_instructure ? m_card.structure.at( ropeend ) : ropeend );
        place_chain( m_card.device.chains.hanger, "hanger", ropeend, kDown, m_card.result );
        m_card.result.parts.push_back( placed( "rod", m_balance.rod(), vec { m_columnx, m_columny, m_balance.bottom() } ) );
        auto z { m_balance.bottom() };
        int index { 0 };
        int turns { 0 }; // weights already lying on the rod (each next one turned by "turn" of its kind)
        for( auto const *weight : m_balance.weights() ) {
            ++index;
            auto const model { weight_model( *weight, index == static_cast<int>( m_balance.weights().size() ) ) };
            auto placement { placed( std::format( "weight.{}", index ), model, vec { m_columnx, m_columny, z } ) };
            auto const angle { weight->turn * ( turns++ ) * kPi / 180.0 };
            set_rotation( placement, vec { std::cos( angle ), std::sin( angle ), 0.0 }, vec { -std::sin( angle ), std::cos( angle ), 0.0 }, vec { 0.0, 0.0, 1.0 } );
            m_card.result.parts.push_back( placement );
            z += weight->height;
        }
        if( z > m_balance.bottom() + m_balance.rod_length() ) { m_card.result.warnings.emplace_back( "the stack is higher than the rod" ); }
        m_ringz = m_card.device.guide.ring_at < 0.0 ? z : m_balance.bottom() + std::min( m_card.device.guide.ring_at, z - m_balance.bottom() );
    }
    // guide only on holders of the support (without them there is nothing to screw it to) - without the ring then too
    void place_guide() const {
        m_card.result.parts.push_back( turned( "ring", m_card.device.guide.ring, vec { m_columnx, m_columny, m_ringz } ) );
        auto const guide { vec { m_columnx, m_columny, m_card.device.guide.bottom } + m_toward * ( m_card.device.guide.ring.empty() ? 0.0 : m_card.device.guide.ring_arm ) };
        m_card.result.parts.push_back( turned( "guide", m_card.device.guide.part, guide ) );
        m_card.result.has_guide = true;
        auto const at { guide + m_toward * m_card.device.guide.mount };
        std::array<double, 3> const mount { at.x, at.y, at.z };
        m_card.result.guide_mount = mount;
        m_card.result.guide_end = mount;
        m_card.result.guide_end[ 2 ] += m_card.device.guide.length;
        if( mount[ 0 ] < 0.0 ) { m_card.result.warnings.emplace_back( "the guide mounts are behind the face of the structure" ); }
        // holders of the guide (card 33-0455): the lower one item 2 at its bottom, the upper one item 1 at its end; the holes at mount / end
        // on the frames 5090: the frames in the holes of the holders (the middle of the mast), one of the two devices puts them and their holders (owner)
        if( m_onframe && m_card.device.frame.owner ) { place_frames(); }
        if( false == m_onframe || m_card.device.frame.owner ) { place_guide_brackets( at ); }
        if( false == m_card.device.guide.ring.empty() && ( m_ringz < m_card.device.guide.bottom || m_ringz > m_card.device.guide.bottom + m_card.device.guide.length ) ) {
            m_card.result.warnings.emplace_back( "the guide ring is off the guide" );
        }
        // mountings of the guide in the axes of the device
        for( auto *guidepoint : { &m_card.result.guide_mount, &m_card.result.guide_end } ) {
            auto &point { *guidepoint };
            auto const p { m_card.structure.at( vec { point[ 0 ], point[ 1 ], point[ 2 ] } ) };
            point[ 0 ] = p.x; point[ 1 ] = p.y; point[ 2 ] = p.z;
        }
    }
    void place_old_guide() const {
        // fixed rings at the given heights, the stack goes through them
        auto const lowest { *std::ranges::min_element( m_card.device.old_guide.rings ) };
        int ringindex { 0 };
        for( auto const zr : m_card.device.old_guide.rings ) {
            ++ringindex;
            auto const tag { std::to_string( ringindex ) };
            vec const centre { m_columnx, m_columny, zr };
            m_card.result.parts.push_back( turned( "old_ring." + tag, m_card.device.old_guide.ring, centre ) );
            if( false == m_card.device.old_guide.rod.empty() ) { place_old_rods( centre, tag ); }
            // bracket: the lowest ring on the lower one (item 3), the others on the upper one (item 2); the hole under the zero of the bracket
            auto const islow { zr == lowest && m_card.device.old_guide.rings.size() > 1 };
            vec const at { 0.0, m_columny + m_toward.y * m_card.device.old_guide.ring_mount, zr + m_ringbrackets->hole_drop };
            m_card.front( "old_ring_bracket." + tag, islow ? m_ringbrackets->low_front : m_ringbrackets->high_front, at, false );
            m_card.back( "old_ring_bracket." + tag + ".back", islow ? m_ringbrackets->low_back : m_ringbrackets->high_back, at, false );
        }
        // a stack of Ø400 doesn't go through a ring of Ø350 (card 23-5060)
        for( auto const *weight : m_balance.weights() ) {
            if( weight->name.rfind( "6322", 0 ) == 0 ) { m_card.result.warnings.emplace_back( "the Ø400 weights don't fit through the old guide rings" ); break; }
        }
    }
    // axis of the stack of weights.
    // with a guide the stack is computed in the axes of the support (rotation at the end), without one - under the pulley, in the axes of the device
    void place_column() {
        if( m_oldguide ) {
            // old guide: the axis of the stack on the axis of the rings, whose mountings sit in the holes of the brackets (hole_out before the face)
            m_columnx = m_ringbrackets->hole_out - m_toward.x * m_card.device.old_guide.ring_mount;
            m_columny = -m_toward.y * m_card.device.old_guide.ring_mount;
        }
        else if( m_onbrackets ) {
            vec const guideaxis { m_onframe ? vec { m_card.brackets->hole_out + m_card.device.frame.length, m_card.device.frame.y, 0.0 } : vec { m_card.brackets->hole_out, 0.0, 0.0 } - m_toward * m_card.device.guide.mount };
            m_columnx = guideaxis.x - m_toward.x * m_card.device.guide.ring_arm;
            m_columny = guideaxis.y - m_toward.y * m_card.device.guide.ring_arm;
        }
        else {
            m_columnx = m_pulleys.fixed_axle().x - m_pulleys.radius();
            m_columny = m_pulleys.groove();
        }
    }
    // model of a weight in its colour (of the highest one - in a separate one, when given)
    std::string weight_model( tensioner_weight const &Weight, bool const Top ) const {
        if( Weight.model.empty() ) { return Weight.name; }
        auto number { tensioner_color( Top && false == m_card.input.top_color.empty() ? m_card.input.top_color : m_card.input.color ) };
        if( number == 0 ) { number = 2; }
        number += Weight.offset;
        return std::format( "{}-{}{}", Weight.model, number < 10 ? "0" : "", number );
    }
    // guide ring on the stack, the guide on the axis of its slide, towards the support
    // rotation about the axis of the stack: -X of the model (towards the guide) goes in the direction toward
    tensioner_placement turned( std::string const &Role, std::string const &Part, vec const &At ) const {
        auto placement { placed( Role, Part, At ) };
        set_rotation( placement, m_toward * -1.0, vec { -m_toward.y, m_toward.x, 0.0 } * -1.0, vec { 0.0, 0.0, 1.0 } );
        return placement;
    }
    void place_frames() const {
        for( auto const z : { m_card.result.guide_mount[ 2 ], m_card.result.guide_end[ 2 ] } ) {
            auto placement { placed_along( z == m_card.result.guide_mount[ 2 ] ? "frame_low" : "frame_high", m_card.device.frame.part, vec { m_card.brackets->hole_out, 0.0, z }, kOutward ) };
            // the lower frame turned by 180 degrees about its long axis (Jan, 2026-10-25), as the lower holder
            if( z == m_card.result.guide_mount[ 2 ] ) {
                turn_half( placement );
            }
            m_card.result.parts.push_back( placement );
        }
    }
    void place_guide_brackets( vec const &at ) const {
        // the lower one reversed by 180 degrees (card 33-0455): its hole over the zero
        auto const y { m_onframe ? 0.0 : at.y };
        vec const low { 0.0, y, m_card.result.guide_mount[ 2 ] - m_card.brackets->hole_drop };
        vec const high { 0.0, y, m_card.result.guide_end[ 2 ] + m_card.brackets->hole_drop };
        m_card.front( "bracket_guide_low", m_card.brackets->bottom_front, low, true );
        m_card.back( "bracket_guide_low.back", m_card.brackets->bottom_back, low, true );
        m_card.front( "bracket_guide_high", m_card.brackets->top_front, high, false );
        m_card.back( "bracket_guide_high.back", m_card.brackets->top_back, high, false );
    }
    // rods of the old guide around the axis of the stack in the axes of the ring (x' = -toward, as turned()), the bracket of the ring with its hole at the point mount
    void place_old_rods( vec const &centre, std::string const &tag ) const {
        vec const lx { m_toward * -1.0 };
        vec const ly { vec { -m_toward.y, m_toward.x, 0.0 } * -1.0 };
        for( int k = 0; k < m_card.device.old_guide.rods; ++k ) {
            auto const angle { ( m_card.device.old_guide.rod_turn + 360.0 * k / std::max( 1, m_card.device.old_guide.rods ) ) * kPi / 180.0 };
            auto const c { std::cos( angle ) };
            auto const si { std::sin( angle ) };
            vec const ax { lx * c + ly * si };
            vec const ay { lx * -si + ly * c };
            auto const at { centre + ax * m_card.device.old_guide.rod_at[ 0 ] + ay * m_card.device.old_guide.rod_at[ 1 ] + vec { 0.0, 0.0, m_card.device.old_guide.rod_at[ 2 ] } };
            auto placement { placed( std::format( "old_rod.{}.{}", tag, k + 1 ), m_card.device.old_guide.rod, at ) };
            set_rotation( placement, ax, ay, vec { 0.0, 0.0, 1.0 } );
            m_card.result.parts.push_back( placement );
        }
    }

    anchor_card const &m_card;
    anchor_balance const &m_balance;
    anchor_pulleys const &m_pulleys;
    tensioner_ring_brackets const *m_ringbrackets { nullptr };
    vec m_toward;                       // from the axis of the stack to the guide
    bool m_oldguide { false };
    bool m_onbrackets { false };
    bool m_onframe { false };
    bool m_instructure { false };
    double m_columnx { 0.0 };
    double m_columny { 0.0 };
    double m_ringz { 0.0 };
};

// weight device: pulleys, lever (or two in series), chains to the wires, the rope and the stack of weights with the guide
class weight_anchor {
public:
    weight_anchor( tensioner_catalog const &Catalog, tensioner_device const &Device, tensioner_type const &Type, tensioner_input const &Input, tensioner_result &Result )
        : m_card( Catalog, Device, Type, Input, Result ) {}

    bool solve() {
        if( false == m_balance.find_table() || false == m_pulleys.find_pulley() || false == m_balance.find_levers() ) { return false; }
        if( false == balance() ) { return false; }
        m_pulleys.place_mount();
        if( false == m_pulleys.find_small_pulley() ) { return false; }
        if( m_card.input.slack ) { m_pulleys.hang_straight(); }
        m_pulleys.place_axles();
        if( m_card.series ) { m_pulleys.place_series_pulleys(); }
        else { m_pulleys.place_parallel_pulleys(); }
        m_levers.aim_levers();
        m_levers.place_holder();
        m_pulleys.place_safety();
        m_levers.place_levers();
        m_levers.place_messengers();
        if( false == m_card.only || false == m_card.onlymessenger ) { m_levers.place_contacts(); }
        m_pulleys.lay_rope();
        m_stack.place();
        return true;
    }

private:
    // the position of the pulley and of the weights with the tension the stack gives
    bool balance() {
        auto &result { m_card.result };
        result.cascade = m_card.cascade;
        m_balance.read_table();
        if( false == m_balance.stack_weights() ) { return false; }
        m_balance.share_tension();
        m_balance.shorten();
        m_balance.rest_weights();
        result.b = m_balance.b();
        result.s = m_balance.bottom();
        result.height = m_balance.height();
        return true;
    }

    anchor_card const m_card;
    anchor_balance m_balance { m_card };
    anchor_pulleys m_pulleys { m_card, m_balance };
    anchor_levers m_levers { m_card, m_balance, m_pulleys };
    anchor_stack m_stack { m_card, m_balance, m_pulleys };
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
    if( Device.split.joined ) { return solve_split( Catalog, Device, Input, Result ); }
    return weight_anchor( Catalog, Device, *type, Input, Result ).solve();
}

namespace {

// path of the rope without repeated points
std::vector<vec> rope_path( tensioner_result const &Result ) {
    std::vector<vec> points;
    for( auto const &point : Result.rope ) {
        vec const p { point[ 0 ], point[ 1 ], point[ 2 ] };
        if( points.empty() || length( p - points.back() ) > 1e-6 ) { points.push_back( p ); }
    }
    return points;
}

// eyes: the attachment ("eye") at the end point of the rope, the zero of the eye towards the rope; the tube begins and ends at the zero of the eye
void place_rope_eyes( std::string const &Eye, double const EyeLength, std::string const &Spacer, double const SpacerLength, std::vector<vec> &Points, tensioner_result &Result ) {
    auto const eye = [ & ]( std::string const &Role, vec const &Joint, vec const &Toward ) {
        auto const z { unit( Toward ) };
        auto const y { side_of( z ) };
        auto placement { placed( Role, Eye, Joint ) };
        // eye turned by 90 degrees about the rope relative to the original one (Jan, 2026-10-25): the plane of the eye vertical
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
    // sliding spacer on the pin of the eye at the rod: the pin along X of the eye (an eye flat in Y-Z of the model), at the attachment
    if( false == Spacer.empty() ) {
        auto const z { unit( enddir ) };
        auto const pin { side_of( z ) };   // X of the eye (turned by 90 degrees)
        auto placement { placed( "rope_spacer", Spacer, Points[ n - 1 ] - pin * ( 0.5 * SpacerLength ) ) };
        set_rotation( placement, z, cross( pin, z ), pin );
        Result.parts.push_back( placement );
    }
    Points.front() = start;
    Points.back() = end;
}

// tube of the rope: rings of its section at each point of the path and triangles between them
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
        // caps of the ends (Jan, 2026-12-04: a hole was visible at the ends of the ropes): a fan of the ring, its normal along the axis outwards
        for( auto const last : { false, true } ) { cap( last ); }
    }

private:
    // rings of the section at each point of the path, in the bisector plane of the neighbouring sections; the reference axis
    // of the section carried from point to point without a twist (the tube doesn't twist on the arcs)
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

void tensioner_rope_solid( tensioner_result &Result, double const Radius, int const Sides, rope_ends const &Ends, std::vector<tensioner_vertex> &Triangles ) {
    auto points { rope_path( Result ) };
    if( points.size() < 2 || Radius <= 0.0 ) { return; }
    if( false == Ends.eye.empty() && Ends.eye_length > 1e-6 ) { place_rope_eyes( Ends.eye, Ends.eye_length, Ends.spacer, Ends.spacer_length, points, Result ); }
    rope_tube( points, Radius, Sides, Triangles ).build();
}

} // namespace catenary
