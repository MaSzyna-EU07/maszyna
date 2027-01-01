#include "world/catenary_cantilever.h"
#include "utilities/stringhash.h"
#include <format>
#include <numbers>
#include <unordered_map>

#include <algorithm>
#include <memory>
#include <array>
#include <cctype>
#include <cmath>
#include <fstream>
#include <initializer_list>
#include <optional>
#include <iterator>
#include <limits>
#include <locale>
#include <ranges>
#include <set>
#include <sstream>
#include <string_view>

namespace catenary {

double cantilever_rules::pulloff_drop_at( double const A ) const {
    if( pulloff_drop.empty() ) { return 0.17; }    // middle of the table of Głowacki, when there are no data
    if( A <= pulloff_drop.front().first ) { return pulloff_drop.front().second; }
    if( A >= pulloff_drop.back().first ) { return pulloff_drop.back().second; }
    for( std::size_t k = 1; k < pulloff_drop.size(); ++k ) {
        auto const &[ lowA, lowDrop ] { pulloff_drop[ k - 1 ] };
        auto const &[ highA, highDrop ] { pulloff_drop[ k ] };
        if( A <= highA ) { return lowDrop + ( highDrop - lowDrop ) * ( A - lowA ) / std::max( highA - lowA, 1e-9 ); }
    }
    return pulloff_drop.back().second;
}


namespace {

bool to_number( std::string const &Text, double &Value ) {
    // a name (a letter or _ first) is not a number - the stream wouldn't read it anyway, and it costs time to make one (Jan, 2026-12-05)
    if( false == Text.empty() && ( std::isalpha( static_cast<unsigned char>( Text[ 0 ] ) ) || Text[ 0 ] == '_' ) ) { return false; }
    std::istringstream stream { Text };
    stream.imbue( std::locale::classic() );
    stream >> Value;
    return false == stream.fail() && stream.eof();
}

std::string to_text( double const Value, int const Precision = 3 ) {
    return std::format( "{:.{}f}", Value, Precision );
}

// the range Min..Max for a message; an infinite bound - the range open on this side
std::string range_text( double const Min, double const Max ) {
    if( false == std::isfinite( Min ) ) { return "at most " + to_text( Max, 2 ); }
    if( false == std::isfinite( Max ) ) { return "at least " + to_text( Min, 2 ); }
    return to_text( Min, 2 ) + "-" + to_text( Max, 2 );
}

// vector in the plane of the cantilever
struct vec2 {
    double y { 0.0 };
    double z { 0.0 };
    friend vec2 operator+( vec2 const &Left, vec2 const &Right ) { return { Left.y + Right.y, Left.z + Right.z }; }
    friend vec2 operator-( vec2 const &Left, vec2 const &Right ) { return { Left.y - Right.y, Left.z - Right.z }; }
    friend vec2 operator*( vec2 const &Vector, double const Factor ) { return { Vector.y * Factor, Vector.z * Factor }; }
};
double dot( vec2 const &Left, vec2 const &Right ) { return Left.y * Right.y + Left.z * Right.z; }
double length( vec2 const &Vector ) { return std::sqrt( dot( Vector, Vector ) ); }
vec2 unit( vec2 const &Vector ) { auto const size { length( Vector ) }; return ( size > 1e-9 ? Vector * ( 1.0 / size ) : vec2 { -1.0, 0.0 } ); }
// perpendicular, pointing up
vec2 upward_normal( vec2 const &Direction ) {
    vec2 const normal { Direction.z, -Direction.y };
    return ( normal.z >= 0.0 ? normal : normal * -1.0 );
}
// rotation in the plane of the cantilever, about the axis X
vec2 rotate( vec2 const &Vector, double const Angle ) {
    auto const cosine { std::cos( Angle ) };
    auto const sine { std::sin( Angle ) };
    return { Vector.y * cosine - Vector.z * sine, Vector.y * sine + Vector.z * cosine };
}
vec2 to_vec( cantilever_point const &Point ) { return { Point.y, Point.z }; }

// directions of the parts at rest: the way a part lies in its model
vec2 const toward_track { -1.0, 0.0 };
vec2 const toward_support { 1.0, 0.0 };
vec2 const downward { 0.0, -1.0 };
vec2 const upward { 0.0, 1.0 };

// part lying in the plane of the cantilever: its zero at the given point, turned about the axis X (along the track) so
// that the direction at rest Rest of the model goes in the direction Direction
cantilever_placement place( std::string_view Role, std::string_view Part, vec2 const &Origin, vec2 const &Direction, vec2 const &Rest ) {
    cantilever_placement placement;
    placement.role = Role;
    placement.part = Part;
    placement.position[ 1 ] = Origin.y;
    placement.position[ 2 ] = Origin.z;
    auto const angle { std::atan2( Direction.z, Direction.y ) - std::atan2( Rest.z, Rest.y ) };
    auto const cosine { std::cos( angle ) };
    auto const sine { std::sin( angle ) };
    placement.rotation[ 4 ] = cosine; placement.rotation[ 5 ] = -sine;
    placement.rotation[ 7 ] = sine;   placement.rotation[ 8 ] = cosine;
    return placement;
}

// rotation of a part by 90 degrees about its own longitudinal axis (local Y), after it is placed in the plane of the cantilever
void roll_quarter( cantilever_placement &Placement ) {
    auto const cosine { Placement.rotation[ 4 ] };
    auto const sine { Placement.rotation[ 7 ] };
    // columns: X = -( former Z ), Y unchanged, Z = former X
    std::array const rolled { 0.0, 0.0, 1.0,  sine, cosine, 0.0,  -cosine, sine, 0.0 };
    std::ranges::copy( rolled, std::begin( Placement.rotation ) );
}

// ends and beginnings of entries at which the skipping of a wrong entry stops. The beginnings of lpn, arrester and earthing_arm are not here, as they are
// also words in other entries (earthing_line, lpn, pole): the skipping would stop in the middle of a wrong entry
std::set<std::string, std::less<>> const block_ends { "endpart", "endregistration", "endscheme", "endrules", "endpole", "endmount", "endassembly", "endlpn", "endlpn_mount", "enddisconnector_unit", "enddisconnector_mounting", "enddisconnector_drive",
    "endmast", "endbeam", "endearthing_line", "endearthing_arm", "endarrester" };
std::set<std::string, std::less<>> const block_starts { "part", "registration", "scheme", "rules", "models", "pole", "mount", "assembly", "mast", "beam", "earthing_line", "lpn_mount", "disconnector_unit", "disconnector_mounting", "disconnector_drive" };

// description of the arguments of a block of the way of assembly; nullptr for an unknown one
std::string const *step_signature( std::string const &Op );
// check of the form of the arguments of a block
bool valid_step( std::string const &Op, std::vector<std::string> const &Words, std::string &Reason );

} // namespace

namespace {

// what to report on a wrong entry when a value is missing: nothing, "bad or missing value" always or only without an earlier message on it
enum class bad_value { never, always, unless_reported };

// reading of the file of the catalogue: the words, the place in them, the entry being read and the list of the errors
struct block_reader {
    std::vector<std::string> const &tokens;
    std::string const &source;
    std::vector<std::string> &errors;
    std::size_t const count { tokens.size() };
    std::size_t index { 0 };
    std::string entry;   // the entry being read, for the messages

    void report( std::string const &Entry, std::string const &Reason ) const {
        errors.push_back( "Bad cantilever file \"" + source + "\"" + ( Entry.empty() ? "" : ", " + Entry ) + ": " + Reason );
    }
    // the next number of the entry; a missing or a wrong one spoils the entry
    void number( double &Value, bool &Good ) {
        if( index >= count || false == to_number( tokens[ index ], Value ) ) { Good = false; return; }
        ++index;
    }
    // the next word of the entry; a missing one spoils the entry
    void text( std::string &Value, bool &Good ) {
        if( index < count ) { Value = tokens[ index++ ]; } else { Good = false; }
    }
    // name of the entry after the word Keyword; false (with a message) at the end of the file
    bool name( std::string const &Keyword, std::string &Name ) {
        if( index >= count ) { report( "", "\"" + Keyword + "\" without a name" ); return false; }
        Name = tokens[ index++ ];
        return true;
    }
    // skips the rest of a wrong entry
    void skip() {
        while( index < count && !block_ends.contains( tokens[ index ] ) && !block_starts.contains( tokens[ index ] ) ) { ++index; }
        if( index < count && block_ends.contains( tokens[ index ] ) ) { ++index; }
    }
    // an entry which is wrong or without the word Ending: a message and the rest of it is skipped; true for a good, closed entry
    bool accepted( bool const Good, bool const Closed, std::string const &Ending, bad_value const Bad ) {
        if( Good && Closed ) { return true; }
        if( Good ) { report( entry, "missing \"" + Ending + "\"" ); }
        else if( Bad == bad_value::always || ( Bad == bad_value::unless_reported && ( errors.empty() || errors.back().find( entry ) == std::string::npos ) ) ) { report( entry, "bad or missing value" ); }
        skip();
        return false;
    }
};

// keyword in the content of an entry and what reads its values
template <typename Item>
struct item_key {
    std::string_view name;
    void ( *read )( block_reader &, Item &, bool & );
};

// content of an entry up to the word Ending by the table of the words; true if the entry was closed with it. An unknown word spoils the entry and is left for the skipping
template <typename Item, std::size_t Size>
bool read_block( block_reader &Reader, std::string_view const Ending, std::array<item_key<Item>, Size> const &Keys, Item &Value, bool &Good ) {
    while( Reader.index < Reader.count && Good ) {
        auto const key { Reader.tokens[ Reader.index++ ] };
        if( key == Ending ) { return true; }
        auto const found { std::ranges::find( Keys, std::string_view { key }, &item_key<Item>::name ) };
        if( found != Keys.end() ) { found->read( Reader, Value, Good ); }
        else { Reader.report( Reader.entry, "unknown keyword \"" + key + "\"" ); Good = false; --Reader.index; }
    }
    return false;
}

// the first definition remains, another one gives a message
template <typename Map, typename Key, typename Value>
void store_first( block_reader const &Reader, Map &Target, Key const &Name, Value const &Item ) {
    if( Target.contains( Name ) ) { Reader.report( Reader.entry, "defined more than once, the first definition stays" ); return; }
    Target.emplace( Name, Item );
}

void part_point( block_reader &Reader, cantilever_part &Part, bool &Good ) {
    if( Reader.index >= Reader.count ) { Good = false; return; }
    auto const name { Reader.tokens[ Reader.index++ ] };
    double y { 0.0 };
    double z { 0.0 };
    Reader.number( y, Good ); Reader.number( z, Good );
    Part.points[ name ] = { y, z };
}

void part_point_x( block_reader &Reader, cantilever_part &Part, bool &Good ) {
    // component X of a point (along the track): pointx <name> <x>
    if( Reader.index >= Reader.count ) { Good = false; return; }
    auto const name { Reader.tokens[ Reader.index++ ] };
    double x { 0.0 };
    Reader.number( x, Good );
    Part.points_x[ name ] = x;
}

void part_member( block_reader &Reader, cantilever_part &Part, bool &Good ) {
    cantilever_member member;
    Reader.text( member.part, Good );
    for( auto &value : member.position ) { Reader.number( value, Good ); }
    Reader.number( member.yaw, Good );
    if( Good ) { Part.members.push_back( member ); }
}

void part_holes( block_reader &Reader, cantilever_part &Part, bool &Good ) {
    double value { 0.0 };
    while( Reader.index < Reader.count && to_number( Reader.tokens[ Reader.index ], value ) ) { Part.holes.push_back( value ); ++Reader.index; }
    if( Part.holes.empty() ) { Good = false; }
}

constexpr auto kPartKeys { std::to_array<item_key<cantilever_part>>( {
    { "kind", []( block_reader &Reader, cantilever_part &Part, bool &Good ) { Reader.text( Part.kind, Good ); } },
    { "length", []( block_reader &Reader, cantilever_part &Part, bool &Good ) { Reader.number( Part.length, Good ); } },
    { "clearance", []( block_reader &Reader, cantilever_part &Part, bool &Good ) { Reader.number( Part.clearance, Good ); } },
    { "pin", []( block_reader &Reader, cantilever_part &Part, bool &Good ) { Reader.number( Part.pin, Good ); } },
    { "radius", []( block_reader &Reader, cantilever_part &Part, bool &Good ) { Reader.number( Part.radius, Good ); } },
    { "model", []( block_reader &Reader, cantilever_part &Part, bool &Good ) { Reader.text( Part.model, Good ); } },
    { "girth", []( block_reader &Reader, cantilever_part &Part, bool &Good ) { Reader.number( Part.girth, Good ); } },
    { "solid", []( block_reader &Reader, cantilever_part &Part, bool &Good ) { Reader.number( Part.solid, Good ); } },
    { "steel", []( block_reader &, cantilever_part &Part, bool & ) { Part.steel = true; } },
    { "skin", []( block_reader &Reader, cantilever_part &Part, bool &Good ) { Reader.text( Part.skin, Good ); } },
    { "skin_default", []( block_reader &Reader, cantilever_part &Part, bool &Good ) { Reader.text( Part.skin_default, Good ); } },
    { "eye", []( block_reader &Reader, cantilever_part &Part, bool &Good ) { Reader.number( Part.eye, Good ); } },
    { "hook", []( block_reader &Reader, cantilever_part &Part, bool &Good ) { Reader.number( Part.hook[ 0 ], Good ); Reader.number( Part.hook[ 1 ], Good ); } },
    { "end", []( block_reader &Reader, cantilever_part &Part, bool &Good ) { Reader.number( Part.end[ 0 ], Good ); Reader.number( Part.end[ 1 ], Good ); } },
    { "point", part_point },
    { "pointx", part_point_x },
    { "member", part_member },
    { "holes", part_holes },
} ) };

bool parse_part( block_reader &Reader, std::map<std::string, cantilever_part, std::less<>> &Parts ) {
    cantilever_part part;
    if( false == Reader.name( "part", part.name ) ) { return false; }
    Reader.entry = "part \"" + part.name + "\"";
    auto good { true };
    if( auto const closed { read_block( Reader, "endpart", kPartKeys, part, good ) }; false == Reader.accepted( good, closed, "endpart", bad_value::unless_reported ) ) { return true; }
    store_first( Reader, Parts, part.name, part );
    return true;
}

void registration_item( block_reader &Reader, cantilever_registration &Registration, bool &Good ) {
    cantilever_item item;
    Reader.text( item.part, Good );
    for( auto &value : item.position ) { Reader.number( value, Good ); }
    for( auto &value : item.rotation ) { Reader.number( value, Good ); }
    if( Good ) { Registration.items.push_back( item ); }
}

constexpr auto kRegistrationKeys { std::to_array<item_key<cantilever_registration>>( {
    { "tube", []( block_reader &Reader, cantilever_registration &Registration, bool &Good ) { Reader.number( Registration.tube, Good ); } },
    { "clamp", []( block_reader &Reader, cantilever_registration &Registration, bool &Good ) { Reader.number( Registration.clamp, Good ); } },
    { "item", registration_item },
} ) };

bool parse_registration( block_reader &Reader, std::map<std::string, cantilever_registration, std::less<>> &Registrations ) {
    cantilever_registration registration;
    if( false == Reader.name( "registration", registration.name ) ) { return false; }
    Reader.entry = "registration \"" + registration.name + "\"";
    auto good { true };
    if( auto const closed { read_block( Reader, "endregistration", kRegistrationKeys, registration, good ) }; false == Reader.accepted( good, closed, "endregistration", bad_value::unless_reported ) ) { return true; }
    store_first( Reader, Registrations, registration.name, registration );
    return true;
}

void scheme_tube_steps( block_reader &Reader, cantilever_scheme &Scheme, bool &Good ) {
    double value { 0.0 };
    while( Reader.index < Reader.count && to_number( Reader.tokens[ Reader.index ], value ) ) { Scheme.tube_steps.push_back( value ); ++Reader.index; }
    if( Scheme.tube_steps.empty() ) { Good = false; }
    std::ranges::sort(Scheme.tube_steps );
}

void scheme_mount( block_reader &Reader, cantilever_scheme &Scheme, bool &Good ) {
    auto const which { Reader.index < Reader.count ? Reader.tokens[ Reader.index++ ] : std::string() };
    if( which == "stay" ) { Reader.number( Scheme.mount_stay, Good ); }
    else if( which == "strut" ) { Reader.number( Scheme.mount_strut, Good ); }
    else if( which == "steady" ) { Reader.number( Scheme.mount_steady, Good ); Scheme.steady_mounted = true; }
    else if( which == "upper" ) { Reader.number( Scheme.mount_upper, Good ); Scheme.upper_mounted = true; }
    else { Reader.report( Reader.entry, "unknown mount \"" + which + "\"" ); Good = false; }
}

void scheme_role( block_reader &Reader, cantilever_scheme &Scheme, bool &Good ) {
    if( Reader.index + 1 < Reader.count ) { Scheme.roles[ Reader.tokens[ Reader.index ] ] = Reader.tokens[ Reader.index + 1 ]; Reader.index += 2; } else { Good = false; }
}

constexpr auto kSchemeKeys { std::to_array<item_key<cantilever_scheme>>( {
    { "reach", []( block_reader &Reader, cantilever_scheme &Scheme, bool &Good ) { Reader.number( Scheme.reach_min, Good ); Reader.number( Scheme.reach_max, Good ); } },
    { "height", []( block_reader &Reader, cantilever_scheme &Scheme, bool &Good ) { Reader.number( Scheme.height, Good ); } },
    { "registration", []( block_reader &Reader, cantilever_scheme &Scheme, bool &Good ) { Reader.text( Scheme.registration, Good ); } },
    { "assembly", []( block_reader &Reader, cantilever_scheme &Scheme, bool &Good ) { Reader.text( Scheme.assembly, Good ); } },
    { "tube_steps", scheme_tube_steps },
    { "tube_prefer", []( block_reader &Reader, cantilever_scheme &Scheme, bool &Good ) { Reader.number( Scheme.tube_prefer, Good ); } },
    { "mount", scheme_mount },
    { "role", scheme_role },
    { "pulloff", []( block_reader &, cantilever_scheme &Scheme, bool & ) { Scheme.pulloff = true; Scheme.steady_mounted = true; } },
} ) };

void parse_scheme( block_reader &Reader, std::map<std::pair<int, int>, cantilever_scheme> &Schemes ) {
    auto const &tokens { Reader.tokens };
    auto const index { Reader.index };
    cantilever_scheme scheme;
    auto good { true };
    double card { 0.0 };
    double execution { 0.0 };
    auto const name { ( index < Reader.count ? tokens[ index ] : std::string() ) + ( index + 1 < Reader.count ? " " + tokens[ index + 1 ] : std::string() ) };
    Reader.entry = "scheme \"" + name + "\"";
    Reader.number( card, good );
    Reader.number( execution, good );
    scheme.card = static_cast<int>( card );
    scheme.execution = static_cast<int>( execution );
    if( auto const closed { read_block( Reader, "endscheme", kSchemeKeys, scheme, good ) }; false == Reader.accepted( good, closed, "endscheme", bad_value::unless_reported ) ) { return; }
    auto const key { std::make_pair( scheme.card, scheme.execution ) };
    store_first( Reader, Schemes, key, scheme );
}

void line_description( block_reader &Reader, catenary::earthing_line &Line, bool &Good ) {
    // description <words...> enddescription
    std::string text;
    while( Reader.index < Reader.count && Reader.tokens[ Reader.index ] != "enddescription" ) { text += ( text.empty() ? "" : " " ) + Reader.tokens[ Reader.index++ ]; }
    if( Reader.index < Reader.count ) { ++Reader.index; } else { Good = false; }
    Line.description = text;
}

void line_arms( block_reader &Reader, catenary::earthing_line &Line, bool &Good ) {
    // arms <arm> ... (up to the next keyword - names of the entries earthing_arm)
    static std::set<std::string, std::less<>> const keywords { "endearthing_line", "diameter", "feeder", "description", "arms", "insulator", "insulator_new",
        "mass", "tension", "gantry", "gantry_arm", "brackets", "jumper", "guide", "chain" };
    while( Reader.index < Reader.count && false == keywords.contains( Reader.tokens[ Reader.index ] ) ) { Line.arms.push_back( Reader.tokens[ Reader.index++ ] ); }
    if( Line.arms.empty() ) { Good = false; }
}

// insulator <part> wire <z>
void line_insulator( block_reader &Reader, std::string &Part, double &Wire, bool &Good ) {
    Reader.text( Part, Good );
    if( Reader.index < Reader.count && Reader.tokens[ Reader.index ] == "wire" ) { ++Reader.index; Reader.number( Wire, Good ); } else { Good = false; }
}

void line_gantry( block_reader &Reader, catenary::earthing_line &Line, bool &Good ) {
    // gantry <part> top <m> wire <x> <y> <z>
    Reader.text( Line.gantry_part, Good );
    if( Reader.index < Reader.count && Reader.tokens[ Reader.index ] == "top" ) { ++Reader.index; Reader.number( Line.gantry_top, Good ); }
    if( Reader.index < Reader.count && Reader.tokens[ Reader.index ] == "wire" ) { ++Reader.index; for( auto &value : Line.gantry_wire ) { Reader.number( value, Good ); } }
}

void line_gantry_arm( block_reader &Reader, catenary::earthing_line &Line, bool &Good ) {
    // gantry_arm <model> drop <m> wire <x> <y> <z>
    Reader.text( Line.gantry_arm, Good );
    if( Reader.index < Reader.count && Reader.tokens[ Reader.index ] == "drop" ) { ++Reader.index; Reader.number( Line.gantry_arm_drop, Good ); }
    if( Reader.index < Reader.count && Reader.tokens[ Reader.index ] == "wire" ) { ++Reader.index; for( auto &value : Line.gantry_arm_wire ) { Reader.number( value, Good ); } }
}

void line_jumper( block_reader &Reader, catenary::earthing_line &Line, bool &Good ) {
    // jumper diameter <m> along <m> drop <m>
    auto const &tokens { Reader.tokens };
    while( Reader.index + 1 < Reader.count && ( tokens[ Reader.index ] == "diameter" || tokens[ Reader.index ] == "along" || tokens[ Reader.index ] == "drop" || tokens[ Reader.index ] == "rise" ) ) {
        auto const &which { tokens[ Reader.index++ ] };
        auto *jumper { &Line.jumper_drop };
        if( which == "diameter" ) { jumper = &Line.jumper_diameter; }
        else if( which == "along" ) { jumper = &Line.jumper_along; }
        else if( which == "rise" ) { jumper = &Line.jumper_rise; }
        Reader.number( *jumper, Good );
    }
}

void line_guide( block_reader &Reader, catenary::earthing_line &Line, bool &Good ) {
    // guide <part> x y z [x y z ...]
    auto const &tokens { Reader.tokens };
    std::string part;
    Reader.text( part, Good );
    std::array<double, 3> point;
    while( Reader.index + 2 < Reader.count && to_number( tokens[ Reader.index ], point[ 0 ] ) && to_number( tokens[ Reader.index + 1 ], point[ 1 ] ) && to_number( tokens[ Reader.index + 2 ], point[ 2 ] ) ) {
        Line.guides[ part ].push_back( point );
        Reader.index += 3;
    }
}

void line_chain( block_reader &Reader, catenary::earthing_line &Line, bool &Good ) {
    auto const &tokens { Reader.tokens };
    std::string kind;
    if( Reader.index < Reader.count ) { kind = tokens[ Reader.index++ ]; Line.chains[ kind ]; } else { Good = false; }
    // parts up to the next keyword: pairs name - length
    double value { 0.0 };
    while( Reader.index + 1 < Reader.count && to_number( tokens[ Reader.index + 1 ], value ) && tokens[ Reader.index ] != "chain" && tokens[ Reader.index ] != "endearthing_line" ) {
        catenary::earthing_link link;
        link.part = tokens[ Reader.index ];
        if( false == link.part.empty() && link.part.back() == '~' ) { link.reversed = true; link.part.pop_back(); }
        link.length = value;
        Line.chains[ kind ].push_back( link );
        Reader.index += 2;
    }
}

constexpr auto kEarthingLineKeys { std::to_array<item_key<catenary::earthing_line>>( {
    { "diameter", []( block_reader &Reader, catenary::earthing_line &Line, bool &Good ) { Reader.number( Line.diameter, Good ); } },
    { "feeder", []( block_reader &, catenary::earthing_line &Line, bool & ) { Line.feeder = true; } },
    { "lpn", []( block_reader &, catenary::earthing_line &Line, bool & ) { Line.lpn = true; } },
    { "lpn_through", []( block_reader &Reader, catenary::earthing_line &Line, bool &Good ) { Reader.text( Line.lpn_through, Good ); } },
    { "lpn_strain", []( block_reader &Reader, catenary::earthing_line &Line, bool &Good ) { Reader.text( Line.lpn_strain, Good ); } },
    { "description", line_description },
    { "arms", line_arms },
    { "insulator", []( block_reader &Reader, catenary::earthing_line &Line, bool &Good ) { line_insulator( Reader, Line.insulator, Line.insulator_wire, Good ); } },
    { "insulator_new", []( block_reader &Reader, catenary::earthing_line &Line, bool &Good ) { line_insulator( Reader, Line.insulator_new, Line.insulator_new_wire, Good ); } },
    { "mass", []( block_reader &Reader, catenary::earthing_line &Line, bool &Good ) { Reader.number( Line.mass, Good ); } },
    { "tension", []( block_reader &Reader, catenary::earthing_line &Line, bool &Good ) { Reader.number( Line.tension, Good ); } },
    { "gantry", line_gantry },
    { "gantry_arm", line_gantry_arm },
    { "brackets", []( block_reader &Reader, catenary::earthing_line &Line, bool &Good ) { Reader.text( Line.brackets, Good ); } },
    { "jumper", line_jumper },
    { "guide", line_guide },
    { "chain", line_chain },
} ) };

bool parse_earthing_line( block_reader &Reader, cantilever_catalog const &Catalog, std::vector<catenary::earthing_line> &Lines ) {
    // earthing_line <name> diameter <m> mass <kg/m> tension <daN> chain <kind> <part> <m> ... endearthing_line
    catenary::earthing_line line;
    if( false == Reader.name( "earthing_line", line.name ) ) { return false; }
    Reader.entry = "earthing_line \"" + line.name + "\"";
    auto good { true };
    if( auto const closed { read_block( Reader, "endearthing_line", kEarthingLineKeys, line, good ) }; false == Reader.accepted( good, closed, "endearthing_line", bad_value::unless_reported ) ) { return true; }
    if( Catalog.earthing_line( line.name ) != nullptr ) { Reader.report( Reader.entry, "defined more than once, the first definition stays" ); return true; }
    Lines.push_back( line );
    return true;
}

void lpn_model_path( block_reader &Reader, catenary::lpn_model &Model, bool &Good ) {
    if( Reader.index < Reader.count ) { Model.model = Reader.tokens[ Reader.index++ ]; std::ranges::replace(Model.model, '\\', '/' ); } else { Good = false; }
}

void lpn_wire( block_reader &Reader, catenary::lpn_model &Model, bool &Good ) {
    std::array<double, 3> point {};
    for( auto &value : point ) { Reader.number( value, Good ); }
    Model.wires.push_back( point );
}

void lpn_mount_point( block_reader &Reader, catenary::lpn_model &Model, bool &Good ) {
    catenary::lpn_model::pivot pivot;
    for( auto &value : pivot.position ) { Reader.number( value, Good ); }
    if( Good && Reader.index < Reader.count && Reader.tokens[ Reader.index ] == "axes" ) {
        ++Reader.index;
        for( auto &value : pivot.axes ) { Reader.number( value, Good ); }
    }
    Model.mounts.push_back( pivot );
}

constexpr auto kLpnKeys { std::to_array<item_key<catenary::lpn_model>>( {
    { "model", lpn_model_path },
    { "through", []( block_reader &, catenary::lpn_model &Model, bool & ) { Model.strain = false; } },
    { "strain", []( block_reader &, catenary::lpn_model &Model, bool & ) { Model.strain = true; } },
    { "high", []( block_reader &, catenary::lpn_model &Model, bool & ) { Model.high = true; } },
    { "arrester", []( block_reader &, catenary::lpn_model &Model, bool & ) { Model.arrester = true; } },
    { "swing", []( block_reader &, catenary::lpn_model &Model, bool & ) { Model.swing = true; } },
    { "terminal", []( block_reader &, catenary::lpn_model &Model, bool & ) { Model.terminal = true; } },
    { "wire", lpn_wire },
    { "mount", lpn_mount_point },
} ) };

bool parse_lpn( block_reader &Reader, std::map<std::string, catenary::lpn_model, std::less<>> &Models ) {
    // lpn <name> model <path> through|strain [high] [arrester] wire <x> <y> <z> ... endlpn
    catenary::lpn_model model;
    if( false == Reader.name( "lpn", model.name ) ) { return false; }
    Reader.entry = "lpn \"" + model.name + "\"";
    auto good { true };
    auto const closed { read_block( Reader, "endlpn", kLpnKeys, model, good ) };
    if( good && closed && ( model.model.empty() || model.wires.empty() || ( ( model.strain || model.terminal ) && model.wires.size() % 2 != 0 ) ) ) {
        Reader.report( Reader.entry, "needs \"model\" and its wires (a strain one an even number of them)" );
        good = false;
    }
    if( false == Reader.accepted( good, closed, "endlpn", bad_value::never ) ) { return true; }
    store_first( Reader, Models, model.name, model );
    return true;
}

constexpr auto kDisconnectorUnitKeys { std::to_array<item_key<catenary::disconnector_unit>>( {
    { "base", []( block_reader &Reader, catenary::disconnector_unit &Unit, bool &Good ) { Reader.text( Unit.base, Good ); } },
    { "cradle", []( block_reader &Reader, catenary::disconnector_unit &Unit, bool &Good ) { Reader.text( Unit.cradle, Good ); } },
    { "insulator", []( block_reader &Reader, catenary::disconnector_unit &Unit, bool &Good ) { Reader.text( Unit.insulator, Good ); } },
    { "swing", []( block_reader &Reader, catenary::disconnector_unit &Unit, bool &Good ) { for( auto &value : Unit.swing ) { Reader.number( value, Good ); } } },
    { "push", []( block_reader &Reader, catenary::disconnector_unit &Unit, bool &Good ) { for( auto &value : Unit.push ) { Reader.number( value, Good ); } } },
    { "push_end", []( block_reader &Reader, catenary::disconnector_unit &Unit, bool &Good ) { for( auto &value : Unit.push_end ) { Reader.number( value, Good ); } } },
    { "rod", []( block_reader &Reader, catenary::disconnector_unit &Unit, bool &Good ) { for( auto &value : Unit.rod ) { Reader.number( value, Good ); } } },
    { "wire_in", []( block_reader &Reader, catenary::disconnector_unit &Unit, bool &Good ) { Unit.wires = true; for( auto &value : Unit.wire_in ) { Reader.number( value, Good ); } } },
    { "wire_out", []( block_reader &Reader, catenary::disconnector_unit &Unit, bool &Good ) { Unit.wires = true; for( auto &value : Unit.wire_out ) { Reader.number( value, Good ); } } },
    { "wire_ground", []( block_reader &Reader, catenary::disconnector_unit &Unit, bool &Good ) { Unit.wires = true; Unit.ground = true; for( auto &value : Unit.wire_ground ) { Reader.number( value, Good ); } } },
} ) };

bool parse_disconnector_unit( block_reader &Reader, std::vector<catenary::disconnector_unit> &Units ) {
    catenary::disconnector_unit unit;
    if( false == Reader.name( "disconnector_unit", unit.name ) ) { return false; }
    Reader.entry = "disconnector_unit \"" + unit.name + "\"";
    auto good { true };
    auto const closed { read_block( Reader, "enddisconnector_unit", kDisconnectorUnitKeys, unit, good ) };
    if( good && closed && ( unit.base.empty() || unit.cradle.empty() || unit.insulator.empty() ) ) {
        Reader.report( Reader.entry, R"(needs "base", "cradle" and "insulator")" );
        good = false;
    }
    if( false == Reader.accepted( good, closed, "enddisconnector_unit", bad_value::never ) ) { return true; }
    Units.push_back( unit );
    return true;
}

void mounting_screw( block_reader &Reader, std::vector<std::pair<double, std::string>> &Screws, bool &Good ) {
    std::pair<double, std::string> screw;
    Reader.number( screw.first, Good );
    Reader.text( screw.second, Good );
    if( Good ) { Screws.push_back( screw ); }
}

constexpr auto kDisconnectorMountingKeys { std::to_array<item_key<catenary::disconnector_mounting>>( {
    { "front", []( block_reader &Reader, catenary::disconnector_mounting &Mounting, bool &Good ) { Reader.text( Mounting.front, Good ); } },
    { "back", []( block_reader &Reader, catenary::disconnector_mounting &Mounting, bool &Good ) { Reader.text( Mounting.back, Good ); } },
    { "skin", []( block_reader &Reader, catenary::disconnector_mounting &Mounting, bool &Good ) { Reader.text( Mounting.skin, Good ); } },
    { "row", []( block_reader &Reader, catenary::disconnector_mounting &Mounting, bool &Good ) { Reader.number( Mounting.rows.emplace_back( 0.0 ), Good ); } },
    { "seat", []( block_reader &Reader, catenary::disconnector_mounting &Mounting, bool &Good ) { for( auto &value : Mounting.seat ) { Reader.number( value, Good ); } } },
    { "shift", []( block_reader &Reader, catenary::disconnector_mounting &Mounting, bool &Good ) { Reader.number( Mounting.shift, Good ); } },
    { "hooks", []( block_reader &Reader, catenary::disconnector_mounting &Mounting, bool &Good ) { mounting_screw( Reader, Mounting.hooks, Good ); } },
    { "rod", []( block_reader &Reader, catenary::disconnector_mounting &Mounting, bool &Good ) { mounting_screw( Reader, Mounting.rods, Good ); } },
    { "clamp", []( block_reader &Reader, catenary::disconnector_mounting &Mounting, bool &Good ) { Reader.text( Mounting.clamp, Good ); } },
    { "nut", []( block_reader &Reader, catenary::disconnector_mounting &Mounting, bool &Good ) { Reader.text( Mounting.nut, Good ); } },
} ) };

bool parse_disconnector_mounting( block_reader &Reader, std::vector<catenary::disconnector_mounting> &Mountings ) {
    catenary::disconnector_mounting mounting;
    if( false == Reader.name( "disconnector_mounting", mounting.name ) ) { return false; }
    Reader.entry = "disconnector_mounting \"" + mounting.name + "\"";
    auto good { true };
    auto const closed { read_block( Reader, "enddisconnector_mounting", kDisconnectorMountingKeys, mounting, good ) };
    if( good && closed && mounting.name != "screws" && ( mounting.front.empty() || mounting.rows.empty() ) ) {
        Reader.report( Reader.entry, R"(needs "front" and "row")" );
        good = false;
    }
    if( false == Reader.accepted( good, closed, "enddisconnector_mounting", bad_value::never ) ) { return true; }
    std::ranges::sort( mounting.rods );
    Mountings.push_back( mounting );
    return true;
}

constexpr auto kDisconnectorDriveKeys { std::to_array<item_key<catenary::disconnector_drive>>( {
    { "body", []( block_reader &Reader, catenary::disconnector_drive &Drive, bool &Good ) { Reader.text( Drive.body, Good ); } },
    { "lever", []( block_reader &Reader, catenary::disconnector_drive &Drive, bool &Good ) { Reader.text( Drive.lever, Good ); } },
    { "skin", []( block_reader &Reader, catenary::disconnector_drive &Drive, bool &Good ) { Reader.text( Drive.skin, Good ); } },
    { "pivot", []( block_reader &Reader, catenary::disconnector_drive &Drive, bool &Good ) { for( auto &value : Drive.pivot ) { Reader.number( value, Good ); } } },
    { "angles", []( block_reader &Reader, catenary::disconnector_drive &Drive, bool &Good ) { for( auto &value : Drive.angles ) { Reader.number( value, Good ); } } },
    { "rod", []( block_reader &Reader, catenary::disconnector_drive &Drive, bool &Good ) { for( auto &value : Drive.rod ) { Reader.number( value, Good ); } } },
    { "foot", []( block_reader &Reader, catenary::disconnector_drive &Drive, bool &Good ) { Reader.number( Drive.feet.emplace_back( 0.0 ), Good ); } },
    { "motor", []( block_reader &, catenary::disconnector_drive &Drive, bool & ) { Drive.motor = true; } },
} ) };

bool parse_disconnector_drive( block_reader &Reader, std::vector<catenary::disconnector_drive> &Drives ) {
    catenary::disconnector_drive drive;
    if( false == Reader.name( "disconnector_drive", drive.name ) ) { return false; }
    Reader.entry = "disconnector_drive \"" + drive.name + "\"";
    auto good { true };
    auto const closed { read_block( Reader, "enddisconnector_drive", kDisconnectorDriveKeys, drive, good ) };
    if( good && closed && drive.body.empty() ) {
        Reader.report( Reader.entry, R"(needs "body")" );
        good = false;
    }
    if( false == Reader.accepted( good, closed, "enddisconnector_drive", bad_value::never ) ) { return true; }
    Drives.push_back( drive );
    return true;
}

void lpn_mount_path( block_reader &Reader, catenary::lpn_mount &Mount, bool &Good ) {
    if( Reader.index < Reader.count ) { Mount.model = Reader.tokens[ Reader.index++ ]; std::ranges::replace( Mount.model, '\\', '/' ); } else { Good = false; }
}

constexpr auto kLpnMountKeys { std::to_array<item_key<catenary::lpn_mount>>( {
    { "model", lpn_mount_path },
    { "width", []( block_reader &Reader, catenary::lpn_mount &Mount, bool &Good ) { Reader.number( Mount.width, Good ); } },
    { "spread", []( block_reader &, catenary::lpn_mount &Mount, bool & ) { Mount.spread = true; } },
    { "gantry", []( block_reader &Reader, catenary::lpn_mount &Mount, bool &Good ) { Mount.gantry = true; for( auto &value : Mount.beam ) { Reader.number( value, Good ); } } },
} ) };

bool parse_lpn_mount( block_reader &Reader, std::vector<catenary::lpn_mount> &Mounts ) {
    // lpn_mount <name> model <path> width <m> [spread] endlpn_mount / lpn_mount <name> model <path> gantry <x> <y> <z> endlpn_mount
    catenary::lpn_mount mount;
    if( false == Reader.name( "lpn_mount", mount.name ) ) { return false; }
    Reader.entry = "lpn_mount \"" + mount.name + "\"";
    auto good { true };
    auto const closed { read_block( Reader, "endlpn_mount", kLpnMountKeys, mount, good ) };
    if( good && closed && ( mount.model.empty() || ( false == mount.gantry && mount.width <= 0.0 ) ) ) {
        Reader.report( Reader.entry, R"(needs "model" and "width" or "gantry")" );
        good = false;
    }
    if( false == Reader.accepted( good, closed, "endlpn_mount", bad_value::never ) ) { return true; }
    if( std::ranges::any_of( Mounts, [ & ]( catenary::lpn_mount const &Other ) { return Other.name == mount.name; } ) ) {
        Reader.report( Reader.entry, "defined more than once, the first definition stays" );
        return true;
    }
    Mounts.push_back( mount );
    return true;
}

void arm_mount( block_reader &Reader, catenary::earthing_arm &Arm, bool &Good ) {
    std::pair<std::string, double> mount;
    Reader.text( mount.first, Good );
    Reader.number( mount.second, Good );
    if( Good ) { Arm.mounts.push_back( mount ); }
}

void arm_profile( block_reader &Reader, catenary::earthing_arm &Arm, bool &Good ) {
    // profile <mounting> <width of the mast> - arms of the old standard by the channel section of the mast
    std::pair<std::string, double> profile;
    Reader.text( profile.first, Good );
    Reader.number( profile.second, Good );
    if( Good ) { Arm.profiles.push_back( profile ); }
}

void arm_earth( block_reader &Reader, catenary::earthing_arm &Arm, bool &Good ) {
    for( auto &value : Arm.earth ) { Reader.number( value, Good ); }
    Arm.has_earth = true;
    std::ranges::copy(Arm.earth, Arm.earth_end.begin() );
}

constexpr auto kEarthingArmKeys { std::to_array<item_key<catenary::earthing_arm>>( {
    { "back", []( block_reader &Reader, catenary::earthing_arm &Arm, bool &Good ) { Reader.text( Arm.back, Good ); } },
    { "body", []( block_reader &Reader, catenary::earthing_arm &Arm, bool &Good ) { Reader.text( Arm.body, Good ); } },
    { "long", []( block_reader &Reader, catenary::earthing_arm &Arm, bool &Good ) { Reader.text( Arm.longer, Good ); } },
    { "wire", []( block_reader &Reader, catenary::earthing_arm &Arm, bool &Good ) { for( auto &value : Arm.wire ) { Reader.number( value, Good ); } } },
    { "plate", []( block_reader &Reader, catenary::earthing_arm &Arm, bool &Good ) { Reader.number( Arm.plate, Good ); } },
    { "turn", []( block_reader &Reader, catenary::earthing_arm &Arm, bool &Good ) { Reader.number( Arm.turn, Good ); } },
    { "back_turn", []( block_reader &Reader, catenary::earthing_arm &Arm, bool &Good ) { Reader.number( Arm.back_turn, Good ); } },
    { "wire_end", []( block_reader &Reader, catenary::earthing_arm &Arm, bool &Good ) { for( auto &value : Arm.wire_end ) { Reader.number( value, Good ); } Arm.has_wire_end = true; } },
    { "earth", arm_earth },
    { "earth_end", []( block_reader &Reader, catenary::earthing_arm &Arm, bool &Good ) { for( auto &value : Arm.earth_end ) { Reader.number( value, Good ); } } },
    { "skin", []( block_reader &Reader, catenary::earthing_arm &Arm, bool &Good ) { Reader.text( Arm.skin, Good ); } },
    { "skin_default", []( block_reader &Reader, catenary::earthing_arm &Arm, bool &Good ) { Reader.text( Arm.skin_default, Good ); } },
    { "mount", arm_mount },
    { "profile", arm_profile },
} ) };

using earthing_arms = std::map<std::string, catenary::earthing_arm, std::less<>>;

bool parse_earthing_arm( block_reader &Reader, std::string const &Token, earthing_arms &Arresters, earthing_arms &Arms ) {
    // earthing_arm <name> [body <arm>] back <back> wire <x> <y> <z> plate <m> mount <mounting> <greatest depth> ... endearthing_arm
    // arrester <name> ... endarrester - horn arrester 7310, the same fields (wire = the point where the cord 9812-6 is attached)
    auto const isarrester { Token == "arrester" };
    auto const ending { "end" + Token };
    catenary::earthing_arm arm;
    if( false == Reader.name( Token, arm.name ) ) { return false; }
    Reader.entry = Token + " \"" + arm.name + "\"";
    auto good { true };
    auto const closed { read_block( Reader, ending, kEarthingArmKeys, arm, good ) };
    if( good && closed && arm.mounts.empty() && arm.profiles.empty() ) { Reader.report( Reader.entry, R"(needs at least one "mount" or "profile")" ); return true; }
    if( false == Reader.accepted( good, closed, ending, bad_value::unless_reported ) ) { return true; }
    std::ranges::sort( arm.mounts, []( auto const &A, auto const &B ) { return A.second < B.second; } );
    store_first( Reader, isarrester ? Arresters : Arms, arm.name, arm );
    return true;
}

// path of the model or of the texture of a mast: the slashes one way
void pole_path( block_reader &Reader, std::string &Value, bool &Good ) {
    Reader.text( Value, Good );
    std::ranges::replace(Value, '\\', '/' );
}

void pole_guy( block_reader &Reader, cantilever_pole &Pole, bool &Good ) {
    std::array<double, 3> point { 0.0, 0.0, 0.0 };
    for( auto &value : point ) { Reader.number( value, Good ); }
    if( Pole.guys.size() < 4 ) { Pole.guys.push_back( point ); }
    else { Reader.report( Reader.entry, "takes up to 4 \"guy\" points, the rest are skipped" ); }
}

constexpr auto kPoleKeys { std::to_array<item_key<cantilever_pole>>( {
    { "model", []( block_reader &Reader, cantilever_pole &Pole, bool &Good ) { pole_path( Reader, Pole.model, Good ); } },
    { "foundation", []( block_reader &Reader, cantilever_pole &Pole, bool &Good ) { pole_path( Reader, Pole.foundation, Good ); } },
    { "skin", []( block_reader &Reader, cantilever_pole &Pole, bool &Good ) { pole_path( Reader, Pole.skin, Good ); } },
    { "foundation_skin", []( block_reader &Reader, cantilever_pole &Pole, bool &Good ) { pole_path( Reader, Pole.foundation_skin, Good ); } },
    { "top", []( block_reader &Reader, cantilever_pole &Pole, bool &Good ) { Reader.number( Pole.top, Good ); } },
    { "length", []( block_reader &Reader, cantilever_pole &Pole, bool &Good ) { Reader.number( Pole.length, Good ); } },
    { "depth", []( block_reader &Reader, cantilever_pole &Pole, bool &Good ) { Reader.number( Pole.depth_top, Good ); Reader.number( Pole.depth_base, Good ); } },
    { "width", []( block_reader &Reader, cantilever_pole &Pole, bool &Good ) { Reader.number( Pole.width, Good ); } },
    { "mount_max", []( block_reader &Reader, cantilever_pole &Pole, bool &Good ) { Reader.number( Pole.mount_max, Good ); } },
    { "mount_min", []( block_reader &Reader, cantilever_pole &Pole, bool &Good ) { Reader.number( Pole.mount_min, Good ); Pole.has_mount_min = true; } },
    { "turn", []( block_reader &Reader, cantilever_pole &Pole, bool &Good ) { Reader.number( Pole.turn, Good ); } },
    { "drop", []( block_reader &Reader, cantilever_pole &Pole, bool &Good ) { Reader.text( Pole.drop, Good ); } },
    { "strut", []( block_reader &Reader, cantilever_pole &Pole, bool &Good ) { Reader.text( Pole.strut, Good ); } },
    { "stay", []( block_reader &Reader, cantilever_pole &Pole, bool &Good ) { Reader.text( Pole.stay, Good ); } },
    { "steady", []( block_reader &Reader, cantilever_pole &Pole, bool &Good ) { Reader.text( Pole.steady, Good ); } },
    { "console", []( block_reader &Reader, cantilever_pole &Pole, bool &Good ) { Reader.text( Pole.console, Good ); } },
    { "steady_console", []( block_reader &Reader, cantilever_pole &Pole, bool &Good ) { Reader.text( Pole.steady_console, Good ); } },
    { "earthing", []( block_reader &Reader, cantilever_pole &Pole, bool &Good ) { Reader.text( Pole.earthing, Good ); } },
    { "earthing_back", []( block_reader &Reader, cantilever_pole &Pole, bool &Good ) { Reader.text( Pole.earthing_back, Good ); } },
    { "earthing_arm", []( block_reader &Reader, cantilever_pole &Pole, bool &Good ) { Reader.text( Pole.earthing_arm, Good ); } },
    { "arrester", []( block_reader &Reader, cantilever_pole &Pole, bool &Good ) { Reader.text( Pole.arrester, Good ); } },
    { "feeder", []( block_reader &, cantilever_pole &Pole, bool & ) { Pole.feeder = true; } },
    { "disconnector", []( block_reader &Reader, cantilever_pole &Pole, bool &Good ) {
        Reader.text( Pole.disconnector, Good );
        if( Pole.disconnector != "hooks" && Pole.disconnector != "rods" ) { Good = false; } } },
    { "arrester_earth", []( block_reader &, cantilever_pole &Pole, bool & ) { Pole.arrester_earth = true; } },
    { "guy", pole_guy },
} ) };

bool parse_pole( block_reader &Reader, std::map<std::string, cantilever_pole, std::less<>> &Poles ) {
    cantilever_pole pole;
    if( false == Reader.name( "pole", pole.name ) ) { return false; }
    Reader.entry = "pole \"" + pole.name + "\"";
    auto good { true };
    auto const closed { read_block( Reader, "endpole", kPoleKeys, pole, good ) };
    if( good && closed && ( pole.length <= 0.0 || pole.depth_top <= 0.0 || pole.depth_base <= 0.0 ) ) {
        Reader.report( Reader.entry, R"(needs "length" and both "depth" values above zero)" ); return true;
    }
    if( false == Reader.accepted( good, closed, "endpole", bad_value::unless_reported ) ) { return true; }
    store_first( Reader, Poles, pole.name, pole );
    return true;
}

constexpr auto kMountKeys { std::to_array<item_key<cantilever_mount>>( {
    { "back", []( block_reader &Reader, cantilever_mount &Mount, bool &Good ) { Reader.text( Mount.back, Good ); } },
    { "console", []( block_reader &Reader, cantilever_mount &Mount, bool &Good ) { Mount.console = true; Reader.number( Mount.console_x[ 0 ], Good ); Reader.number( Mount.console_x[ 1 ], Good ); Reader.number( Mount.console_face, Good ); } },
    { "hinge", []( block_reader &Reader, cantilever_mount &Mount, bool &Good ) { Reader.text( Mount.hinge, Good ); Reader.number( Mount.hinge_eye[ 0 ], Good ); Reader.number( Mount.hinge_eye[ 1 ], Good ); } },
    { "rod", []( block_reader &Reader, cantilever_mount &Mount, bool &Good ) { Reader.text( Mount.rod, Good ); } },
    { "twin", []( block_reader &Reader, cantilever_mount &Mount, bool &Good ) { Reader.text( Mount.twin, Good ); } },
    { "axis", []( block_reader &Reader, cantilever_mount &Mount, bool &Good ) { Reader.number( Mount.point[ 0 ], Good ); Reader.number( Mount.point[ 1 ], Good ); } },
    { "eye", []( block_reader &Reader, cantilever_mount &Mount, bool &Good ) { Reader.number( Mount.point[ 0 ], Good ); Reader.number( Mount.point[ 1 ], Good ); } },
} ) };

bool parse_mount( block_reader &Reader, std::map<std::string, cantilever_mount, std::less<>> &Mounts ) {
    cantilever_mount mount;
    if( false == Reader.name( "mount", mount.name ) ) { return false; }
    Reader.entry = "mount \"" + mount.name + "\"";
    auto good { true };
    if( auto const closed { read_block( Reader, "endmount", kMountKeys, mount, good ) }; false == Reader.accepted( good, closed, "endmount", bad_value::unless_reported ) ) { return true; }
    store_first( Reader, Mounts, mount.name, mount );
    return true;
}

// "skins <path with *> <words after commas>": the path with each of the words in place of the star
void mast_skins( block_reader &Reader, gantry_mast &Mast, bool &Good ) {
    std::string path;
    std::string words;
    Reader.text( path, Good );
    Reader.text( words, Good );
    auto const star { path.find( '*' ) };
    if( false == Good || star == std::string::npos ) { Good = false; return; }
    std::istringstream list { words };
    std::string word;
    while( std::getline( list, word, ',' ) ) { Mast.skins.push_back( path.substr( 0, star ) + word + path.substr( star + 1 ) ); }
}

constexpr auto kMastKeys { std::to_array<item_key<gantry_mast>>( {
    { "model", []( block_reader &Reader, gantry_mast &Mast, bool &Good ) { Reader.text( Mast.model, Good ); std::ranges::replace(Mast.model, '\\', '/' ); } },
    { "width", []( block_reader &Reader, gantry_mast &Mast, bool &Good ) { Reader.number( Mast.width, Good ); } },
    { "length", []( block_reader &Reader, gantry_mast &Mast, bool &Good ) { Reader.number( Mast.length, Good ); } },
    { "height", []( block_reader &Reader, gantry_mast &Mast, bool &Good ) { Reader.number( Mast.height, Good ); } },
    { "mount", []( block_reader &Reader, gantry_mast &Mast, bool &Good ) { Reader.number( Mast.mount_low, Good ); Reader.number( Mast.mount_high, Good ); } },
    { "offset", []( block_reader &Reader, gantry_mast &Mast, bool &Good ) { Reader.number( Mast.offset, Good ); } },
    { "through", []( block_reader &, gantry_mast &Mast, bool & ) { Mast.through = true; } },
    { "end", []( block_reader &, gantry_mast &Mast, bool & ) { Mast.through = false; } },
    { "strut", []( block_reader &Reader, gantry_mast &Mast, bool &Good ) { Reader.text( Mast.strut, Good ); } },
    { "stay", []( block_reader &Reader, gantry_mast &Mast, bool &Good ) { Reader.text( Mast.stay, Good ); } },
    { "steady", []( block_reader &Reader, gantry_mast &Mast, bool &Good ) { Reader.text( Mast.steady, Good ); } },
    { "console", []( block_reader &Reader, gantry_mast &Mast, bool &Good ) { Reader.text( Mast.console, Good ); } },
    { "steady_console", []( block_reader &Reader, gantry_mast &Mast, bool &Good ) { Reader.text( Mast.steady_console, Good ); } },
    { "below_beam", []( block_reader &Reader, gantry_mast &Mast, bool &Good ) { Reader.number( Mast.below_beam, Good ); } },
    { "semi", []( block_reader &Reader, gantry_mast &Mast, bool &Good ) { Reader.number( Mast.semi, Good ); } },
    { "semigantry", []( block_reader &, gantry_mast &Mast, bool & ) { Mast.semigantry = true; } },
    { "beams", []( block_reader &Reader, gantry_mast &Mast, bool &Good ) { Reader.text( Mast.beams, Good ); } },
    { "sides", []( block_reader &Reader, gantry_mast &Mast, bool &Good ) { double sides { 1.0 }; Reader.number( sides, Good ); Mast.sides = ( sides > 1.5 ? 2 : 1 ); } },
    { "turn", []( block_reader &Reader, gantry_mast &Mast, bool &Good ) { Reader.number( Mast.turn, Good ); } },
    { "drop", []( block_reader &Reader, gantry_mast &Mast, bool &Good ) { Reader.text( Mast.drop, Good ); } },
    { "socket", []( block_reader &Reader, gantry_mast &Mast, bool &Good ) { Reader.text( Mast.socket, Good ); } },
    { "skins", mast_skins },
} ) };

// half-portal: the beam in the model of the mast - in the catalogue a single element without a model, under the name of the mast
void register_semi_beam( block_reader const &Reader, gantry_mast const &Mast, std::map<std::string, gantry_beam, std::less<>> &Beams ) {
    gantry_beam integrated;
    integrated.name = Mast.name;
    integrated.span = Mast.semi;
    integrated.drop = Mast.drop;
    integrated.single = true;
    integrated.semi = true;
    if( false == Beams.try_emplace( Mast.name, integrated ).second ) { Reader.report( Reader.entry, "is a semi-gantry with the name of a beam; its beam isn't registered" ); }
}

// a mast of a portal with mountings of a cantilever is a mast for cantilevers too (under the same name): without a model - the portal
// puts it; the depth towards the track is the dimension along the beam, the mountings at most under the beam of the lower level
void register_mast_pole( block_reader const &Reader, gantry_mast const &Mast, std::map<std::string, cantilever_pole, std::less<>> &Poles ) {
    cantilever_pole pole;
    pole.name = Mast.name;
    pole.gantry = true;
    pole.top = Mast.height;
    pole.length = Mast.height;
    // the wall of the mast on the side of the track where the beam ends (gantry_beam_ends: axis + offset) - report 2026-10-22:
    // with length (0.60) the mountings stood ~0.18 m before the wall of the mast
    pole.depth_base = Mast.offset > 0.0 ? 2.0 * Mast.offset : Mast.length;
    pole.depth_top = pole.depth_base;
    pole.mast_low = Mast.mount_low;
    pole.mast_high = Mast.mount_high > 0.0 ? Mast.mount_high : Mast.mount_low;
    pole.below_beam = Mast.below_beam;
    pole.mount_max = Mast.mount_low - Mast.below_beam;
    pole.strut = Mast.strut;
    pole.stay = Mast.stay;
    pole.steady = Mast.steady;
    pole.console = Mast.console;
    pole.steady_console = Mast.steady_console;
    if( false == Poles.try_emplace( Mast.name, pole ).second ) { Reader.report( Reader.entry, "has the name of a pole, it can't carry cantilevers" ); }
}

// structures of portals: mast <name> model … endmast
bool parse_mast( block_reader &Reader, std::map<std::string, gantry_mast, std::less<>> &Masts, std::map<std::string, gantry_beam, std::less<>> &Beams, std::map<std::string, cantilever_pole, std::less<>> &Poles ) {
    gantry_mast mast;
    if( false == Reader.name( "mast", mast.name ) ) { return false; }
    Reader.entry = "mast \"" + mast.name + "\"";
    auto good { true };
    if( auto const closed { read_block( Reader, "endmast", kMastKeys, mast, good ) }; false == Reader.accepted( good, closed, "endmast", bad_value::always ) ) { return true; }
    if( mast.model.empty() || mast.mount_low <= 0.0 ) { Reader.report( Reader.entry, R"(needs "model" and "mount")" ); return true; }
    if( false == Masts.try_emplace( mast.name, mast ).second ) { Reader.report( Reader.entry, "defined more than once, the first definition stays" ); return true; }
    if( mast.semi > 0.0 ) { register_semi_beam( Reader, mast, Beams ); }
    if( false == mast.strut.empty() && false == mast.stay.empty() ) { register_mast_pole( Reader, mast, Poles ); }
    return true;
}

constexpr auto kBeamKeys { std::to_array<item_key<gantry_beam>>( {
    { "model", []( block_reader &Reader, gantry_beam &Beam, bool &Good ) { Reader.text( Beam.model, Good ); std::ranges::replace(Beam.model, '\\', '/' ); } },
    { "span", []( block_reader &Reader, gantry_beam &Beam, bool &Good ) { Reader.number( Beam.span, Good ); } },
    { "drop", []( block_reader &Reader, gantry_beam &Beam, bool &Good ) { Reader.text( Beam.drop, Good ); } },
    { "single", []( block_reader &, gantry_beam &Beam, bool & ) { Beam.single = true; } },
    { "turn", []( block_reader &Reader, gantry_beam &Beam, bool &Good ) { Reader.number( Beam.turn, Good ); } },
    { "named", []( block_reader &, gantry_beam &Beam, bool & ) { Beam.named = true; } },
    { "gap", []( block_reader &Reader, gantry_beam &Beam, bool &Good ) { Reader.number( Beam.gap, Good ); } },
} ) };

// structures of portals: beam <name> model … endbeam
bool parse_beam( block_reader &Reader, std::map<std::string, gantry_beam, std::less<>> &Beams ) {
    gantry_beam beam;
    if( false == Reader.name( "beam", beam.name ) ) { return false; }
    Reader.entry = "beam \"" + beam.name + "\"";
    auto good { true };
    if( auto const closed { read_block( Reader, "endbeam", kBeamKeys, beam, good ) }; false == Reader.accepted( good, closed, "endbeam", bad_value::always ) ) { return true; }
    if( beam.model.empty() || beam.span <= 0.0 ) { Reader.report( Reader.entry, R"(needs "model" and "span")" ); return true; }
    if( false == Beams.try_emplace( beam.name, beam ).second ) { Reader.report( Reader.entry, "defined more than once, the first definition stays" ); }
    return true;
}

// a girder while it is read: the parts and the numbers of bays it is made in
struct girder_entry {
    std::string name;
    std::string drop;
    gantry_girder parts;
    double least { 0.0 };
    double most { 0.0 };
};

template <std::string gantry_girder::*Part>
void girder_part( block_reader &Reader, girder_entry &Girder, bool &Good ) {
    auto &model { Girder.parts.*Part };
    Reader.text( model, Good );
    std::ranges::replace( model, '\\', '/' );
}

constexpr auto kGirderKeys { std::to_array<item_key<girder_entry>>( {
    { "start", girder_part<&gantry_girder::start> },
    { "finish", girder_part<&gantry_girder::finish> },
    { "bay", girder_part<&gantry_girder::bay> },
    { "middle", girder_part<&gantry_girder::middle> },
    { "pin", girder_part<&gantry_girder::pin> },
    { "brace", []( block_reader &Reader, girder_entry &Girder, bool &Good ) {
        girder_part<&gantry_girder::brace>( Reader, Girder, Good );
        double step { 0.0 };
        Reader.number( step, Good );
        Girder.parts.step = std::max( 1, static_cast<int>( step ) ); } },
    { "cell", []( block_reader &Reader, girder_entry &Girder, bool &Good ) { Reader.number( Girder.parts.cell, Good ); } },
    { "ends", []( block_reader &Reader, girder_entry &Girder, bool &Good ) { Reader.number( Girder.parts.head, Good ); Reader.number( Girder.parts.tail, Good ); } },
    { "bays", []( block_reader &Reader, girder_entry &Girder, bool &Good ) { Reader.number( Girder.least, Good ); Reader.number( Girder.most, Good ); } },
    { "drop", []( block_reader &Reader, girder_entry &Girder, bool &Good ) { Reader.text( Girder.drop, Good ); } },
} ) };

// structures of portals: girder <name> start … endgirder; a beam "<name>-<bays>" for each number of bays
bool parse_girder( block_reader &Reader, std::map<std::string, gantry_beam, std::less<>> &Beams ) {
    girder_entry girder;
    if( false == Reader.name( "girder", girder.name ) ) { return false; }
    Reader.entry = "girder \"" + girder.name + "\"";
    auto good { true };
    if( auto const closed { read_block( Reader, "endgirder", kGirderKeys, girder, good ) }; false == Reader.accepted( good, closed, "endgirder", bad_value::always ) ) { return true; }
    auto const &parts { girder.parts };
    auto const least { static_cast<int>( girder.least ) };
    auto const most { std::min( static_cast<int>( girder.most ), 200 ) };
    if( parts.start.empty() || parts.finish.empty() || parts.bay.empty() || parts.middle.empty() || parts.cell <= 0.0 || least < 1 || most < least ) {
        Reader.report( Reader.entry, R"(needs "start", "finish", "bay", "middle", "cell" and "bays")" );
        return true;
    }
    for( auto bays { least }; bays <= most; ++bays ) {
        gantry_beam beam;
        beam.name = std::format( "{}-{}", girder.name, bays );
        beam.drop = girder.drop;
        beam.named = true;
        beam.span = parts.head + parts.tail + parts.cell * bays;
        beam.girder = parts;
        beam.girder->bays = bays;
        if( false == Beams.try_emplace( beam.name, beam ).second ) { Reader.report( Reader.entry, "beam \"" + beam.name + "\" defined more than once, the first definition stays" ); }
    }
    return true;
}

// number of the arguments from the description of the block; "line" has one of three ways after its first point. false for an unknown block
bool wanted_arguments( block_reader const &Reader, std::string const &Op, std::size_t &Wanted ) {
    if( Op == "line" ) {
        Wanted = 3;
        if( Reader.index + 2 < Reader.count ) {
            auto const &how { Reader.tokens[ Reader.index + 2 ] };
            if( how == "dir" ) { Wanted += 2; }
            else if( how == "toward" || how == "along" ) { Wanted += 1; }
        }
        return true;
    }
    auto const signature { step_signature( Op ) };
    if( signature == nullptr ) { return false; }
    Wanted = signature->size();
    return true;
}

// block of the way of assembly with its arguments; false spoils the entry
bool assembly_step( block_reader &Reader, cantilever_step &Step, cantilever_assembly &Assembly, std::vector<std::size_t> &Open ) {
    std::size_t wanted { 0 };
    if( false == wanted_arguments( Reader, Step.op, wanted ) ) { Reader.report( Reader.entry, "unknown step \"" + Step.op + "\"" ); return false; }
    for( std::size_t word = 0; word < wanted && Reader.index < Reader.count; ++word ) { Step.words.push_back( Reader.tokens[ Reader.index++ ] ); }
    if( std::string reason; Step.words.size() != wanted || false == valid_step( Step.op, Step.words, reason ) ) {
        Reader.report( Reader.entry, "step \"" + Step.op + "\": " + ( reason.empty() ? std::string( "missing arguments" ) : reason ) );
        return false;
    }
    if( Step.op == "repeat" ) { Open.push_back( Assembly.steps.size() ); }
    if( Step.op == "endrepeat" ) {
        if( Open.empty() ) { Reader.report( Reader.entry, R"("endrepeat" without "repeat")" ); return false; }
        Assembly.steps[ Open.back() ].end = Assembly.steps.size() + 1;
        Open.pop_back();
    }
    Assembly.steps.push_back( Step );
    return true;
}

bool parse_assembly( block_reader &Reader, std::map<std::string, cantilever_assembly, std::less<>> &Assemblies ) {
    cantilever_assembly assembly;
    if( false == Reader.name( "assembly", assembly.name ) ) { return false; }
    Reader.entry = "assembly \"" + assembly.name + "\"";
    auto good { true };
    auto closed { false };
    std::vector<std::size_t> open;
    while( Reader.index < Reader.count && good && false == closed ) {
        cantilever_step step;
        step.op = Reader.tokens[ Reader.index++ ];
        if( step.op == "endassembly" ) { closed = true; }
        else if( false == assembly_step( Reader, step, assembly, open ) ) { good = false; }
    }
    if( good && closed && false == open.empty() ) { Reader.report( Reader.entry, R"("repeat" without "endrepeat")" ); return true; }
    if( false == Reader.accepted( good, closed, "endassembly", bad_value::never ) ) { return true; }
    store_first( Reader, Assemblies, assembly.name, assembly );
    return true;
}

bool parse_models( block_reader &Reader, std::string &Models ) {
    if( Reader.index >= Reader.count ) { Reader.report( "", "\"models\" without a path" ); return false; }
    Models = Reader.tokens[ Reader.index++ ];
    std::ranges::replace(Models, '\\', '/' );
    if( Models.back() != '/' ) { Models += '/'; }
    return true;
}

void rules_pulloff_drop( block_reader &Reader, cantilever_rules &Rules, bool &Good ) {
    // pulloff_drop <number of pairs> a b a b ...
    double pairs { 0.0 };
    Reader.number( pairs, Good );
    Rules.pulloff_drop.clear();
    int k { 0 };
    while( Good && k < static_cast<int>( pairs ) ) {
        double a { 0.0 };
        double b { 0.0 };
        Reader.number( a, Good ); Reader.number( b, Good );
        Rules.pulloff_drop.emplace_back( a, b );
        ++k;
    }
    std::ranges::sort(Rules.pulloff_drop );
}

constexpr auto kRulesKeys { std::to_array<item_key<cantilever_rules>>( {
    { "stay_gap", []( block_reader &Reader, cantilever_rules &Rules, bool &Good ) { Reader.number( Rules.stay_gap_min, Good ); Reader.number( Rules.stay_gap, Good ); Reader.number( Rules.stay_gap_max, Good ); } },
    { "clamp_margin", []( block_reader &Reader, cantilever_rules &Rules, bool &Good ) { Reader.number( Rules.clamp_margin, Good ); } },
    { "cord_clamp_inset", []( block_reader &Reader, cantilever_rules &Rules, bool &Good ) { Reader.number( Rules.cord_clamp_inset, Good ); } },
    { "umbrella_spread", []( block_reader &Reader, cantilever_rules &Rules, bool &Good ) { Reader.number( Rules.umbrella_spread, Good ); } },
    { "pulloff_drop", rules_pulloff_drop },
} ) };

void parse_rules( block_reader &Reader, cantilever_rules &Rules ) {
    auto good { true };
    auto changed { Rules };
    Reader.entry = "rules";
    if( auto const closed { read_block( Reader, "endrules", kRulesKeys, changed, good ) }; false == Reader.accepted( good, closed, "endrules", bad_value::unless_reported ) ) { return; }
    Rules = changed;
}

// consistency: a scheme has to name existing parts and an existing set of arms
void check_references( block_reader const &Reader, cantilever_catalog const &Catalog, std::map<std::string, cantilever_registration, std::less<>> const &Registrations,
    std::map<std::string, cantilever_assembly, std::less<>> const &Assemblies ) {
    auto const &parts { Catalog.parts() };
    for( auto const &[ key, scheme ] : Catalog.schemes() ) {
        auto const entry { std::format( R"(scheme "{} {}")", scheme.card, scheme.execution ) };
        if( false == scheme.registration.empty() && !Registrations.contains( scheme.registration ) ) { Reader.report( entry, "unknown registration \"" + scheme.registration + "\"" ); }
        if( !Assemblies.contains( scheme.assembly ) ) { Reader.report( entry, "unknown assembly \"" + scheme.assembly + "\"" ); }
        for( auto const &[ role, partname ] : scheme.roles ) {
            if( !parts.contains( partname ) ) { Reader.report( entry, "role \"" + role + "\" uses unknown part \"" + partname + "\"" ); }
        }
    }
    for( auto const &[ name, part ] : parts ) {
        for( auto const &member : part.members ) {
            if( !parts.contains( member.part ) ) { Reader.report( "part \"" + name + "\"", "member uses unknown part \"" + member.part + "\"" ); }
        }
    }
}

} // namespace

void cantilever_catalog::parse( std::vector<std::string> const &Tokens, std::string const &Source, std::vector<std::string> &Errors ) {

    block_reader reader { Tokens, Source, Errors };
    while( reader.index < reader.count ) {
        auto const &token { Tokens[ reader.index++ ] };
        auto more { true };
        if( token == "part" ) { more = parse_part( reader, m_parts ); }
        else if( token == "registration" ) { more = parse_registration( reader, m_registrations ); }
        else if( token == "scheme" ) { parse_scheme( reader, m_schemes ); }
        else if( token == "earthing_line" ) { more = parse_earthing_line( reader, *this, m_earthing_lines ); }
        else if( token == "lpn" ) { more = parse_lpn( reader, m_lpn_models ); }
        else if( token == "disconnector_unit" ) { more = parse_disconnector_unit( reader, m_disconnector_units ); }
        else if( token == "disconnector_mounting" ) { more = parse_disconnector_mounting( reader, m_disconnector_mountings ); }
        else if( token == "disconnector_drive" ) { more = parse_disconnector_drive( reader, m_disconnector_drives ); }
        else if( token == "lpn_mount" ) { more = parse_lpn_mount( reader, m_lpn_mounts ); }
        else if( token == "earthing_arm" || token == "arrester" ) { more = parse_earthing_arm( reader, token, m_arresters, m_earthing_arms ); }
        else if( token == "pole" ) { more = parse_pole( reader, m_poles ); }
        else if( token == "mount" ) { more = parse_mount( reader, m_mounts ); }
        else if( token == "mast" ) { more = parse_mast( reader, m_masts, m_beams, m_poles ); }
        else if( token == "beam" ) { more = parse_beam( reader, m_beams ); }
        else if( token == "girder" ) { more = parse_girder( reader, m_beams ); }
        else if( token == "assembly" ) { more = parse_assembly( reader, m_assemblies ); }
        else if( token == "models" ) { more = parse_models( reader, m_models ); }
        else if( token == "rules" ) { parse_rules( reader, m_rules ); }
        else { reader.report( "", "unexpected token \"" + token + "\"" ); }
        if( false == more ) { break; }
    }
    check_references( reader, *this, m_registrations, m_assemblies );
}

bool cantilever_catalog::load( std::string const &Filename, std::vector<std::string> &Errors ) {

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

cantilever_part const *cantilever_catalog::part( std::string const &Name ) const {
    auto const lookup { m_parts.find( Name ) };
    return ( lookup != m_parts.end() ? &lookup->second : nullptr );
}

cantilever_registration const *cantilever_catalog::registration( std::string const &Name ) const {
    auto const lookup { m_registrations.find( Name ) };
    return ( lookup != m_registrations.end() ? &lookup->second : nullptr );
}

cantilever_scheme const *cantilever_catalog::scheme( int const Card, int const Execution ) const {
    auto const lookup { m_schemes.find( { Card, Execution } ) };
    return ( lookup != m_schemes.end() ? &lookup->second : nullptr );
}

cantilever_assembly const *cantilever_catalog::assembly( std::string const &Name ) const {
    auto const lookup { m_assemblies.find( Name ) };
    return ( lookup != m_assemblies.end() ? &lookup->second : nullptr );
}

cantilever_pole const *cantilever_catalog::pole( std::string const &Name ) const {
    auto const lookup { m_poles.find( Name ) };
    return ( lookup != m_poles.end() ? &lookup->second : nullptr );
}

catenary::earthing_line const *cantilever_catalog::earthing_line( std::string_view const Name ) const {
    for( auto const &line : m_earthing_lines ) { if( Name.empty() || line.name == Name ) { return &line; } }
    return nullptr;
}

catenary::earthing_arm const *cantilever_catalog::arrester( std::string const &Name ) const {
    auto const lookup { m_arresters.find( Name ) };
    return ( lookup != m_arresters.end() ? &lookup->second : nullptr );
}

catenary::lpn_model const *cantilever_catalog::lpn_model( std::string const &Name ) const {
    auto const lookup { m_lpn_models.find( Name ) };
    return ( lookup != m_lpn_models.end() ? &lookup->second : nullptr );
}

catenary::lpn_mount const *cantilever_catalog::lpn_mount_for( double const Width, bool const Spread ) const {
    for( auto const &mount : m_lpn_mounts ) {
        if( false == mount.gantry && mount.spread == Spread && std::abs( mount.width - Width ) <= 0.005 ) { return &mount; }
    }
    return nullptr;
}

catenary::lpn_mount const *cantilever_catalog::lpn_mount_nearest( double const Width, bool const Spread ) const {
    catenary::lpn_mount const *best { nullptr };
    for( auto const &mount : m_lpn_mounts ) {
        if( mount.gantry || mount.spread != Spread ) { continue; }
        if( best == nullptr || std::abs( mount.width - Width ) < std::abs( best->width - Width ) ) { best = &mount; }
    }
    return best;
}

catenary::disconnector_unit const *cantilever_catalog::disconnector_unit( std::string_view const Name ) const {
    auto const found { std::ranges::find_if( m_disconnector_units, [ Name ]( catenary::disconnector_unit const &Unit ) { return Unit.name == Name; } ) };
    return ( found != m_disconnector_units.end() ? std::to_address( found ) : nullptr );
}

catenary::disconnector_mounting const *cantilever_catalog::disconnector_mounting( std::string_view const Name ) const {
    auto const found { std::ranges::find( m_disconnector_mountings, Name, &catenary::disconnector_mounting::name ) };
    return ( found != m_disconnector_mountings.end() ? std::to_address( found ) : nullptr );
}

catenary::disconnector_drive const *cantilever_catalog::disconnector_drive( std::string_view const Name, bool const Motor ) const {
    auto found { std::ranges::find( m_disconnector_drives, Name, &catenary::disconnector_drive::name ) };
    if( found == m_disconnector_drives.end() ) { found = std::ranges::find( m_disconnector_drives, Motor, &catenary::disconnector_drive::motor ); }
    return ( found != m_disconnector_drives.end() ? std::to_address( found ) : nullptr );
}

catenary::lpn_mount const *cantilever_catalog::lpn_gantry_mount() const {
    auto const found { std::ranges::find_if( m_lpn_mounts, []( catenary::lpn_mount const &Mount ) { return Mount.gantry; } ) };
    return ( found != m_lpn_mounts.end() ? std::to_address( found ) : nullptr );
}

catenary::earthing_arm const *cantilever_catalog::earthing_arm( std::string const &Name ) const {
    auto const lookup { m_earthing_arms.find( Name ) };
    return ( lookup != m_earthing_arms.end() ? &lookup->second : nullptr );
}

cantilever_mount const *cantilever_catalog::mount( std::string const &Name ) const {
    auto const lookup { m_mounts.find( Name ) };
    return ( lookup != m_mounts.end() ? &lookup->second : nullptr );
}

cantilever_pole lifted_pole( cantilever_pole const &Pole, double const Lift ) {
    auto lifted { Pole };
    if( Lift == 0.0 || Pole.gantry || false == Pole.drop.empty() ) { return lifted; }
    lifted.lift = Lift;
    lifted.top += Lift;
    if( lifted.mount_max != 0.0 ) { lifted.mount_max += Lift; }
    if( lifted.has_mount_min ) { lifted.mount_min += Lift; }
    return lifted;
}

std::string_view skin_set( std::string_view Skin ) {
    using namespace std::string_view_literals;
    Skin.remove_prefix( Skin.find_last_of( "/\\" ) + 1 );
    auto const digits { "0123456789"sv };
    for( auto at { Skin.find( '_' ) }; at != std::string_view::npos; at = Skin.find( '_', at + 1 ) ) {
        auto word { Skin.substr( at + 1, Skin.find( '_', at + 1 ) - at - 1 ) };
        word = word.substr( 0, word.find_last_not_of( digits ) + 1 );
        if( std::ranges::any_of( std::array { "new"sv, "used"sv, "old"sv, "extreme"sv }, [ word ]( std::string_view const Wear ) { return Wear == word; } ) ) { return Skin.substr( 0, at ); }
    }
    auto const last { Skin.rfind( '_' ) };
    return last != std::string_view::npos && last + 1 < Skin.size() && Skin.find_first_not_of( digits, last + 1 ) == std::string_view::npos ? Skin.substr( 0, last ) : Skin;
}

double cantilever_pole::depth( double const Height ) const {
    // the taper counted from the top of the mast; over the top the upper dimension
    auto const below { std::max( 0.0, top - Height ) };
    return depth_top + ( depth_base - depth_top ) * below / length;
}

cantilever_scheme const *cantilever_catalog::scheme_for_reach( int const Card, int const Execution, double const Reach ) const {
    auto const decade { Card / 10 };
    for( auto lookup { m_schemes.lower_bound( { decade * 10, 0 } ) }; lookup != m_schemes.end() && lookup->first.first / 10 == decade; ++lookup ) {
        auto const &scheme { lookup->second };
        if( scheme.execution == Execution && Reach >= scheme.reach_min && Reach < scheme.reach_max ) { return &scheme; }
    }
    return nullptr;
}

gantry_mast const *cantilever_catalog::mast( std::string const &Name ) const {
    auto const lookup { m_masts.find( Name ) };
    return ( lookup != m_masts.end() ? &lookup->second : nullptr );
}

bool cantilever_catalog::drop_fits( gantry_beam const &Beam, std::string_view const Drop ) {
    if( Drop.empty() ) { return false; }
    std::size_t start { 0 };
    while( start <= Beam.drop.size() ) {
        auto const end { std::min( Beam.drop.find( ',', start ), Beam.drop.size() ) };
        if( Beam.drop.compare( start, end - start, Drop ) == 0 && end - start == Drop.size() ) { return true; }
        start = end + 1;
    }
    return false;
}

bool cantilever_catalog::drops_interchangeable( std::string const &First, std::string const &Second ) const {
    if( First == Second ) { return false == First.empty(); }
    return std::ranges::any_of( m_beams | std::views::values, [ &First, &Second ]( gantry_beam const &Beam ) { return drop_fits( Beam, First ) && drop_fits( Beam, Second ); } );
}

gantry_beam const *cantilever_catalog::beam( std::string const &Name ) const {
    if( auto const lookup { m_beams.find( Name ) }; lookup != m_beams.end() ) { return &lookup->second; }
    if( Name != "none" ) { return nullptr; }
    // "beam none": the mast of a half-portal alone without a beam (user 2026-12-19: lattice masts sometimes stand alone), a single element without
    // a model and a length; outside the list of the beams of the catalogue - can't be chosen as a single element
    static gantry_beam const bare { []() {
        gantry_beam beam;
        beam.name = "none";
        beam.single = true;
        beam.semi = true;
        return beam; }() };
    return &bare;
}

cantilever_input cantilever_nominal_input( cantilever_scheme const &Scheme, double const Reach ) {
    cantilever_input input;
    input.stay_mount = { Reach, Scheme.mount_stay };
    input.strut_mount = { Reach, Scheme.mount_strut };
    input.steady_mount = { Reach, Scheme.mount_steady };
    input.messenger = { 0.0, Scheme.height };
    return input;
}

cantilever_placement const *cantilever_result::find( std::string_view Role ) const {
    for( auto const &placement : parts ) { if( placement.role == Role ) { return &placement; } }
    return nullptr;
}

namespace {

// ---- way of assembly: expressions, references to points, directions

// the known fields of a part, available in expressions as <role>.<field>
bool part_field( cantilever_part const &Part, std::string_view Field, double &Value ) {
    if( Field == "length" ) { Value = Part.length; }
    else if( Field == "clearance" ) { Value = Part.clearance; }
    else if( Field == "pin" ) { Value = Part.pin; }
    else if( Field == "radius" ) { Value = Part.radius; }
    else if( Field == "eye" ) { Value = Part.eye; }
    else if( Field == "hook.y" ) { Value = Part.hook[ 0 ]; }
    else if( Field == "hook.z" ) { Value = Part.hook[ 1 ]; }
    else if( Field == "end.y" ) { Value = Part.end[ 0 ]; }
    else if( Field == "end.z" ) { Value = Part.end[ 1 ]; }
    else { return false; }
    return true;
}
bool is_part_field( std::string const &Field ) {
    cantilever_part const dummy;
    double value;
    return part_field( dummy, Field, value );
}

// expression: terms separated with + and -, without spaces, e.g. "strut_insulator.length+rules.clamp_margin", "-steady.hook.y"
struct term { double sign { 1.0 }; std::string text; double number { 0.0 }; bool constant { false }; };

// end of the term which begins at Start: the next + or - which isn't a part of an exponent of a number
std::size_t term_end( std::string const &Text, std::size_t const Start ) {
    auto end { Start };
    while( end < Text.size() ) {
        if( auto const c { Text[ end ] }; ( c == '+' || c == '-' ) && end > Start && false == ( ( Text[ end - 1 ] == 'e' || Text[ end - 1 ] == 'E' ) && std::isdigit( static_cast<unsigned char>( Text[ Start ] ) ) ) ) { break; }
        ++end;
    }
    return end;
}

bool split_expression( std::string const &Text, std::vector<term> &Terms ) {
    Terms.clear();
    if( Text.empty() ) { return false; }
    std::size_t start { 0 };
    double sign { 1.0 };
    if( Text[ 0 ] == '+' || Text[ 0 ] == '-' ) { sign = ( Text[ 0 ] == '-' ? -1.0 : 1.0 ); start = 1; }
    while( start <= Text.size() ) {
        auto const end { term_end( Text, start ) };
        term item;
        item.sign = sign;
        item.text = Text.substr( start, end - start );
        if( item.text.empty() ) { return false; }
        item.constant = to_number( item.text, item.number );
        if( false == item.constant && ( std::isdigit( static_cast<unsigned char>( item.text[ 0 ] ) ) || item.text[ 0 ] == '.' ) ) { return false; }
        Terms.push_back( item );
        if( end >= Text.size() ) { break; }
        sign = ( Text[ end ] == '-' ? -1.0 : 1.0 );
        start = end + 1;
        if( start >= Text.size() ) { return false; }
    }
    return false == Terms.empty();
}

// expression split once into its terms (Jan, 2026-12-05: the assembly of the cantilevers split the same texts hundreds of thousands of times - a change
// of the temperature and the loading took their time by it); empty list - a wrong expression
std::vector<term> const &
expression_terms( std::string const &Text ) {
    static std::unordered_map<std::string, std::vector<term>, string_hash, std::equal_to<>> cache;
    if( auto const found { cache.find( Text ) }; found != cache.end() ) { return found->second; }
    std::vector<term> terms;
    if( false == split_expression( Text, terms ) ) { terms.clear(); }
    return cache.try_emplace( Text, std::move( terms ) ).first->second;
}

bool is_name( std::string const &Text ) {
    if( Text.empty() ) { return false; }
    return std::ranges::all_of( Text, []( char const c ) { return std::isalnum( static_cast<unsigned char>( c ) ) || c == '_' || c == '.'; } );
}

// kinds of the arguments of the blocks: n name of a new symbol, p point (a name or <member>@<expression>), l member, e expression,
// E expression or "-", r role (with ? in front: optional), R role or "-", d direction, a axis of the part at rest, i integer
std::map<std::string, std::string, std::less<>> const step_arguments {
    { "point", "np" }, { "shift", "npee" }, { "side", "nlee" }, { "line", "np" }, { "hang", "rpp" },
    { "tangent", "nppen" }, { "level", "lnpe" }, { "project", "lnpee" }, { "limit", "lnee" }, { "window", "lnEE" },
    { "chain", "lnpeernEeE" }, { "place", "rpda" }, { "roll", "rR" }, { "stretch", "rppa" }, { "registration", "" },
    { "repeat", "ip" }, { "endrepeat", "" }, { "vee", "rppea" }, { "hangarms", "rrrlp" }, { "anchor", "nper" },
    { "flip", "r" }, { "snap", "lnrn" }, { "platform", "ppp" }, { "armcords", "rrpe" }, { "setarms", "rp" }, { "atleast", "lne" }, { "export", "p" }, { "hangat", "rp" }, { "across", "lnpe" }, { "hangto", "rplne" }, { "armropes", "rp" }, { "tee", "ppp" }, { "tee_bar", "pppn" } };

bool valid_argument( char const Kind, std::string const &Word ) {
    std::vector<term> terms;
    switch( Kind ) {
        case 'n': case 'l': return is_name( Word );
        case 'e': return split_expression( Word, terms );
        case 'E': return Word == "-" || split_expression( Word, terms );
        case 'r': return is_name( Word[ 0 ] == '?' ? Word.substr( 1 ) : Word );
        case 'R': return Word == "-" || is_name( Word );
        case 'p': {
            auto const at { Word.find( '@' ) };
            if( at == std::string::npos ) { return is_name( Word ); }
            return is_name( Word.substr( 0, at ) ) && split_expression( Word.substr( at + 1 ), terms );
        }
        case 'd': {
            auto name { Word[ 0 ] == '-' ? Word.substr( 1 ) : Word };
            return is_name( name );
        }
        case 'a': return Word == "+y" || Word == "-y" || Word == "+z" || Word == "-z";
        case 'i': { double value; return to_number( Word, value ) && value >= 1.0; }
        default: return false;
    }
}

std::string const *step_signature( std::string const &Op ) {
    auto const lookup { step_arguments.find( Op ) };
    return ( lookup != step_arguments.end() ? &lookup->second : nullptr );
}

bool valid_step( std::string const &Op, std::vector<std::string> const &Words, std::string &Reason ) {
    auto signature { *step_signature( Op ) };
    if( Op == "line" ) {
        // line <name> <start> toward <point> | dir <dy> <dz> | along <member>
        auto const &how { Words[ 2 ] };
        if( how == "toward" ) { signature = "npkp"; }
        else if( how == "dir" ) { signature = "npkee"; }
        else if( how == "along" ) { signature = "npkl"; }
        else { Reason = R"(expected "toward", "dir" or "along" instead of ")" + how + "\""; return false; }
    }
    for( std::size_t index = 0; index < Words.size(); ++index ) {
        if( signature[ index ] == 'k' ) { continue; }
        if( false == valid_argument( signature[ index ], Words[ index ] ) ) { Reason = "bad argument \"" + Words[ index ] + "\""; return false; }
    }
    return true;
}

vec2 rest_axis( std::string_view Axis ) {
    if( Axis == "+y" ) { return toward_support; }
    if( Axis == "-y" ) { return toward_track; }
    if( Axis == "+z" ) { return upward; }
    return downward;
}

// straight line in the plane of the cantilever: the axis of a member or an auxiliary direction, with named positions along it
struct line {
    vec2 origin;
    vec2 direction;
    vec2 normal;                        // perpendicular, pointing up
    std::map<std::string, double, std::less<>> stations;
    vec2 at( double const Distance ) const { return origin + direction * Distance; }
};

// position of a platform strut with the given drop of the attachment, pair of holes and length of the stay
struct platform_pose {
    bool ok { false };
    vec2 origin;
    vec2 direction;
    vec2 pivot;
};

// the best position of a platform strut found
struct platform_choice {
    double score { 1e9 };
    platform_pose pose;
    double drop { 0.0 };
    double station { 0.0 };
    int hole { -1 };
};

// platform strut held by a stay: attachments, messenger wire and dimensions of the parts, the same for all the positions tried
struct platform_frame {
    vec2 mount;
    vec2 staymount;
    vec2 messenger;
    double lugradius;                   // loop of the strut - eye of the stay
    double lugangle;                    // angle of the eye over the axis of the tube, seen from the loop
    double pivotside;                   // axis of the plate under the tube
    double column;                      // length of the column from the axis of the plate to the messenger wire

    platform_pose pose( double const Drop, double const Station, double const Stay ) const {
        platform_pose result;
        vec2 const origin { mount.y, mount.z - Drop };
        auto const between { staymount - origin };
        auto const distance { length( between ) };
        if( distance > lugradius + Stay || distance < std::abs( lugradius - Stay ) ) { return result; }
        auto const along { ( lugradius * lugradius - Stay * Stay + distance * distance ) / ( 2.0 * distance ) };
        auto const across { std::sqrt( std::max( 0.0, lugradius * lugradius - along * along ) ) };
        auto const axis { unit( between ) };
        vec2 const normal { -axis.z, axis.y };
        // two points of intersection; the eye is on the side of the track (lower Y)
        auto const first { origin + axis * along + normal * across };
        auto const second { origin + axis * along - normal * across };
        auto const lugpoint { ( first.y < second.y ? first : second ) };
        auto const toward { unit( lugpoint - origin ) };
        auto const angle { std::atan2( toward.z, toward.y ) + lugangle };
        // the tube goes towards the track (Y falls); the eye lies above it
        vec2 const direction { std::cos( angle ), std::sin( angle ) };
        if( direction.y > -0.05 || direction.z < 0.0 ) { return result; }
        auto const up { upward_normal( direction ) };
        result.ok = true;
        result.origin = origin;
        result.direction = direction;
        result.pivot = origin + direction * Station - up * pivotside;
        return result;
    }
    // f(drop) = distance of the axis of the plate from the messenger wire - length of the column
    double excess( double const Drop, double const Station, double const Stay ) const {
        auto const p { pose( Drop, Station, Stay ) };
        return p.ok ? length( p.pivot - messenger ) - column : 1e9;
    }
    // zero of f(drop) between Low and High (bisection); Flow - f(Low)
    double zero( double Low, double High, double Flow, double const Station, double const Stay ) const {
        for( int step = 0; step < 50; ++step ) {
            auto const middle { 0.5 * ( Low + High ) };
            auto const fmiddle { excess( middle, Station, Stay ) };
            if( ( fmiddle <= 0.0 ) == ( Flow <= 0.0 ) ) { Low = middle; Flow = fmiddle; } else { High = middle; }
        }
        return Low;
    }
    // position with the column reaching the messenger wire: kept if better than the one so far
    void consider( double const Drop, double const Station, double const Stay, int const Hole, platform_choice &Best ) const {
        auto const p { pose( Drop, Station, Stay ) };
        auto const hanging { unit( messenger - p.pivot ) };
        auto const tilt { std::abs( std::atan2( hanging.y, -hanging.z ) ) };
        auto const score { std::abs( Drop ) + 0.2 * tilt };
        if( p.ok && hanging.z < 0.0 && score < Best.score ) { Best = { score, p, Drop, Station, Hole }; }
    }
    // looks for the zeros of f(drop) within -1.0 .. 2.5 m
    void search( double const Station, double const Stay, int const Hole, platform_choice &Best ) const {
        double previous { -1.0 };
        double fprevious { excess( previous, Station, Stay ) };
        double drop { -1.0 + 0.02 };
        while( drop <= 2.5 ) {
            auto const fnow { excess( drop, Station, Stay ) };
            if( fprevious < 1e8 && fnow < 1e8 && ( fprevious <= 0.0 ) != ( fnow <= 0.0 ) ) {
                consider( zero( previous, drop, fprevious, Station, Stay ), Station, Stay, Hole, Best );
            }
            previous = drop; fprevious = fnow;
            drop += 0.02;
        }
    }
};

// middles of the pairs of neighbouring holes hole_N of a platform strut (for the U-bolt), along the tube from the loop
std::vector<double> hole_pairs( cantilever_part const &Strut ) {
    std::vector<double> marks;
    for( int index = 1; ; ++index ) {
        auto const found { Strut.points.find( std::format( "hole_{}", index ) ) };
        if( found == Strut.points.end() ) { break; }
        marks.push_back( -found->second.first );
    }
    std::ranges::sort(marks );
    std::vector<double> pairs;
    for( std::size_t index = 0; index + 1 < marks.size(); ++index ) { pairs.push_back( 0.5 * ( marks[ index ] + marks[ index + 1 ] ) ); }
    return pairs;
}

// state of the assembly of a single cantilever
class assembler {
public:
    assembler( cantilever_catalog const &Catalog, cantilever_scheme const &Scheme, cantilever_input const &Input, cantilever_registration const *Registration, cantilever_result &Result )
        : m_catalog( Catalog ), m_scheme( Scheme ), m_input( Input ), m_registration( Registration ), m_result( Result ),
          m_label( std::format( "{}-{}", Scheme.card, Scheme.execution ) ) {
        m_points[ "wire" ] = { 0.0, 0.0 };
        m_points[ "messenger" ] = to_vec( Input.messenger );
        m_points[ "strut_mount" ] = to_vec( Input.strut_mount );
        m_points[ "stay_mount" ] = to_vec( Input.stay_mount );
        m_points[ "steady_mount" ] = to_vec( Input.steady_mount );
        if( Registration != nullptr ) { m_points[ "registration" ] = { Registration->clamp, Registration->tube }; }
        for( auto const &[ pointName, inputPoint ] : Input.points ) { m_points[ pointName ] = to_vec( inputPoint ); }
        // clamp of the cord on the registration tube (6011, 6111) moved along it (a correction seen in the field, user 2026-11-18)
        if( auto const shift { Input.overrides.find( "#cord_shift" ) }; shift != Input.overrides.end() && m_points.contains( "registration" ) ) {
            m_points[ "registration" ].y += std::stod( shift->second );
        }
    }

    bool run( std::vector<cantilever_step> const &Steps ) {
        return run( Steps, 0, Steps.size() );
    }

private:
    // error which stops the assembly
    struct failure {};

    bool run( std::vector<cantilever_step> const &Steps, std::size_t const Begin, std::size_t const End ) {
        try {
            for( auto index { Begin }; index < End; ) {
                auto const &step { Steps[ index ] };
                if( step.op == "repeat" ) {
                    if( false == repeat( Steps, index ) ) { return false; }
                    index = step.end;
                    continue;
                }
                execute( step );
                ++index;
            }
        }
        catch( failure const & ) { return false; }
        return true;
    }
    // repeats until the point settles; the warnings are kept from the last pass only
    bool repeat( std::vector<cantilever_step> const &Steps, std::size_t const Index ) {
        auto const &step { Steps[ Index ] };
        auto const passes { static_cast<int>( number( step.words[ 0 ] ) ) };
        auto const warnings { m_result.warnings.size() };
        for( int pass = 0; pass < passes; ++pass ) {
            m_result.warnings.resize( warnings );
            auto const before { point( step.words[ 1 ] ) };
            if( false == run( Steps, Index + 1, step.end - 1 ) ) { return false; }
            if( length( point( step.words[ 1 ] ) - before ) < 1e-6 ) { break; }
        }
        return true;
    }

    [[noreturn]] void fail( std::string const &Reason ) {
        m_result.warnings.push_back( "cantilever " + m_label + ": " + Reason );
        throw failure();
    }
    void warn( std::string const &Text ) { m_result.warnings.push_back( "cantilever " + m_label + ": " + Text ); }

    // name of the part of the role; empty when the scheme doesn't have it
    std::string part_name( std::string const &Role ) const {
        if( auto const replacement { m_input.overrides.find( Role ) }; replacement != m_input.overrides.end() ) { return replacement->second; }
        auto const lookup { m_scheme.roles.find( Role ) };
        return ( lookup != m_scheme.roles.end() ? lookup->second : std::string() );
    }
    bool has_role( std::string const &Role ) const { return false == part_name( Role ).empty(); }
    cantilever_part const &part( std::string const &Role ) {
        auto const name { part_name( Role ) };
        if( name.empty() ) { fail( "the scheme has no part for the role \"" + Role + "\"" ); }
        auto const *found { m_catalog.part( name ) };
        if( found == nullptr ) { fail( "unknown part \"" + name + "\" for the role \"" + Role + "\"" ); }
        return *found;
    }
    // named point of the model of a part (Y, Z)
    vec2 point_of( cantilever_part const &Part, std::string const &Name ) {
        auto const found { Part.points.find( Name ) };
        if( found == Part.points.end() ) { fail( "part \"" + Part.name + "\" has no point \"" + Name + "\"" ); }
        return vec2 { found->second.first, found->second.second };
    }
    // role with the name of the part for messages
    std::string described( std::string const &Role ) const {
        auto const name { part_name( Role ) };
        return Role + ( name.empty() ? std::string() : " \"" + name + "\"" );
    }

    line &line_named( std::string const &Name ) {
        auto const lookup { m_lines.find( Name ) };
        if( lookup == m_lines.end() ) { fail( "unknown line \"" + Name + "\"" ); }
        return lookup->second;
    }
    double station( std::string const &Line, std::string const &Station ) {
        auto const &found { line_named( Line ) };
        auto const lookup { found.stations.find( Station ) };
        if( lookup == found.stations.end() ) { fail( "line \"" + Line + "\" has no position \"" + Station + "\"" ); }
        return lookup->second;
    }

    // rule given by its name (rules.<rule>)
    double rule_value( std::string const &Name ) {
        auto const &rules { m_catalog.rules() };
        // distance of the clamp of the stay forced in the entry (a correction seen in the field): the least, the recommended and the greatest one at once
        if( Name.compare( 0, 8, "stay_gap" ) == 0 ) {
            auto const forced { m_input.overrides.find( "#stay_gap" ) };
            if( forced != m_input.overrides.end() ) { return std::stod( forced->second ); }
        }
        if( Name == "stay_gap_min" ) { return rules.stay_gap_min; }
        if( Name == "stay_gap" ) { return rules.stay_gap; }
        if( Name == "stay_gap_max" ) { return rules.stay_gap_max; }
        if( Name == "clamp_margin" ) { return rules.clamp_margin; }
        if( Name == "cord_clamp_inset" ) { return rules.cord_clamp_inset; }
        fail( "unknown rule \"" + Name + "\"" );
    }
    // named point of the model of a part: <role>.<point>.y or .z; false when the role doesn't have it
    bool part_point_value( std::string const &Role, std::string const &Name, double &Result ) {
        if( false == has_role( Role ) ) { return false; }
        auto const last { Name.rfind( '.' ) };
        if( last == std::string::npos ) { return false; }
        auto const &named { part( Role ).points };
        auto const found { named.find( Name.substr( 0, last ) ) };
        if( found == named.end() ) { return false; }
        if( Name.ends_with( ".y" ) ) { Result = found->second.first; return true; }
        if( Name.ends_with( ".z" ) ) { Result = found->second.second; return true; }
        return false;
    }
    // coordinate of a point: <point>.y or <point>.z; false when there is none
    bool point_value( std::string const &Text, double &Result ) const {
        auto const last { Text.rfind( '.' ) };
        auto const pointat { m_points.find( Text.substr( 0, last ) ) };
        if( pointat == m_points.end() ) { return false; }
        auto const axis { std::string_view { Text }.substr( last + 1 ) };
        if( axis == "y" ) { Result = pointat->second.y; return true; }
        if( axis == "z" ) { Result = pointat->second.z; return true; }
        return false;
    }
    // value of a single term of an expression
    double value( std::string const &Text ) {
        double result;
        if( to_number( Text, result ) ) { return result; }
        if( auto const dot { Text.find( '.' ) }; dot != std::string::npos ) {
            auto const head { Text.substr( 0, dot ) };
            auto const tail { Text.substr( dot + 1 ) };
            if( head == "rules" ) { return rule_value( tail ); }
            if( auto const lineat { m_lines.find( head ) }; lineat != m_lines.end() ) {
                auto const stationat { lineat->second.stations.find( tail ) };
                if( stationat != lineat->second.stations.end() ) { return stationat->second; }
            }
            if( is_part_field( tail ) ) {
                part_field( part( head ), tail, result );
                return result;
            }
            if( part_point_value( head, tail, result ) ) { return result; }
            if( auto const valueat { m_result.values.find( Text ) }; valueat != m_result.values.end() ) { return valueat->second; }
            if( point_value( Text, result ) ) { return result; }
        }
        fail( "unknown value \"" + Text + "\"" );
    }
    double number( std::string const &Text ) {
        auto const &terms { expression_terms( Text ) };
        if( terms.empty() ) { fail( "bad expression \"" + Text + "\"" ); }
        double result { 0.0 };
        auto first { true };
        for( auto const &item : terms ) {
            auto const part { item.constant ? item.number : value( item.text ) };
            // the first term isn't added to zero, so that the result is the same to the bit as with a direct formula
            if( first ) { result = ( item.sign < 0.0 ? -part : part ); first = false; }
            else if( item.sign < 0.0 ) { result = result - part; }
            else { result = result + part; }
        }
        return result;
    }
    // bound of a range: "-" leaves it open (Open)
    double limit( std::string const &Text, double const Open ) {
        return Text == "-" ? Open : number( Text );
    }
    vec2 point( std::string const &Text ) {
        if( auto const at { Text.find( '@' ) }; at != std::string::npos ) {
            auto const &found { line_named( Text.substr( 0, at ) ) };
            return found.at( number( Text.substr( at + 1 ) ) );
        }
        auto const lookup { m_points.find( Text ) };
        if( lookup == m_points.end() ) { fail( "unknown point \"" + Text + "\"" ); }
        return lookup->second;
    }
    // direction: <member>, -<member>, <member>.up, <member>.down (perpendicular up / down)
    vec2 direction( std::string const &Text ) {
        auto const reverse { Text[ 0 ] == '-' };
        auto name { reverse ? Text.substr( 1 ) : Text };
        auto side { 0 };
        if( auto const suffix = [ & ]( std::string_view Ending ) {
                return name.size() > Ending.size() && name.compare( name.size() - Ending.size(), Ending.size(), Ending ) == 0 && !m_lines.contains( name );
            };
            suffix( ".up" ) ) { side = 1; name.erase( name.size() - 3 ); }
        else if( suffix( ".down" ) ) { side = -1; name.erase( name.size() - 5 ); }
        auto const &found { line_named( name ) };
        auto const across { side > 0 ? found.normal : found.normal * -1.0 };
        auto const result { side == 0 ? found.direction : across };
        return ( reverse ? result * -1.0 : result );
    }
    line &make_line( std::string const &Name, vec2 const &Origin, vec2 const &Direction ) {
        auto &made { m_lines[ Name ] };
        made.origin = Origin;
        made.direction = Direction;
        made.normal = upward_normal( Direction );
        made.stations.clear();
        return made;
    }
    // rotation of a part by 180 degrees about the vertical
    static void turn_back( cantilever_placement &Placement ) {
        for( int column : { 0, 1 } ) { for( int row = 0; row < 3; ++row ) { Placement.rotation[ row * 3 + column ] = -Placement.rotation[ row * 3 + column ]; } }
    }
    // rotation about the axis X through the point of the wire: position and axes of the part (Pc, Ps - cosine and sine of the angle)
    void tilt_around_wire( cantilever_placement &Placement, double const pc, double const ps ) {
        auto const &wire { m_points[ "wire" ] };
        auto const dy { Placement.position[ 1 ] - wire.y };
        auto const dz { Placement.position[ 2 ] - wire.z };
        Placement.position[ 1 ] = wire.y + dy * pc - dz * ps;
        Placement.position[ 2 ] = wire.z + dy * ps + dz * pc;
        std::array<double, 9> rotated;
        auto const &r { Placement.rotation };
        for( int column = 0; column < 3; ++column ) {
            rotated[ 0 + column ] = r[ 0 + column ];
            rotated[ 3 + column ] = pc * r[ 3 + column ] - ps * r[ 6 + column ];
            rotated[ 6 + column ] = ps * r[ 3 + column ] + pc * r[ 6 + column ];
        }
        std::ranges::copy(rotated, std::begin( Placement.rotation ) );
    }
    // set of arms put with its zero at the point of the wire "wire"; Flip: the set away from the mast (rotation by 180 degrees about the vertical).
    // A set with members (member) puts them in place of itself
    // Tilt [degrees]: the whole set tilted about the axis of the wire (along the track), positive - the end with the suspension up
    // (a correction seen in the field, user 2026-11-18: the lugs on the rope in 127x and alike tilted towards the mounting)
    void put_arm_set( std::string const &setrole, cantilever_part const &set, bool const flip, double const tilt = 0.0 ) {
        auto const side { flip ? -1.0 : 1.0 };
        auto const pitch_angle { side * tilt * std::numbers::pi / 180.0 };
        auto const pc { std::cos( pitch_angle ) };
        auto const ps { std::sin( pitch_angle ) };
        auto const turn = [ & ]( cantilever_placement &Placement ) {
            if( flip ) { turn_back( Placement ); }
            if( pitch_angle == 0.0 ) { return; }
            tilt_around_wire( Placement, pc, ps );
        };
        if( set.members.empty() ) {
            auto placement { place( setrole, set.name, m_points[ "wire" ], toward_support, toward_support ) };
            turn( placement );
            put( placement );
        }
        else {
            // set made of separate models: each member in its position and rotation about the vertical, the whole set turned as an ordinary one.
            // spacing of the units along the track forced in the entry (a correction seen in the field): half of the spacing in place of X of the data
            auto const &wire { m_points[ "wire" ] };
            auto const forced { m_input.overrides.find( "#arms_spread" ) };
            auto const spread { forced != m_input.overrides.end() ? std::stod( forced->second ) : 0.0 };
            for( std::size_t index = 0; index < set.members.size(); ++index ) {
                auto const &member { set.members[ index ] };
                cantilever_placement placement;
                placement.role = std::format( "{}.{}", setrole, index + 1 );
                placement.part = member.part;
                auto const moved { spread > 0.0 && std::abs( member.position[ 0 ] ) > 1e-6 };
                auto const x { moved ? std::copysign( spread, member.position[ 0 ] ) : member.position[ 0 ] };
                placement.position[ 0 ] = side * x;
                placement.position[ 1 ] = wire.y + side * member.position[ 1 ];
                placement.position[ 2 ] = wire.z + member.position[ 2 ];
                auto const angle { member.yaw * std::numbers::pi / 180.0 };
                auto const cosine { std::cos( angle ) };
                auto const sine { std::sin( angle ) };
                std::array const rotation { cosine, -sine, 0.0,  sine, cosine, 0.0,  0.0, 0.0, 1.0 };
                std::ranges::copy( rotation, std::begin( placement.rotation ) );
                turn( placement );
                put( placement );
                // attachment of the wire of each arm of the set (the zero of the model of the arm) - data for the editor
                auto const *memberpart { m_catalog.part( member.part ) };
                if( memberpart != nullptr && memberpart->kind == "arms" ) {
                    m_result.values[ placement.role + ".wire.x" ] = placement.position[ 0 ];
                    m_result.values[ placement.role + ".wire.y" ] = placement.position[ 1 ];
                    m_result.values[ placement.role + ".wire.z" ] = placement.position[ 2 ];
                }
            }
        }
    }

    // cord to a band on the strut in place of the messenger wire clamp (a correction seen in the field, user 2026-11-18): the band on the axis of the strut
    // at the given distance from the main clamp towards the support; To - the eye of the band. false when the entry doesn't want it
    bool cord_band( vec2 &To ) {
        auto const band { m_input.overrides.find( "#cord_band" ) };
        auto const at { m_input.overrides.find( "#cord_band_at" ) };
        auto const strut { m_lines.find( "strut" ) };
        if( band == m_input.overrides.end() || at == m_input.overrides.end() || strut == m_lines.end() || false == strut->second.stations.contains( "head_clamp" ) ) { return false; }
        auto const *bandpart { m_catalog.part( band->second ) };
        if( bandpart == nullptr ) { m_result.warnings.push_back( "cantilever " + m_label + ": cord band \"" + band->second + "\" isn't in the catalogue" ); return false; }
        auto const station { strut->second.stations.at( "head_clamp" ) - std::stod( at->second ) };
        auto const axis { strut->second.at( station ) };
        // band with a point "eye" in its model (4500: the eye in +Z of the model) - as 4500 on the tube in 100x, the eye down;
        // clamp with "eye" alone (distance of the eye from the axis) - as the main clamp
        auto const eyepoint { bandpart->points.find( "eye" ) };
        auto const witheye { eyepoint != bandpart->points.end() };
        put( place( "cord_band", bandpart->name, axis, direction( "strut.down" ), rest_axis( witheye ? "+z" : "-z" ) ) );
        To = axis - strut->second.normal * ( witheye ? eyepoint->second.second : bandpart->eye );
        return true;
    }

    // a part placed a second time (in another pass of "repeat") replaces its former position
    void put( cantilever_placement const &Input ) {
        auto Placement { Input };
        // part with another file of the model (rope 9832-2 from the model of the cord 4490-00)
        if( Placement.model.empty() ) {
            auto const *known { m_catalog.part( Placement.part ) };
            if( known != nullptr && false == known->model.empty() ) { Placement.model = m_catalog.models() + known->model; }
        }
        for( auto &placed : m_result.parts ) {
            if( placed.role == Placement.role && Placement.role != "registration" ) { placed = Placement; return; }
        }
        m_result.parts.push_back( Placement );
    }
    cantilever_placement *placed( std::string_view Role ) {
        for( auto &placement : m_result.parts ) { if( placement.role == Role ) { return &placement; } }
        return nullptr;
    }

    // part in any direction in space: the axis at rest Axis (+y -y +z -z) along Direction (unit vector X Y Z),
    // the axis X of the part along the track as far as possible
    cantilever_placement place_3d( std::string_view Role, std::string_view Part, vec2 const &Origin, std::array<double, 3> const &Direction, std::string const &Axis ) const {
        cantilever_placement placement;
        placement.role = Role;
        placement.part = Part;
        placement.position[ 1 ] = Origin.y;
        placement.position[ 2 ] = Origin.z;
        auto const sign { Axis[ 0 ] == '-' ? -1.0 : 1.0 };
        std::array const main { Direction[ 0 ] * sign, Direction[ 1 ] * sign, Direction[ 2 ] * sign };
        // X of the part: the axis of the track without its component along the main axis
        std::array x { 1.0 - main[ 0 ] * main[ 0 ], -main[ 0 ] * main[ 1 ], -main[ 0 ] * main[ 2 ] };
        auto const size { std::sqrt( x[ 0 ] * x[ 0 ] + x[ 1 ] * x[ 1 ] + x[ 2 ] * x[ 2 ] ) };
        for( auto &value : x ) { value /= size; }
        std::array<double, 3> y;
        std::array<double, 3> z;
        if( Axis[ 1 ] == 'z' ) {
            std::ranges::copy( main, std::begin( z ) );
            y[ 0 ] = z[ 1 ] * x[ 2 ] - z[ 2 ] * x[ 1 ]; y[ 1 ] = z[ 2 ] * x[ 0 ] - z[ 0 ] * x[ 2 ]; y[ 2 ] = z[ 0 ] * x[ 1 ] - z[ 1 ] * x[ 0 ];
        }
        else {
            std::ranges::copy( main, std::begin( y ) );
            z[ 0 ] = x[ 1 ] * y[ 2 ] - x[ 2 ] * y[ 1 ]; z[ 1 ] = x[ 2 ] * y[ 0 ] - x[ 0 ] * y[ 2 ]; z[ 2 ] = x[ 0 ] * y[ 1 ] - x[ 1 ] * y[ 0 ];
        }
        for( int row = 0; row < 3; ++row ) {
            placement.rotation[ row * 3 + 0 ] = x[ row ];
            placement.rotation[ row * 3 + 1 ] = y[ row ];
            placement.rotation[ row * 3 + 2 ] = z[ row ];
        }
        return placement;
    }

    void step_point( std::vector<std::string> const &w ) { m_points[ w[ 0 ] ] = point( w[ 1 ] ); }

    void step_shift( std::vector<std::string> const &w ) {
        auto const base { point( w[ 1 ] ) };
        m_points[ w[ 0 ] ] = base + vec2 { number( w[ 2 ] ), number( w[ 3 ] ) };
    }

    void step_side( std::vector<std::string> const &w ) {
        // point on a member, away from its axis along the perpendicular which points up
        auto const &found { line_named( w[ 1 ] ) };
        m_points[ w[ 0 ] ] = found.at( number( w[ 2 ] ) ) + found.normal * number( w[ 3 ] );
    }

    void step_line( std::vector<std::string> const &w ) {
        auto const origin { point( w[ 1 ] ) };
        if( auto const &how { w[ 2 ] }; how == "toward" ) { make_line( w[ 0 ], origin, unit( point( w[ 3 ] ) - origin ) ); }
        else if( how == "dir" ) { make_line( w[ 0 ], origin, unit( vec2 { number( w[ 3 ] ), number( w[ 4 ] ) } ) ); }
        else { make_line( w[ 0 ], origin, line_named( w[ 3 ] ).direction ); }
    }

    void step_hang( std::vector<std::string> const &w ) {
        // part hanging in one line with the cord: its zero at the suspension point, the line from the point "end" to "hook" of the part
        // goes along the direction from the attachment of the cord to the suspension point
        auto const &role { w[ 0 ] };
        auto const &hung { part( role ) };
        vec2 const hook { hung.hook[ 0 ], hung.hook[ 1 ] };
        vec2 const end { hung.end[ 0 ], hung.end[ 1 ] };
        if( length( hook - end ) < 1e-4 ) { fail( "part \"" + hung.name + R"(" has no "hook" and "end" points)" ); }
        auto const axis { unit( hook - end ) };
        auto const origin { point( w[ 1 ] ) };
        // the cord went to a band on the strut (a correction seen in the field): the messenger wire clamp without a cord hangs freely, straight under the hook
        // (user 2026-11-18: it should hang where the force pulls it - the weight of the messenger wire)
        auto const loose { role == "messenger_clamp" && m_input.overrides.contains( "#cord_band" ) };
        auto const pull { loose ? vec2 { 0.0, 1.0 } : unit( origin - point( w[ 2 ] ) ) };
        auto const turn { std::atan2( pull.z, pull.y ) - std::atan2( axis.z, axis.y ) };
        m_points[ role + ".hook" ] = origin + rotate( hook, turn );
        m_points[ role + ".end" ] = origin + rotate( end, turn );
        make_line( role, origin, pull );
        put( place( role, hung.name, origin, pull, axis ) );
    }

    void step_hangat( std::vector<std::string> const &w ) {
        // messenger wire clamp hanging straight down with its hook at the point Hook (the second messenger wire clamp on the strut, 102x); the zero (axis of the messenger wire) goes
        // to the point <role>, the hook and the end to <role>.hook, <role>.end
        auto const &role { w[ 0 ] };
        auto const &hung { part( role ) };
        vec2 const hook { hung.hook[ 0 ], hung.hook[ 1 ] };
        vec2 const end { hung.end[ 0 ], hung.end[ 1 ] };
        if( length( hook - end ) < 1e-4 ) { fail( "part \"" + hung.name + R"(" has no "hook" and "end" points)" ); }
        auto const axis { unit( hook - end ) };
        auto const turn { std::atan2( 1.0, 0.0 ) - std::atan2( axis.z, axis.y ) };
        auto const origin { point( w[ 1 ] ) - rotate( hook, turn ) };
        m_points[ role ] = origin;
        m_points[ role + ".hook" ] = origin + rotate( hook, turn );
        m_points[ role + ".end" ] = origin + rotate( end, turn );
        make_line( role, origin, upward );
        put( place( role, hung.name, origin, upward, axis ) );
    }

    void step_hangto( std::vector<std::string> const &w ) {
        // messenger wire clamp with its zero at the point Rope, hung with its hook on the eye of a clamp put on the member Line (the eye moved away by Side
        // along the perpendicular): the eye where its distance from the messenger wire equals the distance of the hook from the zero of the clamp (the higher of two
        // solutions); the position of the eye on the member goes to the station Station. The second messenger wire clamp on the strut (102x)
        auto const &role { w[ 0 ] };
        auto const &hung { part( role ) };
        vec2 const hook { hung.hook[ 0 ], hung.hook[ 1 ] };
        vec2 const end { hung.end[ 0 ], hung.end[ 1 ] };
        if( length( hook - end ) < 1e-4 ) { fail( "part \"" + hung.name + R"(" has no "hook" and "end" points)" ); }
        auto const rope { point( w[ 1 ] ) };
        auto &found { line_named( w[ 2 ] ) };
        auto const side { number( w[ 4 ] ) };
        auto const base { found.origin + found.normal * side - rope };
        auto const radius { length( hook ) };
        // s solves the equation: the squared length of (base + s * dir) equals r squared
        auto const b { dot( base, found.direction ) };
        auto const c { dot( base, base ) - radius * radius };
        auto const delta { b * b - c };
        if( delta < 0.0 ) { fail( "the " + role + " can't reach the " + w[ 2 ] + " from the rope" ); }
        auto const s1 { -b - std::sqrt( delta ) };
        auto const s2 { -b + std::sqrt( delta ) };
        auto const e1 { found.at( s1 ) + found.normal * side };
        auto const e2 { found.at( s2 ) + found.normal * side };
        auto const pick { e1.z >= e2.z ? s1 : s2 };
        auto const eye { e1.z >= e2.z ? e1 : e2 };
        found.stations[ w[ 3 ] ] = pick;
        auto const turn { std::atan2( ( eye - rope ).z, ( eye - rope ).y ) - std::atan2( hook.z, hook.y ) };
        auto const axis { unit( hook - end ) };
        auto const pull { rotate( axis, turn ) };
        m_points[ role ] = rope;
        m_points[ role + ".hook" ] = eye;
        m_points[ role + ".end" ] = rope + rotate( end, turn );
        make_line( role, rope, pull );
        put( place( role, hung.name, rope, pull, axis ) );
    }

    void step_tangent( std::vector<std::string> const &w ) {
        // member from a point, tangent to a circle of the radius Radius around the point Center; the circle lies under the member.
        // the position Station is the point of contact (the projection of the centre of the circle onto the axis of the member)
        auto const from { point( w[ 1 ] ) };
        auto const center { point( w[ 2 ] ) };
        auto const radius { number( w[ 3 ] ) };
        auto const toward { center - from };
        auto const distance { length( toward ) };
        if( distance <= radius + 1e-6 ) { fail( "line \"" + w[ 0 ] + "\" starts inside the circle it should touch" ); }
        auto const along { std::sqrt( distance * distance - radius * radius ) };
        auto const base { std::atan2( toward.z, toward.y ) };
        auto const offset { std::asin( radius / distance ) };
        vec2 heading;
        vec2 normal;
        for( auto const sign : { 1.0, -1.0 } ) {
            auto const angle { base + sign * offset };
            heading = { std::cos( angle ), std::sin( angle ) };
            normal = upward_normal( heading );
            if( length( from + heading * along - normal * radius - center ) < 1e-6 ) { break; }
        }
        make_line( w[ 0 ], from, heading ).stations[ w[ 4 ] ] = along;
    }

    void step_level( std::vector<std::string> const &w ) {
        // position on a member at which a point moved away by Side along the perpendicular is at the height of the point Target
        auto &found { line_named( w[ 0 ] ) };
        if( std::abs( found.direction.z ) < 1e-6 ) { fail( "line \"" + w[ 0 ] + "\" is level, nothing on it can be set to a height" ); }
        auto const side { number( w[ 3 ] ) };
        found.stations[ w[ 1 ] ] = ( point( w[ 2 ] ).z - found.origin.z - side * found.normal.z ) / found.direction.z;
    }

    void step_across( std::vector<std::string> const &w ) {
        // position on a member at which a point moved away by Side along the perpendicular is at the horizontal position (Y) of the point Target
        auto &found { line_named( w[ 0 ] ) };
        if( std::abs( found.direction.y ) < 1e-6 ) { fail( "line \"" + w[ 0 ] + "\" is vertical, nothing on it can be set across" ); }
        auto const side { number( w[ 3 ] ) };
        found.stations[ w[ 1 ] ] = ( point( w[ 2 ] ).y - found.origin.y - side * found.normal.y ) / found.direction.y;
    }

    void step_project( std::vector<std::string> const &w ) {
        // projection of a point onto a member, at most to End - Inset; what sticks out of the member beyond this position goes to <member>.overhang,
        // and the missing piece to <member>.short
        auto &found { line_named( w[ 0 ] ) };
        auto const nominal { dot( point( w[ 2 ] ) - found.origin, found.direction ) };
        auto const end { number( w[ 3 ] ) };
        auto const inset { number( w[ 4 ] ) };
        auto const along { std::min( nominal, end - inset ) };
        found.stations[ w[ 1 ] ] = along;
        m_result.values[ w[ 0 ] + ".overhang" ] = end - along;
        m_result.values[ w[ 0 ] + ".short" ] = std::max( 0.0, nominal - ( end - inset ) );
        // when the member doesn't reach the nominal position the part stands at its end (with the margin Inset); the catalogue gives no
        // fixed distance, so it is no warning for the log (Jan, 2026-10-13: clamp 4210)
        if( nominal < 0.0 ) { warn( described( w[ 0 ] ) + " starts beyond the " + w[ 1 ] ); }
    }

    void step_limit( std::vector<std::string> const &w ) {
        // beyond the position Station at least Margin of the member which ends at End has to be left
        auto const at { station( w[ 0 ], w[ 1 ] ) };
        auto const overhang { number( w[ 2 ] ) - at };
        auto const margin { number( w[ 3 ] ) };
        m_result.values[ w[ 0 ] + ".overhang" ] = overhang;
        if( overhang < margin ) { warn( described( w[ 0 ] ) + " is " + to_text( margin - overhang ) + " m too short for the " + w[ 1 ] ); }
    }

    void step_export( std::vector<std::string> const &w ) {
        // point to the result (values <point>.y, <point>.z) - data for the editor, e.g. the attachment of the second wire on 4120 (117x/118x)
        auto const at { point( w[ 0 ] ) };
        m_result.values[ w[ 0 ] + ".y" ] = at.y;
        m_result.values[ w[ 0 ] + ".z" ] = at.z;
    }

    void step_atleast( std::vector<std::string> const &w ) {
        // position on a member not nearer to its start than Min (the clamp of the rope of the arms behind the insulator of the strut, 105x/125x)
        auto &found { line_named( w[ 0 ] ) };
        auto const at { station( w[ 0 ], w[ 1 ] ) };
        found.stations[ w[ 1 ] ] = std::max( at, number( w[ 2 ] ) );
    }

    void step_window( std::vector<std::string> const &w ) {
        auto const at { station( w[ 0 ], w[ 1 ] ) };
        if( w[ 2 ] != "-" && at < number( w[ 2 ] ) ) { warn( "the " + w[ 1 ] + " falls too close to the start of the " + w[ 0 ] ); }
        if( w[ 3 ] != "-" && at > number( w[ 3 ] ) ) { warn( "the " + w[ 1 ] + " falls too close to the end of the " + w[ 0 ] ); }
    }

    void step_anchor( std::vector<std::string> const &w ) {
        // attachment moved vertically so that a chain of the length Length + one of the holes of the part Holes reaches the point
        // Target; the hole with the least shift is chosen (the attachment of the stay on the mast is adjustable, "~1,20 m")
        auto const found { m_points.find( w[ 0 ] ) };
        if( found == m_points.end() ) { fail( "unknown point \"" + w[ 0 ] + "\"" ); }
        auto const target { point( w[ 1 ] ) };
        auto const base { number( w[ 2 ] ) };
        auto const &holes { part( w[ 3 ] ) };
        if( holes.holes.empty() ) { fail( "part \"" + holes.name + "\" has no adjustment holes" ); }
        auto const old { found->second };
        auto const dy { target.y - old.y };
        auto best { -1 };
        auto bestz { old.z };
        for( std::size_t hole = 0; hole < holes.holes.size(); ++hole ) {
            auto const reach { base + holes.holes[ hole ] };
            if( reach <= std::abs( dy ) ) { continue; }
            auto const rise { std::sqrt( reach * reach - dy * dy ) };
            for( auto const z : { target.z + rise, target.z - rise } ) {
                if( best < 0 || std::abs( z - old.z ) < std::abs( bestz - old.z ) ) { best = static_cast<int>( hole ); bestz = z; }
            }
        }
        if( best < 0 ) {
            // up to 2 cm missing: the stay horizontal on the last hole (the play of the pin, not visible; 0738/0748 at the limit)
            if( auto const longest { base + holes.holes.back() }; std::abs( dy ) - longest > 0.02 ) {
                warn( described( w[ 3 ] ) + " can't make the chain from the " + w[ 0 ] + " reach the " + w[ 1 ] + ", " + to_text( std::abs( dy ) - longest ) + " m short" );
                return;
            }
            best = static_cast<int>( holes.holes.size() ) - 1;
            bestz = target.z;
        }
        if( std::abs( bestz - old.z ) > 0.15 ) {
            warn( "the " + w[ 0 ] + " had to move " + to_text( bestz - old.z ) + " m to reach the " + w[ 1 ] );
        }
        found->second.z = bestz;
        m_result.values[ w[ 0 ] + ".shift" ] = bestz - old.z;
        m_result.values[ w[ 3 ] + ".hole" ] = best;
    }

    void step_chain( std::vector<std::string> const &w ) {
        // chain of a stepwise length (Length + one of the holes of the part Holes) from the point Anchor to a point moved
        // by Side from the axis of a member, at a position Station chosen so that the distance Reference - Station lies
        // in the range Min..Max as near to Nominal as possible ("-" in place of Min or Max - without this bound)
        auto &found { line_named( w[ 0 ] ) };
        auto const &newstation { w[ 1 ] };
        auto const anchor { point( w[ 2 ] ) };
        auto const side { number( w[ 3 ] ) };
        auto const base { number( w[ 4 ] ) };
        auto const &holes { part( w[ 5 ] ) };
        auto const reference { station( w[ 0 ], w[ 6 ] ) };
        auto const gapmin { limit( w[ 7 ], -std::numeric_limits<double>::infinity() ) };
        auto const gap { number( w[ 8 ] ) };
        auto const gapmax { limit( w[ 9 ], std::numeric_limits<double>::infinity() ) };
        if( holes.holes.empty() ) { fail( "part \"" + holes.name + "\" has no adjustment holes" ); }
        auto const pinbase { found.origin + found.normal * side - anchor };
        auto const along { dot( pinbase, found.direction ) };
        auto best { -1 };
        auto bestdistance { 0.0 };
        auto bestpenalty { 0.0 };
        auto bestfits { false };
        // hole forced in the entry (a correction seen in the field, user 2026-11-18: which hole of 4400 the pin goes into); 0 - chosen
        auto forced { -1 };
        if( auto const hole { m_input.overrides.find( "#" + w[ 5 ] + "_hole" ) }; hole != m_input.overrides.end() ) {
            forced = std::stoi( hole->second ) - 1;
            if( forced < 0 || forced >= static_cast<int>( holes.holes.size() ) ) { forced = -1; }
        }
        for( std::size_t hole = 0; hole < holes.holes.size(); ++hole ) {
            if( forced >= 0 && static_cast<int>( hole ) != forced ) { continue; }
            auto const reach { base + holes.holes[ hole ] };
            auto const discriminant { along * along - dot( pinbase, pinbase ) + reach * reach };
            if( discriminant < 0.0 ) { continue; }
            for( auto const sign : { -1.0, 1.0 } ) {
                auto const distance { -along + sign * std::sqrt( discriminant ) };
                auto const offset { reference - distance };
                auto const fits { offset >= gapmin - 1e-9 && offset <= gapmax + 1e-9 };
                auto const penalty { std::abs( offset - gap ) };
                if( best < 0 || ( fits && false == bestfits ) || ( fits == bestfits && penalty < bestpenalty ) ) {
                    best = static_cast<int>( hole );
                    bestdistance = distance;
                    bestpenalty = penalty;
                    bestfits = fits;
                }
            }
        }
        auto chosen { reference - gap };
        if( best < 0 ) {
            // chain too short to reach the member at all: the recommended position, the parts set in line in spite of the gap
            warn( described( w[ 5 ] ) + " can't make the chain from the " + w[ 2 ] + " reach the " + w[ 0 ] );
            best = static_cast<int>( holes.holes.size() ) - 1;
        }
        else {
            chosen = bestdistance;
            if( false == bestfits && forced < 0 ) {
                warn( "no hole of \"" + holes.name + "\" puts the " + newstation + " " + range_text( gapmin, gapmax ) + " m from the " + w[ 6 ] + ", the nearest gives " + to_text( reference - chosen ) + " m" );
            }
        }
        found.stations[ newstation ] = chosen;
        m_result.values[ newstation + ".hole" ] = best;
        m_result.values[ newstation + ".gap" ] = reference - chosen;
    }

    void step_place( std::vector<std::string> const &w ) {
        auto role { w[ 0 ] };
        if( role[ 0 ] == '?' ) { role.erase( 0, 1 ); if( false == has_role( role ) ) { return; } }
        auto const &placedpart { part( role ) };
        put( place( role, placedpart.name, point( w[ 1 ] ), direction( w[ 2 ] ), rest_axis( w[ 3 ] ) ) );
    }

    void step_roll( std::vector<std::string> const &w ) {
        // quarter of a turn about its own axis; with a condition: only when the scheme has the given role
        if( w[ 1 ] != "-" && false == has_role( w[ 1 ] ) ) { return; }
        auto *target { placed( w[ 0 ] ) };
        if( target == nullptr ) { fail( R"("roll" of ")" + w[ 0 ] + "\", which isn't placed yet" ); }
        // the rope stretched along its own Z axis (armropes): a turn around Y put it across, along the track (1250, Jan, 2026-12-26)
        if( target->scale[ 2 ] != target->scale[ 0 ] && target->scale[ 1 ] == target->scale[ 0 ] ) { return; }
        roll_quarter( *target );
    }

    void step_flip( std::vector<std::string> const &w ) {
        // half of a turn about its own longitudinal axis (local Y): local X and Z to the opposite side (6010: the eye of the stay at the top, the clamp of the registration tube at the bottom)
        auto *target { placed( w[ 0 ] ) };
        if( target == nullptr ) { fail( R"("flip" of ")" + w[ 0 ] + "\", which isn't placed yet" ); }
        for( auto const index : { 0, 3, 6, 2, 5, 8 } ) { target->rotation[ index ] = -target->rotation[ index ]; }
    }

    void step_snap( std::vector<std::string> const &w ) {
        // position on a member moved to the nearest middle between neighbouring points <prefix>_1, _2, ... of the part of the role
        // (the points lie along -Y of the part, the zero of the part at the start of the member): the clamp 6710 as a U-bolt through two holes of 6010
        auto &found { line_named( w[ 0 ] ) };
        auto const station { found.stations.find( w[ 1 ] ) };
        if( station == found.stations.end() ) { fail( "line \"" + w[ 0 ] + "\" has no station \"" + w[ 1 ] + "\"" ); }
        auto const &holder { part( w[ 2 ] ) };
        std::vector<double> marks;
        for( int index = 1; ; ++index ) {
            auto const mark { holder.points.find( std::format( "{}_{}", w[ 3 ], index ) ) };
            if( mark == holder.points.end() ) { break; }
            marks.push_back( -mark->second.first );
        }
        if( marks.size() < 2 ) { fail( "part \"" + holder.name + "\" has fewer than two \"" + w[ 3 ] + "_N\" points" ); }
        std::ranges::sort( marks );
        auto best { 0.5 * ( marks[ 0 ] + marks[ 1 ] ) };
        auto pair { 1 };
        for( std::size_t index = 1; index + 1 < marks.size(); ++index ) {
            auto const middle { 0.5 * ( marks[ index ] + marks[ index + 1 ] ) };
            if( std::abs( middle - station->second ) < std::abs( best - station->second ) ) { best = middle; pair = static_cast<int>( index ) + 1; }
        }
        auto const shift { best - station->second };
        if( std::abs( shift ) > 0.03 ) {
            warn( "the " + w[ 1 ] + " on the " + w[ 0 ] + " is " + to_text( shift ) + " m from the nearest pair of " + w[ 3 ] + " points of \"" + holder.name + "\"" );
        }
        m_result.values[ w[ 1 ] + ".pair" ] = pair;
        m_result.values[ w[ 1 ] + ".snap" ] = shift;
        station->second = best;
    }

    void step_platform( std::vector<std::string> const &w ) {
        // platform strut 6010 (role strut) held by a stay without an insulator: the loop of the strut on the attachment StrutMount moved
        // vertically, the stay (stay + a hole of stay_end) from the attachment StayMount to the fixed eye "eye" of the strut, the column from the axis of the plate
        // 6710 (plate) to the messenger wire Messenger tilts freely (Jan). For each pair of holes for the U-bolt (hole_N, role
        // hanger_mount) and each hole of the end fitting of the stay such a drop of the attachment of the strut is looked for with which the column
        // exactly reaches the messenger wire; the least drop is chosen, among equal ones - the column nearest to the vertical.
        auto const mount { point( w[ 0 ] ) };
        auto const staymount { point( w[ 1 ] ) };
        auto const messenger { point( w[ 2 ] ) };
        auto const &strutpart { part( "strut" ) };
        auto const &endpart { part( "stay_end" ) };
        auto const lug { point_of( strutpart, "eye" ) };                     // (Y, Z) in the axes of the tube: Y along -tube
        auto const lugstation { -lug.y };
        auto const lugside { lug.z };                                        // eye of the stay over the axis of the tube (models 6010 since 2026-10-16)
        auto const pivotside { -point_of( part( "hanger_mount" ), "eye" ).z }; // axis of the plate under the tube
        auto const &plate { part( "plate" ) };
        auto const &hanger { part( "hanger" ) };
        auto const &clamp { part( "messenger_clamp" ) };
        auto const column { ( point_of( plate, "pivot" ).z - point_of( plate, "eye" ).z ) + part( "hanger_insulator" ).length - point_of( hanger, "eye" ).z + clamp.hook[ 1 ] };
        auto const pairs { hole_pairs( strutpart ) };
        if( pairs.empty() ) { fail( "part \"" + strutpart.name + R"(" has no pairs of "hole_N" points)" ); }
        auto const lugradius { std::sqrt( lugstation * lugstation + lugside * lugside ) };
        auto const lugangle { std::atan2( lugside, lugstation ) };          // angle of the eye over the axis of the tube, seen from the loop
        platform_frame const frame { mount, staymount, messenger, lugradius, lugangle, pivotside, column };
        platform_choice best;
        for( auto const station : pairs ) {
            for( std::size_t hole = 0; hole < endpart.holes.size(); ++hole ) {
                auto const stay { number( "stay.length" ) + endpart.holes[ hole ] };
                frame.search( station, stay, static_cast<int>( hole ), best );
            }
        }
        if( best.hole < 0 ) { fail( "no position of the platform strut \"" + strutpart.name + "\" lets the stay and the hanging column reach the messenger" ); }
        auto const hanging { unit( messenger - best.pose.pivot ) };
        make_line( "strut", best.pose.origin, best.pose.direction );
        auto &strut { line_named( "strut" ) };
        strut.stations[ "top" ] = best.station;
        strut.stations[ "lug" ] = lugstation;
        m_points[ "strut_pin" ] = best.pose.origin;
        m_points[ "stay_pin" ] = best.pose.origin + best.pose.direction * lugstation + upward_normal( best.pose.direction ) * lugside;
        m_points[ "plate_pivot" ] = best.pose.pivot;
        make_line( "column", best.pose.pivot, hanging );
        m_result.values[ "strut.drop" ] = best.drop;
        m_result.values[ "stay_end.hole" ] = best.hole;
        m_result.values[ "column.tilt" ] = std::atan2( hanging.y, -hanging.z ) * 180.0 / std::numbers::pi;
        // the drop of the attachment is no warning: the platform tube is made of polymer, the mounting may go down even to a metre over the ground (Jan)
    }

    // points by which the upper bar joins the eye of a tee strut: "eye", holes hole_N, and without them the end of the bar
    std::vector<std::pair<std::string, vec2>> bar_joints( cantilever_part const &Bar ) {
        std::vector<std::pair<std::string, vec2>> joints;
        if( Bar.points.contains( "eye" ) ) { joints.emplace_back( "eye", point_of( Bar, "eye" ) ); }
        for( int index = 1; index < 20; ++index ) {
            auto const name { std::format( "hole_{}", index ) };
            if( !Bar.points.contains( name ) ) { break; }
            joints.emplace_back( name, point_of( Bar, name ) );
        }
        if( joints.empty() ) { joints.emplace_back( "length", vec2 { -Bar.length, 0.0 } ); }
        return joints;
    }
    // angle reduced to the range -pi .. pi
    static double normalized( double Angle ) {
        auto const pi { std::numbers::pi };
        while( Angle > pi ) { Angle -= 2.0 * pi; }
        while( Angle < -pi ) { Angle += 2.0 * pi; }
        return Angle;
    }

    void step_tee( std::vector<std::string> const &w ) {
        // cantilever of a tee section (old catalogue of Kolprojekt, 01xx, 09xx): the insulator 7110 (role strut_insulator) on the attachment
        // StrutMount and the tee strut 6101 (role strut) are a single rigid body which turns about the attachment; the upper bar
        // (role stay, length to the point "eye") with the insulator 7120 (role stay_insulator) from the attachment StayMount lies horizontally and joins
        // the point "eye" of the strut; the messenger wire lies in a saddle (role messenger_clamp, point "rope") on the horizontal arm
        // of the strut, in the range slide_horizontal_min..max. Position of the body: the angle from the condition of a horizontal bar at the given horizontal position
        // of the upper attachment, the height of the lower attachment from the height of the messenger wire (value strut.drop), the height of the upper attachment
        // from the height of the eye of the strut (stay_mount.shift). Members: strut_insulator, tee (axis of the horizontal arm, rotation of the body),
        // stay (the bar), leg (the line slide_min..slide_max of the oblique arm, the position "end" at its end).
        auto const mount { point( w[ 0 ] ) };
        auto const upper { point( w[ 1 ] ) };
        auto const rope { point( w[ 2 ] ) };
        auto const &strutpart { part( "strut" ) };
        auto const slidemin { point_of( strutpart, "slide_min" ) };
        auto const slidemax { point_of( strutpart, "slide_max" ) };
        auto const flatmin { point_of( strutpart, "slide_horizontal_min" ) };
        auto const flatmax { point_of( strutpart, "slide_horizontal_max" ) };
        auto const eye { point_of( strutpart, "eye" ) };
        auto const ropez { point_of( part( "messenger_clamp" ), "rope" ).z };
        auto const legdir { unit( slidemax - slidemin ) };                 // oblique arm in the axes of the part (in -Y and up)
        auto const insulator { part( "strut_insulator" ).length };
        auto const topinsulator { part( "stay_insulator" ).length };
        auto const base { legdir * insulator };                             // from the attachment to the zero of the strut, the body at rest
        auto const body { base + eye };                                     // from the attachment to the eye of the strut
        // the horizontal bar joins the eye of the strut with its point "eye" (tilting ones, 4310) or with one of the holes hole_N
        // (non-tilting ones, 4320; the hole with the least rotation of the body, without a preference - Jan, 2026-10-18); the point of the bar lies
        // -z under its axis. The body is turned about the lower attachment so that the eye is a length of the bar before the upper attachment
        auto const &barpart { part( "stay" ) };
        auto const joints { bar_joints( barpart ) };
        auto const reach { length( body ) };
        auto const alpha { std::atan2( body.z, body.y ) };
        auto tilt { 0.0 };
        auto best { -1 };
        vec2 joint;
        for( std::size_t index = 0; index < joints.size(); ++index ) {
            auto const need { upper.y - ( topinsulator - joints[ index ].second.y ) - mount.y };
            if( std::abs( need ) > reach ) { continue; }
            auto const turn0 { std::acos( need / reach ) };
            auto const first { normalized( turn0 - alpha ) };
            auto const second { normalized( -turn0 - alpha ) };
            auto const candidate { std::abs( first ) < std::abs( second ) ? first : second };
            if( best < 0 || std::abs( candidate ) < std::abs( tilt ) ) { tilt = candidate; best = static_cast<int>( index ); joint = joints[ index ].second; }
        }
        if( best < 0 ) { fail( "the strut \"" + strutpart.name + "\" can't reach the top bar \"" + barpart.name + "\" from its mount" ); }
        m_result.values[ "stay.joint" ] = joints[ best ].first.compare( 0, 5, "hole_" ) == 0 ? std::stod( joints[ best ].first.substr( 5 ) ) : 0.0;
        if( std::abs( tilt ) > 5.0 * std::numbers::pi / 180.0 ) {
            warn( "the strut \"" + strutpart.name + "\" is tilted by " + to_text( tilt * 180.0 / std::numbers::pi ) + " degrees to meet the top bar" );
        }
        // messenger wire in the saddle: position of the saddle on the arm and height of the lower attachment
        auto const along { rotate( toward_track, tilt ) };
        auto const offset { rotate( base + flatmin, tilt ) + rotate( vec2 { 0.0, ropez }, tilt ) };
        if( std::abs( along.y ) < 1e-6 ) { fail( "the strut \"" + strutpart.name + "\" stands vertical" ); }
        auto const slide { ( rope.y - mount.y - offset.y ) / along.y };
        vec2 const strutpin { mount.y, rope.z - offset.z - along.z * slide };
        auto const flatlength { length( flatmax - flatmin ) };
        if( slide < -1e-3 ) { warn( "the messenger is " + to_text( -slide ) + " m short of the saddle slide on the strut \"" + strutpart.name + "\"" ); }
        if( slide > flatlength + 1e-3 ) { warn( "the messenger is " + to_text( slide - flatlength ) + " m beyond the saddle slide on the strut \"" + strutpart.name + "\"" ); }
        auto const lug { strutpin + rotate( body, tilt ) };
        vec2 const stay { upper.y, lug.z - joint.z };
        auto const barline { unit( vec2 { lug.y, stay.z } - stay ) };
        m_points[ "strut_pin" ] = strutpin;
        m_points[ "strut_start" ] = strutpin + rotate( base, tilt );
        m_points[ "stay_pin" ] = stay;
        m_points[ "stay_start" ] = stay + barline * topinsulator;
        m_points[ "strut_eye" ] = lug;
        m_points[ "saddle" ] = strutpin + rotate( base + flatmin, tilt ) + along * slide;
        // all the named points of the strut in the axes of the cantilever: strut.<point> (e.g. strut.hole_2 - the clamp of the cord 4230)
        for( auto const &[pointName, pointAt] : strutpart.points ) {
            m_points[ "strut." + pointName ] = strutpin + rotate( base + vec2 { pointAt.first, pointAt.second }, tilt );
        }
        make_line( "strut_insulator", strutpin, rotate( legdir, tilt ) );
        make_line( "tee", strutpin + rotate( base, tilt ), along );
        make_line( "stay", stay, barline );
        make_line( "leg", strutpin + rotate( base + slidemin, tilt ), rotate( legdir, tilt ) ).stations[ "end" ] = length( slidemax - slidemin );
        m_result.values[ "strut.drop" ] = mount.z - strutpin.z;
        m_result.values[ "stay_mount.shift" ] = stay.z - upper.z;
        m_result.values[ "strut.tilt" ] = tilt * 180.0 / std::numbers::pi;
        m_result.values[ "messenger_clamp.slide" ] = slide;
    }

    void step_tee_bar( std::vector<std::string> const &w ) {
        // non-tilting tee with the saddle on the upper bar (0109 versions 1 and 5): the bar (role stay) with its insulator (stay_insulator)
        // horizontal from the attachment StayMount, the saddle (messenger_clamp, point "rope") on the bar in the range slide_horizontal_min..max,
        // the strut (strut) with its insulator (strut_insulator) as a rigid body from the attachment StrutMount, the point Point of the strut at the point
        // "eye" of the bar. The height of the bar from the messenger wire (stay_mount.shift), the rotation of the body from the horizontal distance, the height of the lower attachment
        // from the height of the eye of the bar (strut.drop). Axis of the insulator: slide_min..slide_max of the strut or the line from the zero to Point.
        auto const mount { point( w[ 0 ] ) };
        auto const upper { point( w[ 1 ] ) };
        auto const rope { point( w[ 2 ] ) };
        auto const &strutpart { part( "strut" ) };
        auto const &barpart { part( "stay" ) };
        auto const joint { point_of( strutpart, w[ 3 ] ) };
        auto const axis { ( strutpart.points.contains( "slide_min" ) && strutpart.points.contains( "slide_max" ) )
            ? unit( point_of( strutpart, "slide_max" ) - point_of( strutpart, "slide_min" ) ) : unit( joint ) };
        auto const bareye { point_of( barpart, "eye" ) };
        auto const flatmin { point_of( barpart, "slide_horizontal_min" ) };
        auto const flatmax { point_of( barpart, "slide_horizontal_max" ) };
        auto const ropez { point_of( part( "messenger_clamp" ), "rope" ).z };
        auto const insulator { part( "strut_insulator" ).length };
        auto const topinsulator { part( "stay_insulator" ).length };
        // bar: its axis at the height of the messenger wire minus the saddle
        auto const barz { rope.z - ropez - flatmin.z };
        vec2 const stay { upper.y, barz };
        vec2 const barzero { upper.y - topinsulator, barz };
        auto const eye { barzero + bareye };
        // strut: rotation of the body so that the point Point is at the horizontal position of the eye of the bar
        auto const base { axis * insulator };
        auto const body { base + joint };
        auto const reach { length( body ) };
        auto const dy { eye.y - mount.y };
        if( std::abs( dy ) > reach ) { fail( "the strut \"" + strutpart.name + "\" can't reach the eye of the top bar \"" + barpart.name + "\"" ); }
        auto const angle { std::acos( dy / reach ) };                       // direction of the body over the horizontal, up
        auto const tilt { std::remainder( angle - std::atan2( body.z, body.y ), 2.0 * std::numbers::pi ) };
        vec2 const strutpin { mount.y, eye.z - reach * std::sin( angle ) };
        auto const slide { barzero.y + flatmin.y - rope.y };
        auto const flatlength { length( flatmax - flatmin ) };
        if( slide < -1e-3 ) { warn( "the messenger is " + to_text( -slide ) + " m short of the saddle slide on the bar \"" + barpart.name + "\"" ); }
        if( slide > flatlength + 1e-3 ) { warn( "the messenger is " + to_text( slide - flatlength ) + " m beyond the saddle slide on the bar \"" + barpart.name + "\"" ); }
        m_points[ "strut_pin" ] = strutpin;
        m_points[ "strut_start" ] = strutpin + rotate( base, tilt );
        m_points[ "stay_pin" ] = stay;
        m_points[ "stay_start" ] = barzero;
        m_points[ "saddle" ] = vec2 { rope.y, barz + flatmin.z };
        for( auto const &[pointName, pointAt] : strutpart.points ) {
            m_points[ "strut." + pointName ] = strutpin + rotate( base + vec2 { pointAt.first, pointAt.second }, tilt );
        }
        // named points of the bar in the axes of the cantilever: stay.<point> (e.g. stay.hole_1 - the clamp of the cord 4230 at the end of the bar)
        for( auto const &[pointName, pointAt] : barpart.points ) {
            m_points[ "stay." + pointName ] = barzero + vec2 { pointAt.first, pointAt.second };
        }
        make_line( "strut_insulator", strutpin, rotate( axis, tilt ) );
        make_line( "tee", strutpin + rotate( base, tilt ), rotate( toward_track, tilt ) );
        make_line( "stay", stay, toward_track );
        // range of the slide on the strut (joint 4360 on 6103): the member "leg" from slide_min to slide_max, the position "end"
        if( strutpart.points.contains( "slide_min" ) && strutpart.points.contains( "slide_max" ) ) {
            auto const slidemin { point_of( strutpart, "slide_min" ) };
            auto const slidemax { point_of( strutpart, "slide_max" ) };
            make_line( "leg", strutpin + rotate( base + slidemin, tilt ), rotate( unit( slidemax - slidemin ), tilt ) ).stations[ "end" ] = length( slidemax - slidemin );
        }
        m_result.values[ "strut.drop" ] = mount.z - strutpin.z;
        m_result.values[ "stay_mount.shift" ] = barz - upper.z;
        m_result.values[ "strut.tilt" ] = tilt * 180.0 / std::numbers::pi;
        m_result.values[ "messenger_clamp.slide" ] = slide;
    }

    void step_stretch( std::vector<std::string> const &w ) {
        // part stretched between two points, scaled along its axis at rest
        auto role { w[ 0 ] };
        auto const optional { role[ 0 ] == '?' };
        if( optional ) { role.erase( 0, 1 ); }
        auto const from { point( w[ 1 ] ) };
        auto to { point( w[ 2 ] ) };
        if( role == "cord" && ( false == optional || has_role( role ) ) ) { cord_band( to ); }
        auto const span { length( to - from ) };
        m_result.values[ role + ".span" ] = span;
        if( optional && false == has_role( role ) ) { return; }
        auto const &stretched { part( role ) };
        auto placement { place( role, stretched.name, from, unit( to - from ), rest_axis( w[ 3 ] ) ) };
        auto const axis { ( w[ 3 ][ 1 ] == 'y' ? 1 : 2 ) };
        if( stretched.length > 1e-6 ) { placement.scale[ axis ] = span / stretched.length; }
        for( int across = 0; across < 3; ++across ) { if( across != axis ) { placement.scale[ across ] *= stretched.girth; } }
        put( placement );
    }

    // part stretched to the length Span along its axis at rest Rest (+y, -z ...), thicker across it
    static void stretch_part( cantilever_placement &Placement, cantilever_part const &Part, std::string const &Rest, double const Span ) {
        auto const axis { ( Rest[ 1 ] == 'y' ? 1 : 2 ) };
        if( Part.length > 1e-6 ) { Placement.scale[ axis ] = Span / Part.length; }
        for( int across = 0; across < 3; ++across ) { if( across != axis ) { Placement.scale[ across ] *= Part.girth; } }
    }

    void step_vee( std::vector<std::string> const &w ) {
        // two identical parts stretched from the point From to two points on both sides of the point To, spread
        // along the track (X) by +-Spread: a cord in the shape of a V. The second part gets the role <role>_2
        auto role { w[ 0 ] };
        auto const optional { role[ 0 ] == '?' };
        if( optional ) { role.erase( 0, 1 ); }
        auto const from { point( w[ 1 ] ) };
        auto to { point( w[ 2 ] ) };
        // cord to a band on the strut (a correction seen in the field): a single cord to the eye of the band in place of the "V" to the messenger wire
        if( role == "cord" && ( false == optional || has_role( role ) ) && cord_band( to ) ) {
            auto const &stretched { part( role ) };
            auto const span { length( to - from ) };
            m_result.values[ role + ".span" ] = span;
            auto placement { place( role, stretched.name, from, unit( to - from ), rest_axis( w[ 4 ] ) ) };
            stretch_part( placement, stretched, w[ 4 ], span );
            put( placement );
            return;
        }
        auto const spread { number( w[ 3 ] ) };
        auto const legs { std::sqrt( spread * spread + dot( to - from, to - from ) ) };
        m_result.values[ role + ".span" ] = legs;
        if( optional && false == has_role( role ) ) { return; }
        auto const &stretched { part( role ) };
        for( auto const side : { -1.0, 1.0 } ) {
            std::array<double, 3> const direction { side * spread / legs, ( to.y - from.y ) / legs, ( to.z - from.z ) / legs };
            auto placement { place_3d( side < 0.0 ? role : role + "_2", stretched.name, from, direction, w[ 4 ] ) };
            stretch_part( placement, stretched, w[ 4 ], legs );
            put( placement );
        }
    }

    // set of arms on a rope (127x and alike, user 2026-11-18): tilted about the axis of the wire so that the arms point
    // at the eye of the rope on the strut (when the eye isn't at the height of the suspension - mountings moved, limits on the tube)
    void tilt_hung_arms( vec2 const &From ) {
        if( m_hung_role.empty() || false == has_role( m_hung_role ) ) { return; }
        auto const &set { part( m_hung_role ) };
        auto const found { set.points.find( "holder" ) };
        if( found == set.points.end() || false == ( found->second.first > 1e-3 ) ) { return; }
        auto const side { m_hung_flip ? -1.0 : 1.0 };
        auto const &wire { m_points[ "wire" ] };
        auto const across { side * ( From.y - wire.y ) };
        if( false == ( across > 1e-3 ) ) { return; }
        auto const target { std::atan2( From.z - wire.z, across ) };
        auto const natural { std::atan2( found->second.second, found->second.first ) };
        auto const tilt { ( target - natural ) * 180.0 / std::numbers::pi };
        m_result.values[ "arms.tilt" ] = tilt;
        if( std::abs( tilt ) > 0.01 ) { put_arm_set( m_hung_role, set, m_hung_flip, tilt ); }
    }
    // arms already put (a role beginning with arms) with the point Point; Armsonly: only the parts of the kind "arms"
    std::vector<cantilever_placement> placed_arms( std::string const &Point, bool const Armsonly ) const {
        std::vector<cantilever_placement> arms;
        for( auto const &placed : m_result.parts ) {
            if( placed.role.rfind( "arms", 0 ) != 0 ) { continue; }
            if( auto const *armpart { m_catalog.part( placed.part ) }; armpart == nullptr || ( Armsonly && armpart->kind != "arms" ) || !armpart->points.contains( Point ) ) { continue; }
            arms.push_back( placed );
        }
        return arms;
    }
    // point X Y Z of the axes of a placed part in the axes of the cantilever
    static void placed_point( cantilever_placement const &Placement, double const X, double const Y, double const Z, std::array<double, 3> &Out ) {
        for( int row = 0; row < 3; ++row ) {
            Out[ row ] = Placement.position[ row ] + Placement.rotation[ row * 3 + 0 ] * X + Placement.rotation[ row * 3 + 1 ] * Y + Placement.rotation[ row * 3 + 2 ] * Z;
        }
    }
    // cord Cord in space from From to To. Turned: turned by 90 degrees about its own axis. Doesn't put one which is too short
    void put_cord( std::string const &Role, cantilever_part const &Cord, std::array<double, 3> const &From, std::array<double, 3> const &To, bool const Turned ) {
        std::array<double, 3> d { To[ 0 ] - From[ 0 ], To[ 1 ] - From[ 1 ], To[ 2 ] - From[ 2 ] };
        auto const span { std::sqrt( d[ 0 ] * d[ 0 ] + d[ 1 ] * d[ 1 ] + d[ 2 ] * d[ 2 ] ) };
        if( span < 1e-6 ) { return; }
        for( auto &value : d ) { value /= span; }
        // Z of the part along the cord, X of the part: the axis of the track without its component along the cord
        std::array<double, 3> x { 1.0 - d[ 0 ] * d[ 0 ], -d[ 0 ] * d[ 1 ], -d[ 0 ] * d[ 2 ] };
        auto const size { std::sqrt( x[ 0 ] * x[ 0 ] + x[ 1 ] * x[ 1 ] + x[ 2 ] * x[ 2 ] ) };
        for( auto &value : x ) { value /= size; }
        std::array<double, 3> const y { d[ 1 ] * x[ 2 ] - d[ 2 ] * x[ 1 ], d[ 2 ] * x[ 0 ] - d[ 0 ] * x[ 2 ], d[ 0 ] * x[ 1 ] - d[ 1 ] * x[ 0 ] };
        cantilever_placement placement;
        placement.role = Role;
        placement.part = Cord.name;
        for( int row = 0; row < 3; ++row ) {
            placement.position[ row ] = From[ row ];
            // rotation by 90 degrees about the axis of the cord: X of the part = former Y, Y of the part = -former X
            placement.rotation[ row * 3 + 0 ] = Turned ? y[ row ] : x[ row ];
            placement.rotation[ row * 3 + 1 ] = Turned ? -x[ row ] : y[ row ];
            placement.rotation[ row * 3 + 2 ] = d[ row ];
        }
        if( Cord.length > 1e-6 ) { placement.scale[ 2 ] = span / Cord.length; }
        placement.scale[ 0 ] *= Cord.girth; placement.scale[ 1 ] *= Cord.girth;
        m_result.values[ Role + ".span" ] = span;
        put( placement );
    }

    void step_armropes( std::vector<std::string> const &w ) {
        // ropes of the arms (105x, 125x, 127x): from the point From to the eye (holder) of each arm already put (a role beginning with arms,
        // a part with the point holder) - two separate ropes for a pair. The cord turned by 90 degrees about its own axis relative to stretch
        // (its flat side vertical). Roles: Rope, Rope.2, ...
        auto rope { w[ 0 ] };
        if( rope[ 0 ] == '?' ) { rope.erase( 0, 1 ); }
        if( false == has_role( rope ) ) { return; }
        auto const &cord { part( rope ) };
        auto const from2 { point( w[ 1 ] ) };
        std::array<double, 3> const from { 0.0, from2.y, from2.z };
        tilt_hung_arms( from2 );
        auto const arms { placed_arms( "holder", true ) };
        for( std::size_t index = 0; index < arms.size(); ++index ) {
            auto const &arm { arms[ index ] };
            auto const *armpart { m_catalog.part( arm.part ) };
            if( armpart == nullptr ) { continue; }
            auto const &[ holdY, holdZ ] { armpart->points.at( "holder" ) };
            auto const foundx { armpart->points_x.find( "holder" ) };
            auto const holdx { foundx != armpart->points_x.end() ? foundx->second : 0.0 };
            std::array<double, 3> to;
            placed_point( arm, holdx, holdY, holdZ, to );
            put_cord( ( index == 0 ? rope : std::format( "{}.{}", rope, index + 1 ) ), cord, from, to, true );
        }
    }

    void step_armcords( std::vector<std::string> const &w ) {
        // cords of the steady arms to the messenger wire (106x, 1054): on each arm already put (a role beginning with arms) with the point
        // "cord_nom" the clamp Clamp at this point (turned as the arm, the tube along Y of the arm), from its eye the cord Cord to the point To
        // (messenger wire). A single arm: a cord in a V to two points spread along the track by +-Spread; several arms: each one
        // vertically to the point To moved along the track by +-Spread on the side of the arm. Without arms with the point cord_nom it does nothing.
        auto cordrole { w[ 0 ] };
        if( cordrole[ 0 ] == '?' ) { cordrole.erase( 0, 1 ); }
        auto clamprole { w[ 1 ] };
        if( clamprole[ 0 ] == '?' ) { clamprole.erase( 0, 1 ); }
        if( false == has_role( cordrole ) || false == has_role( clamprole ) ) { return; }
        auto const &cord { part( cordrole ) };
        auto const &clamp { part( clamprole ) };
        auto const to { point( w[ 2 ] ) };
        auto const spread { number( w[ 3 ] ) };
        auto const arms { placed_arms( "cord_nom", false ) };
        if( arms.empty() ) { return; }
        for( std::size_t index = 0; index < arms.size(); ++index ) {
            auto const &arm { arms[ index ] };
            auto const *armpart { m_catalog.part( arm.part ) };
            if( armpart == nullptr ) { continue; }
            auto const &[ nominalY, nominalZ ] { armpart->points.at( "cord_nom" ) };
            auto const foundx { armpart->points_x.find( "cord_nom" ) };
            std::array<double, 3> at;
            placed_point( arm, ( foundx != armpart->points_x.end() ? foundx->second : 0.0 ), nominalY, nominalZ, at );
            auto clampplacement { arm };
            clampplacement.role = std::format( "{}.{}", clamprole, index + 1 );
            clampplacement.part = clamp.name;
            clampplacement.model.clear();
            std::ranges::fill(clampplacement.scale, 1.0 );
            std::ranges::copy(at, std::begin( clampplacement.position ) );
            put( clampplacement );
            std::array<double, 3> eye;
            placed_point( clampplacement, 0.0, 0.0, clamp.eye, eye );
            auto const suffix { std::format( ".{}", index + 1 ) };
            if( arms.size() == 1 ) {
                for( auto const side : { -1.0, 1.0 } ) {
                    std::array<double, 3> const target { side * spread, to.y, to.z };
                    put_cord( cordrole + suffix + ( side < 0.0 ? "" : "_2" ), cord, eye, target, false );
                }
            }
            else {
                std::array<double, 3> const target { ( eye[ 0 ] < 0.0 ? -spread : spread ), to.y, to.z };
                put_cord( cordrole + suffix, cord, eye, target, false );
            }
        }
    }

    void step_setarms( std::vector<std::string> const &w ) {
        // set of arms without a bracket on the tube (arms on a rope, 105x, 125x): the set with its zero at the point of the wire, Side as in hangarms;
        // the suspension point (holder) of the set goes to the point <role>_holder. Does nothing without the role of the set
        auto setrole { w[ 0 ] };
        if( setrole[ 0 ] == '?' ) { setrole.erase( 0, 1 ); }
        if( false == has_role( setrole ) ) { return; }
        auto const &set { part( setrole ) };
        auto const flip { point( w[ 1 ] ).y < 0.0 };
        auto const found { set.points.find( "holder" ) };
        if( found == set.points.end() ) { fail( "part \"" + set.name + R"(" has no "holder" point)" ); }
        put_arm_set( setrole, set, flip );
        m_points[ setrole + "_holder" ] = m_points[ "wire" ] + vec2 { ( flip ? -1.0 : 1.0 ) * found->second.first, found->second.second };
        // set on a rope: "armropes" tilts it later towards the eye of the rope
        m_hung_role = setrole;
        m_hung_flip = flip;
    }

    // named point of the model of a part; nullptr when there is none
    static std::pair<double, double> const *find_point( cantilever_part const &Part, char const *Name ) {
        auto const found { Part.points.find( Name ) };
        return ( found != Part.points.end() ? &found->second : nullptr );
    }
    // head of the bracket of the arms with its eye at the given point
    void put_arm_head( std::string const &Role, cantilever_part const *Head, vec2 const &At, bool const Flip ) {
        if( Head == nullptr ) { return; }
        auto headplacement { place( Role, Head->name, At, toward_support, toward_support ) };
        if( Flip ) { turn_back( headplacement ); }
        put( headplacement );
    }
    // bracket with holes (4290): the hole nearest to the suspension point Drop under the zero of the bracket
    std::pair<double, double> const *nearest_arm_hole( cantilever_part const &Bracket, double const Drop, std::string const &Setrole ) {
        std::pair<double, double> const *best { nullptr };
        std::string bestname;
        for( int hole = 1; hole < 20; ++hole ) {
            auto const name { std::format( "hole_{}", hole ) };
            auto const *found { find_point( Bracket, name.c_str() ) };
            if( found == nullptr ) { break; }
            if( best == nullptr || std::abs( Drop + found->second ) < std::abs( Drop + best->second ) ) { best = found; bestname = name; }
        }
        if( std::abs( Drop + best->second ) > 0.01 ) {
            warn( "no hole of arm holder \"" + Bracket.name + "\" fits the arms, " + bestname + " is " + to_text( Drop + best->second ) + " m off their hanging point" );
        }
        m_result.values[ Setrole + ".hole" ] = std::stod( bestname.substr( 5 ) );
        return best;
    }
    // steplessly adjusted drop of the bracket: a warning when it is outside the range
    void check_arm_slide( cantilever_part const &Bracket, double const Low, double const High, double const Drop ) {
        if( Drop < Low - 1e-3 || Drop > High + 1e-3 ) {
            warn( "arm holder \"" + Bracket.name + "\" would need " + to_text( Drop ) + " m between the tube and the arms, its range is " + to_text( Low ) + "-" + to_text( High ) + " m" );
        }
    }
    // the bracket of the arms has to sit on the tube
    void check_arm_tube( cantilever_part const &Bracket, std::string const &Tube, double const Along ) {
        if( auto const *tubepart { has_role( Tube ) ? &part( Tube ) : nullptr }; tubepart != nullptr && ( Along < 0.0 || Along > tubepart->length ) ) {
            warn( "arm holder \"" + Bracket.name + "\" falls " + to_text( Along < 0.0 ? -Along : Along - tubepart->length ) + " m off the " + Tube + " tube" );
        }
    }

    void step_hangarms( std::vector<std::string> const &w ) {
        // set of steady arms: a complete model with its zero on the axis of the contact wire and the point "holder" (suspension on the bracket);
        // bracket on the tube of the member Line: its zero at the bottom of the tube, right above the suspension point. A bracket with the points
        // slide_min/slide_max (4240) has a steplessly adjusted drop and a head (role Head, the point "eye" in the head); a bracket with the point
        // "eye" (4250, 4260) is fixed. A set on the side of the track opposite to the mast (the point Side with Y < 0) is turned by 180 degrees.
        // Without the role of the set in the scheme the block does nothing.
        auto setrole { w[ 0 ] };
        if( setrole[ 0 ] == '?' ) { setrole.erase( 0, 1 ); }
        if( false == has_role( setrole ) ) { return; }
        auto const &set { part( setrole ) };
        auto const &bracket { part( w[ 1 ] ) };
        auto headrole { w[ 2 ] };
        if( headrole[ 0 ] == '?' ) { headrole.erase( 0, 1 ); }
        auto const *head { has_role( headrole ) ? &part( headrole ) : nullptr };
        auto const &tube { line_named( w[ 3 ] ) };
        auto const flip { point( w[ 4 ] ).y < 0.0 };
        auto const side { flip ? -1.0 : 1.0 };
        auto const *hold { find_point( set, "holder" ) };
        if( hold == nullptr ) { fail( "part \"" + set.name + R"(" has no "holder" point)" ); }
        // suspension point relative to the wire the set stands at (two catenaries: the wire of the catenary B moved to "wire")
        vec2 const hang { m_points[ "wire" ].y + side * hold->first, m_points[ "wire" ].z + hold->second };
        // zero of the bracket: moved from the suspension point by the eye of the head (the eye in -Y in the head, in +Y after the rotation)
        auto offset { 0.0 };
        if( head != nullptr ) {
            auto const *eye { find_point( *head, "eye" ) };
            if( eye != nullptr ) { offset = -side * eye->first; }
        }
        auto const bracket_y { hang.y + offset };
        // point at the bottom of the tube above this place
        if( std::abs( tube.direction.y ) < 1e-6 ) { fail( "line \"" + w[ 3 ] + "\" is vertical, the arm holder can't be placed" ); }
        auto const radius { has_role( w[ 3 ] ) ? part( w[ 3 ] ).radius : 0.019 };
        // the bracket sits on the tube and tilts with it (oblique tube 6115 in 0194, Jan, 2026-10-18): the axis Y of the bracket along
        // the tube towards the mast, Z perpendicular up; a bracket with a fixed eye (without a drop and holes) is put so that the eye is
        // at the horizontal position of the suspension point. With a horizontal tube everything is as before
        vec2 const sup { tube.direction.y < 0.0 ? vec2 { -tube.direction.y, -tube.direction.z } : tube.direction };
        vec2 const up { -sup.z, sup.y };
        auto const *fixedeye { ( find_point( bracket, "slide_min" ) == nullptr && find_point( bracket, "hole_1" ) == nullptr ) ? find_point( bracket, "eye" ) : nullptr };
        auto along { ( bracket_y - tube.origin.y ) / tube.direction.y };
        if( fixedeye != nullptr && std::abs( up.y ) > 1e-9 ) {
            along = ( bracket_y - tube.origin.y + up.y * radius - sup.y * side * fixedeye->first - up.y * fixedeye->second ) / tube.direction.y;
        }
        auto const axis { tube.at( along ) };
        vec2 const zero { axis.y - up.y * radius, axis.z - up.z * radius };
        put_arm_set( setrole, set, flip );
        auto const *slide_min { find_point( bracket, "slide_min" ) };
        auto const *slide_max { find_point( bracket, "slide_max" ) };
        auto drop { zero.z - hang.z };
        // eye of a bracket with a fixed eye on an oblique tube: the height of the eye counted after the tilt
        if( fixedeye != nullptr ) { drop = zero.z + up.z * fixedeye->second - fixedeye->second - hang.z; }
        if( slide_min != nullptr && slide_max != nullptr ) {
            auto const low { -slide_min->second };
            auto const high { -slide_max->second };
            check_arm_slide( bracket, low, high, drop );
            m_result.values[ setrole + ".slide" ] = drop;
            put_arm_head( headrole, head, vec2 { bracket_y, hang.z }, flip );
        }
        else if( find_point( bracket, "hole_1" ) != nullptr ) {
            // bracket with holes (4290): the head in the hole nearest to the suspension point
            auto const *best { nearest_arm_hole( bracket, drop, setrole ) };
            put_arm_head( headrole, head, vec2 { bracket_y, zero.z + best->second }, flip );
        }
        else {
            auto const *eye { find_point( bracket, "eye" ) };
            if( eye != nullptr && std::abs( drop + eye->second ) > 0.01 ) {
                warn( "arm holder \"" + bracket.name + "\" holds the arms " + to_text( drop + eye->second ) + " m off their hanging point" );
            }
        }
        auto bracketplacement { place( w[ 1 ], bracket.name, zero, sup, toward_support ) };
        if( flip ) { turn_back( bracketplacement ); }
        put( bracketplacement );
        check_arm_tube( bracket, w[ 3 ], along );
    }

    void step_registration( std::vector<std::string> const & ) {
        // steady arms: a fixed position relative to the contact wires
        if( m_registration == nullptr ) { fail( "unknown registration \"" + m_scheme.registration + "\"" ); }
        for( auto const &item : m_registration->items ) {
            cantilever_placement placement;
            placement.role = "registration";
            placement.part = item.part;
            std::ranges::copy(item.position, std::begin( placement.position ) );
            std::ranges::copy(item.rotation, std::begin( placement.rotation ) );
            m_result.parts.push_back( placement );
        }
    }

    // blocks of the way of assembly by their names
    void execute( cantilever_step const &Step ) {
        using step = void ( assembler::* )( std::vector<std::string> const & );
        static constexpr std::array<std::pair<std::string_view, step>, 31> steps { {
            { "point", &assembler::step_point },
            { "shift", &assembler::step_shift },
            { "side", &assembler::step_side },
            { "line", &assembler::step_line },
            { "hang", &assembler::step_hang },
            { "hangat", &assembler::step_hangat },
            { "hangto", &assembler::step_hangto },
            { "tangent", &assembler::step_tangent },
            { "level", &assembler::step_level },
            { "across", &assembler::step_across },
            { "project", &assembler::step_project },
            { "limit", &assembler::step_limit },
            { "export", &assembler::step_export },
            { "atleast", &assembler::step_atleast },
            { "window", &assembler::step_window },
            { "anchor", &assembler::step_anchor },
            { "chain", &assembler::step_chain },
            { "place", &assembler::step_place },
            { "roll", &assembler::step_roll },
            { "flip", &assembler::step_flip },
            { "snap", &assembler::step_snap },
            { "platform", &assembler::step_platform },
            { "tee", &assembler::step_tee },
            { "tee_bar", &assembler::step_tee_bar },
            { "stretch", &assembler::step_stretch },
            { "vee", &assembler::step_vee },
            { "armropes", &assembler::step_armropes },
            { "armcords", &assembler::step_armcords },
            { "setarms", &assembler::step_setarms },
            { "hangarms", &assembler::step_hangarms },
            { "registration", &assembler::step_registration },
        } };
        auto const found { std::ranges::find( steps, std::string_view { Step.op }, &std::pair<std::string_view, step>::first ) };
        if( found == steps.end() ) { fail( "unknown assembly step \"" + Step.op + "\"" ); }
        ( this->*( found->second ) )( Step.words );
    }

    cantilever_catalog const &m_catalog;
    cantilever_scheme const &m_scheme;
    cantilever_input const &m_input;
    cantilever_registration const *m_registration;
    cantilever_result &m_result;
    std::string m_label;
    std::map<std::string, vec2, std::less<>> m_points;
    std::string m_hung_role;            // set of arms put by "setarms" (on a rope)
    bool m_hung_flip { false };
    std::map<std::string, line, std::less<>> m_lines;

public:
    // direction of a member, if it exists (for results which agree with the old solver)
    bool line_direction( std::string const &Name, vec2 &Direction ) const {
        auto const lookup { m_lines.find( Name ) };
        if( lookup == m_lines.end() ) { return false; }
        Direction = lookup->second.direction;
        return true;
    }
    bool role_given( std::string const &Role ) const { return has_role( Role ); }
    // We sign on a cantilever (card 13-2100, user 2026-11-30): a board vertical between two members, on a flat bar 20 x 2 mm
    // from the eye of the lower clamp to the eye of the upper one (Jan, 2026-12-06: the board has no mountings at its back and it floated in the air); the position comes from the distance
    // of the members. Under the strut: the clamp Foot on the registration tube and the clamp Top on the strut; Above - over it: the clamp Top on the strut,
    // at the top another one on the tube of the stay, and on a rod (6007) the flat bar bent into a hook. Facing: +1 - the face in +X of the cantilever, -1 - in -X.
    // Parts: "sign" (the model Model from outside the catalogue of the parts, relative to the folder of the models), "sign_clamp", "sign_cord_clamp", "sign_bar" (without
    // a model: zero at the lower end, X - width, -Y - face, scale: radius of the axis of the hook or 0, rise of the rod per metre of X, length)
    // second board on the same flat bar, facing the other way (user 2026-12-17: signs on both sides of the cantilever)
    struct sign_plate {
        double romb { 0.762 };
        double height { 0.762 };
        double back { 0.0 };
        std::string model;
    };
    struct sign_input {
        double facing { 1.0 };
        bool above { false };
        double romb { 0.762 };          // height of the diamond and of the whole board (with the plate over the diamond), the back of the board behind the zero of the model
        double height { 0.762 };
        double back { 0.0 };
        std::string model;
        std::string foot;
        std::string top;
        std::string role { "sign" };    // role of the board ("sign2" - the sign on the other side, separate)
        std::optional<sign_plate> twin;
    };
    bool place_sign( sign_input const &Sign, std::string &Reason ) {
        // the whole board with a margin for the eyes of the clamps; without the margin; with the plate over the diamond beside the upper member (4 cm from the axis of the tubes);
        // with a second board the distance by the higher of them, without the plate beside the member (the flat bar on the axis of the tubes)
        auto const height { Sign.twin.has_value() ? std::max( Sign.height, Sign.twin->height ) : Sign.height };
        if( place_sign_at( Sign, height + 2.0 * kSignMargin, kSignMargin, 0.0, Reason ) ) { return true; }
        if( place_sign_at( Sign, height, 0.0, 0.0, Reason ) ) { return true; }
        return false == Sign.twin.has_value() && Sign.romb < Sign.height && place_sign_at( Sign, Sign.romb, 0.0, 0.039, Reason );
    }

private:
    static constexpr double kSignMargin { 0.03 };       // m from the eye of the clamp to the corner of the board
    static constexpr double kSignBarEnd { 0.015 };      // m of the flat bar beyond the axis of the eye
    static constexpr double kSignBarHalf { 0.001 };     // m, half of the thickness of the flat bar
    static constexpr double kSignRod { 0.0069 };        // m, radius of the rod of the stay 6007 (from the model)

    // clamps at the distance Gap (eye - eye), the lower corner of the board Low over the lower eye, the flat bar Aside from the axis of the tubes towards the face
    bool place_sign_at( sign_input const &Sign, double const Gap, double const Low, double const Aside, std::string &Reason ) {
        std::string const lowerrole { Sign.above ? "strut" : "steady" };
        std::string const upperrole { Sign.above ? "stay" : "strut" };
        auto const lowerline { m_lines.find( lowerrole ) };
        auto const upperline { m_lines.find( upperrole ) };
        auto const *lowertube { m_result.find( lowerrole ) };
        auto const *uppertube { m_result.find( upperrole ) };
        auto const *footpart { m_catalog.part( Sign.above ? Sign.top : Sign.foot ) };
        auto const *toppart { m_catalog.part( Sign.top ) };
        if( lowerline == m_lines.end() || upperline == m_lines.end() || lowertube == nullptr || uppertube == nullptr ) {
            Reason = Sign.above ? "it needs a strut and a stay" : "it needs a strut and a steady arm";
            return false;
        }
        if( footpart == nullptr || toppart == nullptr ) { Reason = "parts " + Sign.foot + " / " + Sign.top + " missing from the catalogue"; return false; }
        auto const *upperpart { m_catalog.part( uppertube->part ) };
        auto const hook { Sign.above && ( upperpart == nullptr || upperpart->radius < 0.025 ) };     // a rod, not a tube of 60 mm
        auto const &S { upperline->second };
        auto const &T { lowerline->second };
        auto const eye { hook ? 0.0 : toppart->eye };
        // the clamps meet where the line of the upper tube, taken down by the eye of its clamp, crosses that of the lower one, taken up by its own eye
        // and by the gap: at s along the upper tube and at t along the lower one
        auto const R { T.origin + T.normal * footpart->eye + vec2 { 0.0, Gap } - S.origin + S.normal * eye };
        auto const determinant { T.direction.y * S.direction.z - S.direction.y * T.direction.z };
        if( std::abs( determinant ) < 1e-6 ) { Reason = "the " + lowerrole + " and the " + upperrole + " are parallel"; return false; }
        auto const s { ( T.direction.y * R.z - R.y * T.direction.z ) / determinant };
        auto const t { ( S.direction.y * R.z - S.direction.z * R.y ) / determinant };
        auto const top { S.at( s ) };
        auto const foot { T.at( t ) };
        if( false == on_tube( *lowertube, T, foot ) ) { Reason = "the gap between the " + lowerrole + " and the " + upperrole + " never fits the plate on the " + lowerrole; return false; }
        if( false == on_tube( *uppertube, S, top ) ) { Reason = "the clamp would be off the " + upperrole; return false; }
        put( place( "sign_cord_clamp", footpart->name, foot, T.normal, rest_axis( Sign.above ? "-z" : "+z" ) ) );
        if( false == hook ) { put( place( "sign_clamp", toppart->name, top, S.normal * -1.0, rest_axis( "-z" ) ) ); }
        auto const low { foot + T.normal * footpart->eye };
        // hook: the flat bar passes beside the rod, on the side of the face; with a second board so far that it clears the rod
        auto aside { hook ? std::max( Aside, kSignRod + kSignBarHalf ) : Aside };
        if( hook && Sign.twin.has_value() ) { aside = std::max( aside, kSignRod + 2.0 * kSignBarHalf + Sign.twin->back ); }
        std::array<double, 9> const turned { 0.0, -Sign.facing, 0.0, Sign.facing, 0.0, 0.0, 0.0, 0.0, 1.0 };
        cantilever_placement bar;
        bar.role = "sign_bar";
        bar.part = "sign_bar";
        bar.position[ 0 ] = Sign.facing * aside;
        bar.position[ 1 ] = low.y;
        bar.position[ 2 ] = low.z - kSignBarEnd;
        std::ranges::copy( turned, std::begin( bar.rotation ) );
        bar.scale[ 0 ] = hook ? aside : 0.0;
        bar.scale[ 1 ] = hook && std::abs( S.direction.y ) > 1e-6 ? Sign.facing * S.direction.z / S.direction.y : 0.0;
        bar.scale[ 2 ] = Gap + kSignBarEnd + ( hook ? 0.0 : kSignBarEnd );
        m_result.parts.push_back( bar );
        cantilever_placement plate;
        plate.role = Sign.role;
        plate.part = "sign";
        plate.model = Sign.model;
        plate.position[ 0 ] = Sign.facing * ( aside + kSignBarHalf + Sign.back );
        plate.position[ 1 ] = low.y;
        plate.position[ 2 ] = low.z + Low;
        std::ranges::copy( turned, std::begin( plate.rotation ) );
        m_result.parts.push_back( plate );
        if( Sign.twin.has_value() ) {
            // back to the other side of the flat bar
            std::array<double, 9> const back { 0.0, Sign.facing, 0.0, -Sign.facing, 0.0, 0.0, 0.0, 0.0, 1.0 };
            cantilever_placement other { plate };
            other.role = "sign2";
            other.model = Sign.twin->model;
            other.position[ 0 ] = Sign.facing * ( aside - kSignBarHalf - Sign.twin->back );
            std::ranges::copy( back, std::begin( other.rotation ) );
            m_result.parts.push_back( other );
        }
        return true;
    }
    // point of a member on the tube / rod itself (the position relative to the start of the part)
    bool on_tube( cantilever_placement const &Tube, line const &Line, vec2 const &Point ) const {
        auto const along { dot( Point - vec2 { Tube.position[ 1 ], Tube.position[ 2 ] }, Line.direction ) };
        auto const *tube { m_catalog.part( Tube.part ) };
        return tube != nullptr && along >= 0.0 && along <= tube->length;
    }

public:
    // steps added to a complete cantilever: when they can't be put together the cantilever stays without them (the parts and the warnings from before),
    // with a single warning Reason and the cause
    bool run_optional( std::vector<cantilever_step> const &Steps, std::string const &Reason ) {
        auto const parts { m_result.parts };
        auto const warnings { m_result.warnings };
        if( run( Steps ) ) { return true; }
        auto const cause { m_result.warnings.size() > warnings.size() ? m_result.warnings.back() : std::string() };
        m_result.parts = parts;
        m_result.warnings = warnings;
        m_result.warnings.push_back( "cantilever " + m_label + ": " + Reason + ( cause.empty() ? std::string() : " (" + cause + ")" ) );
        return false;
    }
};

} // namespace

namespace {
// why the added brace 6506 doesn't fit; an empty text when it does.
// the blocks don't watch the ends of the members: both holes of the flat bar in the eyes of the clamps, the clamp 4760 on the tube of the strut itself
// (with a strut nearly parallel to the registration tube the height is far beyond the tube)
std::string brace_misfit( cantilever_catalog const &Catalog, assembler const &Builder, cantilever_result const &Result ) {
    auto const *link { Result.find( "link" ) };
    auto const *top { Result.find( "link_clamp" ) };
    auto const *foot { Result.find( "link_cord_clamp" ) };
    auto const *strut { Result.find( "strut" ) };
    if( link == nullptr || top == nullptr || foot == nullptr || strut == nullptr ) { return "parts missing"; }
    auto const *linkpart { Catalog.part( link->part ) };
    auto const *toppart { Catalog.part( top->part ) };
    auto const *footpart { Catalog.part( foot->part ) };
    auto const *strutpart { Catalog.part( strut->part ) };
    if( linkpart == nullptr || toppart == nullptr || footpart == nullptr || strutpart == nullptr ) { return "parts missing"; }
    auto const gap = []( double const *A, double const *B ) { return std::hypot( A[ 1 ] - B[ 1 ], A[ 2 ] - B[ 2 ] ); };
    std::array<double, 3> const upper { link->position[ 0 ] + link->rotation[ 1 ] * linkpart->length, link->position[ 1 ] + link->rotation[ 4 ] * linkpart->length,
        link->position[ 2 ] + link->rotation[ 7 ] * linkpart->length };
    vec2 along;
    Builder.line_direction( "strut", along );
    auto const at { ( top->position[ 1 ] - strut->position[ 1 ] ) * along.y + ( top->position[ 2 ] - strut->position[ 2 ] ) * along.z };
    if( std::abs( gap( link->position.data(), foot->position.data() ) - footpart->eye ) > 0.005 ) { return "its lower hole isn't at the clamp on the steady arm"; }
    if( std::abs( gap( upper.data(), top->position.data() ) - toppart->eye ) > 0.005 ) { return "its upper hole isn't at the clamp on the strut"; }
    if( at < 0.0 || at > strutpart->length ) { return "the clamp would be off the strut"; }
    return {};
}

// brace 6506 of 102x as an option of other tubular cantilevers (Jan, 2026-11-01): the roles link, link_clamp, link_cord_clamp
// are added by the entry (replacements), the steps are given by the assembly "brace"; the assemblies which put it by themselves (102x) don't get it
void add_brace( cantilever_catalog const &Catalog, std::string const &Label, assembler &Builder, cantilever_result &Result ) {
    if( vec2 direction; false == Builder.line_direction( "strut", direction ) || false == Builder.line_direction( "steady", direction ) ) {
        Result.warnings.push_back( "cantilever " + Label + ": the brace 6506 needs a strut and a steady arm, this cantilever has none; left out" );
        return;
    }
    auto const *brace { Catalog.assembly( "brace" ) };
    if( brace == nullptr ) {
        Result.warnings.push_back( "cantilever " + Label + ": the brace 6506 needs the assembly \"brace\" in traction_cantilevers.txt; left out" );
        return;
    }
    auto const parts { Result.parts };
    auto const warnings { Result.warnings };
    if( false == Builder.run_optional( brace->steps, "the brace 6506 doesn't fit, left out" ) ) { return; }
    auto const reason { brace_misfit( Catalog, Builder, Result ) };
    if( reason.empty() ) { return; }
    Result.parts = parts;
    Result.warnings = warnings;
    Result.warnings.push_back( "cantilever " + Label + ": the brace 6506 doesn't fit, left out (" + reason + ")" );
}

// We signs (entries "sign" and "sign2" of a suspension): "#sign" = 1 / -1 - the side of the face of the first one, "#sign2" - the second one, facing the other
// way; both in the same place (under the strut or above it) - on a single flat bar, back to back, otherwise each one separately.
// The clamps from the replacements or 4210-02 / 4760-01
void add_sign( cantilever_input const &Input, std::string_view const Label, assembler &Builder, cantilever_result &Result ) {
    auto const given = [ &Input ]( std::string const &Role, std::string const &Default ) {
        auto const lookup { Input.overrides.find( Role ) };
        return lookup != Input.overrides.end() ? lookup->second : Default;
    };
    auto const plate_of = [ &given ]( std::string const &Key ) {
        assembler::sign_plate plate;
        plate.height = std::stod( given( Key + "_height", "0.762" ) );
        plate.romb = std::stod( given( Key + "_romb", std::to_string( plate.height ) ) );
        plate.back = std::stod( given( Key + "_bulge", "0" ) );
        plate.model = given( Key + "_model", "" );
        return plate;
    };
    auto const first { Input.overrides.contains( "#sign" ) };
    auto const second { Input.overrides.contains( "#sign2" ) };
    auto const facing { given( "#sign", "1" ) == "-1" ? -1.0 : 1.0 };
    auto const facing2 { given( "#sign2", "-1" ) == "-1" ? -1.0 : 1.0 };
    auto const above { given( "#sign_above", "0" ) == "1" };
    auto const above2 { given( "#sign2_above", "0" ) == "1" };
    auto const place = [ & ]( std::string const &Key, double const Facing, bool const Above, bool const Twin ) {
        auto const own { plate_of( Key ) };
        assembler::sign_input sign;
        sign.facing = Facing;
        sign.above = Above;
        sign.height = own.height;
        sign.romb = own.romb;
        sign.back = own.back;
        sign.model = own.model;
        sign.role = Key.substr( 1 );
        sign.foot = given( "sign_cord_clamp", "4210-02" );
        sign.top = given( "sign_clamp", "4760-01" );
        if( Twin ) { sign.twin = plate_of( "#sign2" ); }
        std::string reason;
        auto const parts { Result.parts };
        if( false == Builder.place_sign( sign, reason ) ) {
            Result.parts = parts;
            Result.warnings.push_back( "cantilever " + std::string( Label ) + ": the indicator doesn't fit, left out (" + reason + ")" );
        }
    };
    if( first && second && above == above2 ) {
        place( "#sign", facing, above, true );
        return;
    }
    if( first ) { place( "#sign", facing, above, false ); }
    if( second ) { place( "#sign2", facing2, above2, false ); }
}

bool solve_cantilever_once( cantilever_catalog const &Catalog, cantilever_scheme const &Scheme, cantilever_input const &Input, cantilever_result &Result ) {

    Result = {};
    auto const label { std::format( "{}-{}", Scheme.card, Scheme.execution ) };
    auto const *assembly { Catalog.assembly( Scheme.assembly ) };
    if( assembly == nullptr ) {
        Result.warnings.push_back( "cantilever " + label + ": unknown assembly \"" + Scheme.assembly + "\"" );
        return false;
    }
    auto const *registration { Scheme.registration.empty() ? nullptr : Catalog.registration( Scheme.registration ) };
    if( false == Scheme.registration.empty() && registration == nullptr ) {
        Result.warnings.push_back( "cantilever " + label + ": unknown registration \"" + Scheme.registration + "\"" );
        return false;
    }
    assembler builder { Catalog, Scheme, Input, registration, Result };
    if( false == builder.run( assembly->steps ) ) { return false; }
    if( builder.role_given( "link" ) && Result.find( "link" ) == nullptr ) { add_brace( Catalog, label, builder, Result ); }
    if( Input.overrides.contains( "#sign" ) || Input.overrides.contains( "#sign2" ) ) { add_sign( Input, label, builder, Result ); }

    // values with the names used by tilting cantilevers
    if( vec2 strut; builder.line_direction( "strut", strut ) ) { Result.strut_angle = std::atan2( strut.z, -strut.y ); }
    auto const value = [ & ]( char const *Name, double const Default ) {
        auto const lookup { Result.values.find( Name ) };
        return ( lookup != Result.values.end() ? lookup->second : Default );
    };
    Result.strut_overhang = value( "strut.overhang", 0.0 );
    Result.steady_overhang = value( "steady.overhang", 0.0 );
    Result.stay_hole = static_cast<int>( value( "stay_clamp.hole", -1.0 ) );
    Result.stay_gap = value( "stay_clamp.gap", 0.0 );
    Result.cord_length = value( "cord.span", 0.0 );
    return true;
}

// lifts of the registration tube to try; zero when the scheme has no adjustable holder of the arms
std::vector<double> tube_raises( cantilever_scheme const &Scheme ) {
    if( Scheme.tube_steps.empty() ) { return { 0.0 }; }
    auto raises { Scheme.tube_steps };
    // from the one nearest to the preferred one; the lower one at an equal distance
    std::ranges::stable_sort( raises, [ & ]( double const Left, double const Right ) {
        return std::abs( Left - Scheme.tube_prefer ) < std::abs( Right - Scheme.tube_prefer ) - 1e-9; } );
    return raises;
}

// choice from the consecutive tries: the fewest warnings, with an equal number the earlier one (nearer to the preferred lift)
template <typename Attempt>
bool solve_with_raises( cantilever_scheme const &Scheme, cantilever_result &Result, Attempt const &Solve ) {
    auto const raises { tube_raises( Scheme ) };
    // a bracket of the arms outside the tube doesn't decide on the height of the tube: a change of the height doesn't help and moves everything else
    auto const scored = []( cantilever_result const &Tried ) {
        std::size_t count { 0 };
        for( auto const &warning : Tried.warnings ) { if( warning.find( ": arm holder" ) == std::string::npos || warning.find( " tube" ) == std::string::npos || warning.find( " falls " ) == std::string::npos ) { ++count; } }
        return count; };
    auto found { false };
    for( auto const raise : raises ) {
        cantilever_result attempt;
        if( auto const solved { Solve( raise, attempt ) }; false == solved ) { if( false == found ) { Result = attempt; } continue; }
        attempt.values[ "tube.raise" ] = raise;
        if( false == found || scored( attempt ) < scored( Result ) ) { Result = attempt; found = true; }
        if( scored( Result ) == 0 ) { break; }
    }
    return found;
}
} // namespace

bool solve_cantilever( cantilever_catalog const &Catalog, cantilever_scheme const &Scheme, cantilever_input const &Input, cantilever_result &Result ) {

    if( Scheme.tube_steps.empty() ) { return solve_cantilever_once( Catalog, Scheme, Input, Result ); }
    auto const *registration { Catalog.registration( Scheme.registration ) };
    return solve_with_raises( Scheme, Result, [ &Catalog, &Scheme, &Input, registration ]( double const Raise, cantilever_result &Attempt ) {
        auto input { Input };
        if( registration != nullptr ) { input.points[ "registration" ] = { registration->clamp, registration->tube + Raise }; }
        // the attachments in the scheme agree with the preferred lift
        input.strut_mount.z += Raise - Scheme.tube_prefer;
        return solve_cantilever_once( Catalog, Scheme, input, Attempt ); } );
}

cantilever_scene_part cantilever_to_scene( cantilever_placement const &Placement, double const Heading ) {

    cantilever_scene_part part;
    // the axes of the cantilever (X along the track, Y to the support, Z up) and the local axes of the scenery: x = -X, y = Z, z = Y.
    // the simulator changes the axes of the vertices of a t3d model in the same way, so the rotation matrix R of a part becomes C R C^T
    auto const &r { Placement.rotation };
    std::array<std::array<double, 3>, 3> const rotation { {
        {  r[ 0 ], -r[ 2 ], -r[ 1 ] },
        { -r[ 6 ],  r[ 8 ],  r[ 7 ] },
        { -r[ 3 ],  r[ 5 ],  r[ 4 ] } } };
    // decomposition into the rotations Y, X, Z in the order in which the simulator puts them together: R = Ry Rx Rz
    auto const pitch { -std::asin( std::clamp( rotation[ 1 ][ 2 ], -1.0, 1.0 ) ) };
    double yaw;
    double roll;
    if( std::abs( std::cos( pitch ) ) > 1e-6 ) {
        yaw = std::atan2( rotation[ 0 ][ 2 ], rotation[ 2 ][ 2 ] );
        roll = std::atan2( rotation[ 1 ][ 0 ], rotation[ 1 ][ 1 ] );
    }
    else {
        // part set vertically: the rotations Y and Z merge, all of it goes to Y
        yaw = std::atan2( -rotation[ 2 ][ 0 ], rotation[ 0 ][ 0 ] );
        roll = 0.0;
    }
    auto const degrees { 180.0 / std::numbers::pi };
    part.angles[ 0 ] = pitch * degrees;
    part.angles[ 1 ] = ( yaw + Heading ) * degrees;
    part.angles[ 2 ] = roll * degrees;
    part.scale[ 0 ] = Placement.scale[ 0 ];
    part.scale[ 1 ] = Placement.scale[ 2 ];
    part.scale[ 2 ] = Placement.scale[ 1 ];
    // position: the change of the axes, then the rotation about Y by the direction to the support
    auto const x { -Placement.position[ 0 ] };
    auto const z { Placement.position[ 1 ] };
    auto const cosine { std::cos( Heading ) };
    auto const sine { std::sin( Heading ) };
    part.offset[ 0 ] = x * cosine + z * sine;
    part.offset[ 1 ] = Placement.position[ 2 ];
    part.offset[ 2 ] = -x * sine + z * cosine;
    return part;
}

namespace {
// a cantilever to be solved on its pole
bool solve_on_pole_once( pole_task const &Task, cantilever_point const &Messenger, std::map<std::string, std::string, std::less<>> const &Overrides,
    std::map<std::string, cantilever_point, std::less<>> const &Points, cantilever_result &Result );
}

bool cantilever_scheme::strut_follows() const {
    return steady_mounted || ( mount_strut > height && false == roles.contains( "arms" ) && false == roles.contains( "contact_clamp" ) && false == roles.contains( "contact_clamp_a" ) );
}

void spread_mounts( cantilever_pole const &Pole, cantilever_result const &First, cantilever_result const &Second,
    cantilever_umbrella &FirstSide, cantilever_umbrella &SecondSide ) {

    FirstSide.shared.clear();
    SecondSide.shared.clear();
    for( auto const *role : { "stay", "strut", "steady" } ) {
        auto const a { First.values.find( std::string( "mount." ) + role ) };
        auto const b { Second.values.find( std::string( "mount." ) + role ) };
        if( a == First.values.end() || b == Second.values.end() ) { continue; }
        auto shared { 0.5 * ( a->second + b->second ) };
        if( Pole.mount_max != 0.0 ) { shared = std::min( shared, std::max( Pole.mount_max, std::min( a->second, b->second ) ) ); }
        SecondSide.shared[ role ] = shared;
        FirstSide.shared[ role ] = shared;
    }
}

void umbrella_mounts( cantilever_catalog const &Catalog, cantilever_pole const &Pole, cantilever_result const &First, cantilever_result const &Second,
    cantilever_umbrella &FirstSide, cantilever_umbrella &SecondSide ) {

    FirstSide.shared.clear(); FirstSide.nuts.clear();
    SecondSide.shared.clear(); SecondSide.nuts.clear();
    std::map<std::string, std::string const *, std::less<>> const roles { { "stay", &Pole.stay }, { "strut", &Pole.strut }, { "steady", &Pole.steady } };
    auto const height = [ & ]( cantilever_result const &Result, std::string const &Role, double &Height ) {
        if( auto const *mount { Catalog.mount( *roles.at( Role ) ) }; mount == nullptr || mount->twin.empty() ) { return false; }
        auto const found { Result.values.find( "mount." + Role ) };
        if( found == Result.values.end() ) { return false; }
        Height = found->second;
        return true;
    };
    struct candidate { double gap; std::string first; std::string second; int nutside; };   // nutside: 0 - First, 1 - Second
    std::vector<candidate> candidates;
    auto const consider = [ & ]( std::string const &A, std::string const &B, int const Nutside ) {
        double a;
        double b;
        if( false == height( First, A, a ) || false == height( Second, B, b ) ) { return; }
        auto const gap { std::abs( a - b ) };
        if( gap > Catalog.rules().umbrella_spread + 1e-9 ) { return; }
        candidates.emplace_back( gap, A, B, Nutside );
    };
    for( auto const *role : { "stay", "strut", "steady" } ) { consider( role, role, 1 ); }
    consider( "strut", "stay", 1 );     // 4670: the screws on the side of the strut
    consider( "stay", "strut", 0 );
    std::ranges::stable_sort( candidates, []( candidate const &L, candidate const &R ) { return L.gap < R.gap; } );
    for( auto const &pair : candidates ) {
        if( FirstSide.shared.contains( pair.first ) || SecondSide.shared.contains( pair.second ) ) { continue; }
        double a;
        double b;
        height( First, pair.first, a );
        height( Second, pair.second, b );
        // the mean doesn't go over the highest position of a mounting on the mast (the stay cut to mount_max on one side)
        auto shared { 0.5 * ( a + b ) };
        if( Pole.mount_max != 0.0 ) { shared = std::min( shared, std::max( Pole.mount_max, std::min( a, b ) ) ); }
        SecondSide.shared[ pair.second ] = shared;
        FirstSide.shared[ pair.first ] = shared;
        if( pair.nutside == 0 ) { FirstSide.nuts.insert( pair.first ); }
        else { SecondSide.nuts.insert( pair.second ); }
    }
}

bool solve_cantilever_on_pole( pole_task const &Task, cantilever_point const &Messenger, std::map<std::string, std::string, std::less<>> const &Overrides,
    cantilever_result &Result ) {

    auto const *registration { Task.catalog.registration( Task.scheme.registration ) };
    return solve_with_raises( Task.scheme, Result, [ &Task, &Messenger, &Overrides, registration ]( double const Raise, cantilever_result &Attempt ) {
        // scheme without the adjustment, with the lower attachment of the strut lifted along with the registration tube
        auto scheme { Task.scheme };
        scheme.tube_steps.clear();
        scheme.tube_prefer = 0.0;
        scheme.mount_strut += Raise - Task.scheme.tube_prefer;
        std::map<std::string, cantilever_point, std::less<>> points;
        if( registration != nullptr && Raise != 0.0 ) { points[ "registration" ] = { registration->clamp, registration->tube + Raise }; }
        return solve_on_pole_once( { Task.catalog, scheme, Task.pole, Task.distance, Task.railhead, Task.umbrella }, Messenger, Overrides, points, Attempt ); } );
}

namespace {
// assembly of a cantilever on a mast: the mast with the mountings at the heights of the scheme and the cantilever between them
class pole_assembly {
public:
    pole_assembly( pole_task const &Task, cantilever_result &Result )
        : m_catalog( Task.catalog ), m_scheme( Task.scheme ), m_pole( Task.pole ), m_distance( Task.distance ), m_railhead( Task.railhead ), m_umbrella( Task.umbrella ), m_result( Result ),
          m_label( std::format( R"({}-{} on pole "{}")", Task.scheme.card, Task.scheme.execution, Task.pole.name ) ),
          m_steadyonly( !Task.scheme.roles.contains( "strut" ) && !Task.scheme.roles.contains( "stay" ) ),
          m_polex( Task.umbrella.spread ? Task.umbrella.console_x : 0.0 ),
          m_leanangle( ( Task.umbrella.spread || false == Task.umbrella.shared.empty() ? 0.0 : Task.umbrella.lean ) * std::numbers::pi / 180.0 ),
          m_leancos( std::cos( m_leanangle ) ), m_leansin( std::sin( m_leanangle ) ) {}

    bool run( cantilever_point const &Messenger, std::map<std::string, std::string, std::less<>> const &Overrides, std::map<std::string, cantilever_point, std::less<>> const &Points ) {
        if( m_umbrella.spread && false == find_consoles() ) { return false; }
        if( false == find_mounts() ) { return false; }
        // the mast of a portal is put by the portal
        if( m_umbrella.pole && false == m_pole.gantry ) { add_pole(); }
        m_raise = Messenger.z - m_scheme.height;
        place_stay_bolts();
        if( too_short() ) {
            add_notes();
            return fail( "the pole is too short: the stay mount would have to be " + to_text( m_scheme.mount_stay + m_raise - m_stay->attach_z() - m_railhead ) + " m above the rail head, the pole allows "
                + to_text( m_pole.mount_max ) + " m, which puts the stay at or below the strut; the cantilever isn't assembled" );
        }
        m_input.messenger = Messenger;
        m_input.overrides = Overrides;
        m_input.points = Points;
        m_stayeye = fix( "stay", *m_stay, m_staybolts );
        m_input.strut_mount = fix( "strut", *m_strut, strut_bolts() );
        if( m_steady != nullptr ) { fix_steady(); }
        check_lowest_mount();

        // the shackle of the stay hangs on the eye of the mounting and the insulator on the shackle: the attachment of the insulator lies a length of the shackle further along the stay,
        // whose direction depends on the assembly, so there are two passes
        m_shackle_length = shackle_length();
        m_input.stay_mount = { m_stayeye.y - m_shackle_length, m_stayeye.z };
        solve();
        follow_anchor();
        follow_strut_drop();
        if( m_solved && m_shackle_length > 0.0 ) { hang_on_shackle(); }
        add_notes();
        for( auto const &[ key, height ] : m_heights ) { m_result.values[ key == "pulloff_drop" ? std::string( "pulloff.drop" ) : "mount." + key ] = height; }
        if( false == m_solved ) { return false; }
        // registration tube without a strut and a stay (0167, 0169 - only the attachment at the height of the wire): without their mountings on the mast
        if( m_steadyonly ) {
            remove_mount( "strut_" );
            remove_mount( "stay_" );
            m_result.values.erase( "mount.stay" );
            m_result.values.erase( "mount.strut" );
        }
        if( m_leanangle != 0.0 ) { lean_pole(); }
        if( m_umbrella.turn != 0.0 ) { turn_pole(); }
        m_result.parts.insert( m_result.parts.end(), m_poleparts.begin(), m_poleparts.end() );
        return true;
    }

private:
    bool fail( std::string const &Reason ) {
        m_result.warnings.push_back( "cantilever " + m_label + ": " + Reason );
        return false;
    }
    void add_notes() {
        for( auto const &note : m_notes ) { m_result.warnings.push_back( "cantilever " + m_label + ": " + note ); }
    }
    cantilever_mount const *mount_part( std::string const &Name, char const *Use ) {
        if( Name.empty() ) { fail( std::string( "the pole has no " ) + Use + " mount" ); return nullptr; }
        auto const *mount { m_catalog.mount( Name ) };
        if( mount == nullptr ) { fail( std::string( Use ) + " mount \"" + Name + "\" isn't in the catalogue" ); }
        return mount;
    }
    // spread registration tubes (0167, without a strut and a stay) go on the beam 4690 (steady_console, card 33-0519), when the mast has it
    bool on_steady_console() const { return m_steadyonly && false == m_pole.steady_console.empty(); }
    // spread cantilevers: the mountings of the same card for the bracket of the mast (4610, 4620, 4630) - on the beam 4690 the ones -06, on
    // the bracket 4890 the ones -16 with the screws of that bracket, or -06 where the catalogue hasn't them
    std::string on_console( std::string const &Name ) const {
        if( false == m_umbrella.spread || Name.empty() ) { return Name; }
        auto const card { Name.substr( 0, Name.find( '-' ) ) };
        if( auto own { card + "-16" }; false == on_steady_console() && m_catalog.mount( own ) != nullptr ) { return own; }
        return card + "-06";
    }
    bool find_consoles() {
        for( auto const *role : { "stay", "strut", "steady" } ) {
            if( ( std::string( role ) != "steady" && m_steadyonly ) || ( std::string( role ) == "steady" && false == m_scheme.steady_mounted ) ) { continue; }
            // the registration tube alone (0167) on the beam 4690; the tube of a cantilever with three attachments on the same bracket 4890 as the rest
            auto const &name { on_steady_console() ? m_pole.steady_console : m_pole.console };
            auto const *found { name.empty() ? nullptr : m_catalog.mount( name ) };
            if( found == nullptr || false == found->console ) {
                return fail( name.empty() ? R"(the pole has no console for spread cantilevers ("console" / "steady_console" in its entry))" : "console \"" + name + "\" isn't in the catalogue as a console" );
            }
            m_consoles[ role ] = found;
        }
        return true;
    }
    bool find_mounts() {
        m_strut = mount_part( on_console( m_pole.strut ), "strut" );
        m_stay = mount_part( on_console( m_pole.stay ), "stay" );
        m_steady = m_scheme.steady_mounted ? mount_part( on_console( m_pole.steady ), "steady arm" ) : nullptr;
        return m_strut != nullptr && m_stay != nullptr && ( false == m_scheme.steady_mounted || m_steady != nullptr );
    }

    void add( std::string_view const Role, std::string_view const Part, std::string_view const Model, double const Y, double const Z, double const X = 0.0 ) {
        cantilever_placement placement;
        placement.role = Role;
        placement.part = Part;
        placement.model = Model;
        placement.position[ 0 ] = X;
        placement.position[ 1 ] = Y;
        placement.position[ 2 ] = Z;
        m_poleparts.push_back( placement );
    }
    void add_pole() {
        add( "pole", m_pole.name, m_pole.model, m_distance, m_railhead + m_pole.lift, m_polex );
        if( m_pole.turn != 0.0 ) {
            // model turned about the vertical (drop arm on a portal: the section with its wider side along the track)
            auto const angle { m_pole.turn * std::numbers::pi / 180.0 };
            auto const c { std::cos( angle ) };
            auto const s { std::sin( angle ) };
            std::array<double, 9> const turned { c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0 };
            std::ranges::copy(turned, m_poleparts.back().rotation.begin() );
        }
        // the foundation has the same zero as the mast (the axis of the mast at the height of the rail head)
        if( false == m_pole.foundation.empty() ) { add( "foundation", m_pole.name + "_foundation", m_pole.foundation, m_distance, m_railhead + m_pole.lift, m_polex ); }
    }
    // lean of the mast towards the track (-Y) about its base (Y = Distance, Z = RailHead)
    cantilever_point leaned( cantilever_point const &Point ) const {
        auto const dy { Point.y - m_distance };
        auto const dz { Point.z - m_railhead };
        return cantilever_point { m_distance + m_leancos * dy - m_leansin * dz, m_railhead + m_leansin * dy + m_leancos * dz };
    }
    // mounting with the axis of its screws at the height Bolts; returns the point of the attachment of the insulator
    cantilever_point fix( std::string const &Role, cantilever_mount const &Mount, double Bolts ) {
        // umbrella: a two-sided mounting at a common height, without a back; its half "twin" on the side with nuts
        auto const shared { m_umbrella.shared.find( Role ) };
        auto const twin { false == m_umbrella.spread && shared != m_umbrella.shared.end() && false == Mount.twin.empty() };
        if( twin || ( m_umbrella.spread && shared != m_umbrella.shared.end() ) ) { Bolts = m_railhead + shared->second; }
        auto const height { Bolts - m_railhead };
        m_heights[ Role ] = height;
        if( height > m_pole.top ) { m_notes.push_back( Role + " mount " + to_text( height - m_pole.top ) + " m above the top of the pole" ); }
        auto const depth { m_pole.depth( height ) };
        auto face { m_distance - 0.5 * depth };
        auto const found { m_consoles.find( Role ) };
        auto const *console { found != m_consoles.end() ? found->second : nullptr };
        if( console != nullptr ) {
            // bracket on the mast (one for a role, put by one side), the mounting on its point, nearer to the track by its thickness
            if( m_umbrella.console_parts ) { add_console( Role, *console, face, depth, Bolts ); }
            face += console->console_face;
        }
        add( Role + "_mount", ( twin && m_umbrella.nuts.contains( Role ) ) ? Mount.twin : Mount.name, "", face, Bolts );
        if( false == twin && console == nullptr && false == Mount.back.empty() ) { add( Role + "_back", Mount.back, "", face + depth, Bolts ); }
        if( false == Mount.hinge.empty() ) { add( Role + "_hinge", Mount.hinge, "", face + Mount.point[ 0 ], Bolts + Mount.point[ 1 ] ); }
        if( false == Mount.rod.empty() ) { add( Role + "_rod", Mount.rod, "", face + Mount.point[ 0 ], Bolts + Mount.point[ 1 ] ); }
        // leaning mast: the attachment goes with it (the parts of the mast are turned at the end)
        return leaned( cantilever_point { face + Mount.attach_y(), Bolts + Mount.attach_z() } );
    }
    void add_console( std::string const &Role, cantilever_mount const &Console, double const Face, double const Depth, double const Bolts ) {
        add( Role + "_console", Console.name, "", Face, Bolts, m_polex );
        if( false == Console.back.empty() ) { add( Role + "_console_back", Console.back, "", Face + Depth, Bolts, m_polex ); }
    }
    // the parts of a mounting with a role beginning with Prefix are removed
    void remove_mount( std::string const &Prefix ) {
        std::erase_if( m_poleparts, [ &Prefix ]( cantilever_placement const &Placement ) { return Placement.role.compare( 0, Prefix.size(), Prefix ) == 0; } );
    }

    // axis of the screws of the mounting of the strut
    double strut_bolts() const { return m_scheme.mount_strut + ( m_scheme.strut_follows() ? m_raise : 0.0 ) - m_strut->attach_z(); }
    // axis of the screws of the mounting of the stay, at most at mount_max of the mast
    void place_stay_bolts() {
        m_staybolts = m_scheme.mount_stay + m_raise - m_stay->attach_z();
        if( m_pole.mount_max != 0.0 && m_staybolts - m_railhead > m_pole.mount_max ) {
            m_notes.push_back( "the stay mount was lowered to the highest mount position of the pole (" + to_text( m_pole.mount_max ) + " m above the rail head)" );
            m_staybolts = m_railhead + m_pole.mount_max;
        }
    }
    // stay from above (the attachment of the stay over the one of the strut in the scheme) which after the cut to mount_max would be at the height
    // of the lower attachment or lower: the structure would be upside down (101x on the mast 1701 - Jan, 2026-10-15), so it isn't put together
    bool too_short() const {
        auto const strutbolts { strut_bolts() };
        auto const designgap { ( m_scheme.mount_stay + m_raise - m_stay->attach_z() ) - strutbolts };
        return designgap > 0.3 && m_staybolts - strutbolts < 0.5 * designgap;
    }
    void fix_steady() {
        auto steadyeye { m_scheme.mount_steady };
        if( m_scheme.pulloff ) {
            // pull-off: the attachment lowered under the contact wire by b(a), a - the distance of the attachment from the axis of the track. The solver doesn't know the axis of the track:
            // on a curve the wire is moved towards the mast (the pull-off is on the outside of the curve), so a = the face of the mast from the wire + 0.30
            // (ASSUMPTION, a typical stagger; the error of b up to about 1 cm)
            auto const face { m_distance - 0.5 * m_pole.depth( 0.0 - m_railhead ) };
            steadyeye = -m_catalog.rules().pulloff_drop_at( face + 0.30 );
            m_heights[ "pulloff_drop" ] = -steadyeye;   // to the result along with the heights of the mountings (Result is cleared during the assembly)
        }
        m_input.steady_mount = fix( "steady", *m_steady, steadyeye - m_steady->attach_z() );
        // double pull-off: the upper rope on a second mounting of the same kind, following the messenger wire
        if( m_scheme.upper_mounted ) { m_input.points[ "upper_mount" ] = fix( "upper", *m_steady, m_scheme.mount_upper + m_raise - m_steady->attach_z() ); }
    }
    // drop arm on a portal: the mountings can't go below its end
    void check_lowest_mount() {
        if( false == m_pole.has_mount_min ) { return; }
        for( auto const &[heightName, heightValue] : m_heights ) {
            if( heightValue < m_pole.mount_min - 1e-6 ) { m_notes.push_back( heightName + " mount " + to_text( m_pole.mount_min - heightValue ) + " m below the lowest mount position of the pole" ); }
        }
    }

    double shackle_length() const {
        auto const &overrides { m_input.overrides };
        std::string name;
        if( auto const forced { overrides.find( "stay_shackle" ) }; forced != overrides.end() ) { name = forced->second; }
        else if( auto const stock { m_scheme.roles.find( "stay_shackle" ) }; stock != m_scheme.roles.end() ) { name = stock->second; }
        auto const *shackle { name.empty() ? nullptr : m_catalog.part( name ) };
        return shackle != nullptr ? shackle->length : 0.0;
    }
    void solve() { m_solved = solve_cantilever( m_catalog, m_scheme, m_input, m_result ); }
    // attachment of the stay moved by the way of assembly (step anchor): the mounting on the mast follows it. The mast tapers upwards,
    // so a moved mounting stands at another distance from the track and the anchor moves again, a little less: a few passes until
    // the shift is gone (the warnings are kept from the last one)
    void follow_anchor() {
        auto const notesbefore { m_notes.size() };
        for( auto pass { 0 }; pass < 8; ++pass ) {
            auto const shifted { m_result.values.find( "stay_mount.shift" ) };
            if( false == m_solved || shifted == m_result.values.end() || std::abs( shifted->second ) <= 1e-4 ) { break; }
            auto const shift { shifted->second };
            m_notes.resize( notesbefore );
            remove_mount( "stay_" );
            m_staybolts += shift;
            if( m_pole.mount_max != 0.0 && m_staybolts - m_railhead > m_pole.mount_max + 1e-6 ) {
                m_notes.push_back( "the stay mount needs to be " + to_text( m_staybolts - m_railhead - m_pole.mount_max ) + " m above the highest mount position of the pole" );
            }
            m_stayeye = fix( "stay", *m_stay, m_staybolts );
            m_input.stay_mount = { m_stayeye.y - m_shackle_length, m_stayeye.z };
            solve();
        }
    }
    // attachment of the strut lowered by the way of assembly (step platform): the mounting on the mast follows it
    void follow_strut_drop() {
        if( auto const dropped { m_result.values.find( "strut.drop" ) }; m_solved && dropped != m_result.values.end() && std::abs( dropped->second ) > 1e-4 ) {
            auto const drop { dropped->second };
            remove_mount( "strut_" );
            m_input.strut_mount = fix( "strut", *m_strut, strut_bolts() - drop );
            solve();
        }
    }
    // second pass with the shackle in the direction of the stay
    void hang_on_shackle() {
        auto const *insulator { m_result.find( "stay_insulator" ) };
        if( insulator == nullptr ) { insulator = m_result.find( "stay" ); }   // stay without an insulator (platform ones): the rod right on the shackle
        if( insulator != nullptr ) {
            // the direction of the stay to the track is -Y of the part
            m_input.stay_mount = { m_stayeye.y - insulator->rotation[ 4 ] * m_shackle_length, m_stayeye.z - insulator->rotation[ 7 ] * m_shackle_length };
            solve();
        }
    }

    // mast with its mountings leaning about its base (the axis along the track)
    void lean_pole() {
        for( auto &placement : m_poleparts ) {
            auto const point { leaned( cantilever_point { placement.position[ 1 ], placement.position[ 2 ] } ) };
            placement.position[ 1 ] = point.y;
            placement.position[ 2 ] = point.z;
            std::array<double, 9> rotated;
            auto const &r { placement.rotation };
            for( int column = 0; column < 3; ++column ) {
                rotated[ 0 + column ] = r[ 0 + column ];
                rotated[ 3 + column ] = m_leancos * r[ 3 + column ] - m_leansin * r[ 6 + column ];
                rotated[ 6 + column ] = m_leansin * r[ 3 + column ] + m_leancos * r[ 6 + column ];
            }
            std::ranges::copy(rotated, placement.rotation.begin() );
        }
        m_result.values[ "pole.lean" ] = m_umbrella.lean;
    }
    // mast with its mountings turned about its axis (X = polex, Y = Distance); the cantilever stays in its plane (hinges)
    void turn_pole() {
        auto const angle { m_umbrella.turn * std::numbers::pi / 180.0 };
        auto const c { std::cos( angle ) };
        auto const s { std::sin( angle ) };
        for( auto &placement : m_poleparts ) {
            auto const dx { placement.position[ 0 ] - m_polex };
            auto const dy { placement.position[ 1 ] - m_distance };
            placement.position[ 0 ] = m_polex + c * dx - s * dy;
            placement.position[ 1 ] = m_distance + s * dx + c * dy;
            std::array<double, 9> rotated;
            auto const &r { placement.rotation };
            for( int column = 0; column < 3; ++column ) {
                rotated[ 0 + column ] = c * r[ 0 + column ] - s * r[ 3 + column ];
                rotated[ 3 + column ] = s * r[ 0 + column ] + c * r[ 3 + column ];
                rotated[ 6 + column ] = r[ 6 + column ];
            }
            std::ranges::copy(rotated, placement.rotation.begin() );
        }
        m_result.values[ "pole.turn" ] = m_umbrella.turn;
    }

    cantilever_catalog const &m_catalog;
    cantilever_scheme const &m_scheme;
    cantilever_pole const &m_pole;
    double const m_distance;
    double const m_railhead;
    cantilever_umbrella const &m_umbrella;
    cantilever_result &m_result;
    std::string const m_label;
    bool const m_steadyonly;                    // the registration tube alone, without a strut and a stay
    double const m_polex;                       // axis of the mast along the track: moved from the plane of the cantilever with spread cantilevers
    double const m_leanangle;
    double const m_leancos;
    double const m_leansin;
    std::map<std::string, cantilever_mount const *, std::less<>> m_consoles;
    cantilever_mount const *m_strut { nullptr };
    cantilever_mount const *m_stay { nullptr };
    cantilever_mount const *m_steady { nullptr };
    std::vector<cantilever_placement> m_poleparts;
    std::vector<std::string> m_notes;
    std::map<std::string, double, std::less<>> m_heights;
    double m_raise { 0.0 };                     // messenger wire over the system height of the scheme
    double m_staybolts { 0.0 };
    cantilever_point m_stayeye;
    double m_shackle_length { 0.0 };
    cantilever_input m_input;
    bool m_solved { false };
};

bool solve_on_pole_once( pole_task const &Task, cantilever_point const &Messenger, std::map<std::string, std::string, std::less<>> const &Overrides,
    std::map<std::string, cantilever_point, std::less<>> const &Points, cantilever_result &Result ) {

    Result = cantilever_result();
    pole_assembly assembly { Task, Result };
    return assembly.run( Messenger, Overrides, Points );
}
} // namespace

std::string const &gantry_mast::skin_for( std::string const &Wanted ) const {
    return skins.empty() || std::ranges::find( skins, Wanted ) != skins.end() ? Wanted : skins.front();
}

bool gantry_takes( gantry_mast const &Mast, gantry_beam const &Beam ) {
    if( Beam.semi ) { return true; }
    return Mast.beams.empty() ? false == Beam.named : Mast.fits_beam( Beam.name );
}

namespace {
// name of the model with the socket of the mast in place of the star
std::string socket_model( std::string Model, std::string_view const Socket ) {
    if( auto const star { Model.find( '*' ) }; star != std::string::npos ) { Model.replace( star, 1, Socket ); }
    return Model;
}
} // namespace

std::vector<gantry_piece> gantry_pieces( gantry_girder const &Girder, std::string_view const First, std::string_view const Second ) {
    auto const length { Girder.head + Girder.tail + Girder.cell * Girder.bays };
    auto const left { ( Girder.bays - 1 ) / 2 };
    auto const right { Girder.bays - 1 - left };
    std::vector<gantry_piece> pieces;
    pieces.emplace_back( socket_model( Girder.start, First ), 0.0, false );
    pieces.emplace_back( socket_model( Girder.finish, Second ), length, true );
    if( false == Girder.pin.empty() ) {
        pieces.emplace_back( socket_model( Girder.pin, First ), 0.0, false );
        pieces.emplace_back( socket_model( Girder.pin, Second ), length, true );
    }
    for( int i = 0; i < left; ++i ) { pieces.emplace_back( Girder.bay, Girder.head + Girder.cell * i, false ); }
    pieces.emplace_back( Girder.middle, Girder.head + Girder.cell * left, false );
    for( int i = 0; i < right; ++i ) { pieces.emplace_back( Girder.bay, length - Girder.tail - Girder.cell * i, true ); }
    if( false == Girder.brace.empty() ) {
        for( int i = 0; i <= Girder.bays; i += Girder.step ) { pieces.emplace_back( Girder.brace, Girder.head + Girder.cell * i, false ); }
    }
    return pieces;
}

bool gantry_mast::fits_beam( std::string_view const Beam ) const {
    if( beams.empty() ) { return true; }
    std::string_view rest { beams };
    while( false == rest.empty() ) {
        auto const comma { rest.find( ',' ) };
        if( auto const prefix { rest.substr( 0, comma ) }; false == prefix.empty() && Beam.starts_with( prefix ) ) { return true; }
        if( comma == std::string_view::npos ) { break; }
        rest.remove_prefix( comma + 1 );
    }
    return false;
}

} // namespace catenary
