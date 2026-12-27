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
    if( pulloff_drop.empty() ) { return 0.17; }    // środek tablicy Głowackiego, gdy danych brak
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
    // nazwa (litera albo _ na początku) to nie liczba - strumień i tak by jej nie wczytał, a jego założenie kosztuje (Jan 2026-12-05)
    if( false == Text.empty() && ( std::isalpha( static_cast<unsigned char>( Text[ 0 ] ) ) || Text[ 0 ] == '_' ) ) { return false; }
    std::istringstream stream { Text };
    stream.imbue( std::locale::classic() );
    stream >> Value;
    return false == stream.fail() && stream.eof();
}

std::string to_text( double const Value, int const Precision = 3 ) {
    return std::format( "{:.{}f}", Value, Precision );
}

// przedział Min..Max do komunikatu; granica nieskończona - przedział otwarty z tej strony
std::string range_text( double const Min, double const Max ) {
    if( false == std::isfinite( Min ) ) { return "at most " + to_text( Max, 2 ); }
    if( false == std::isfinite( Max ) ) { return "at least " + to_text( Min, 2 ); }
    return to_text( Min, 2 ) + "-" + to_text( Max, 2 );
}

// wektor w płaszczyźnie wysięgnika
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
// prostopadła skierowana w górę
vec2 upward_normal( vec2 const &Direction ) {
    vec2 const normal { Direction.z, -Direction.y };
    return ( normal.z >= 0.0 ? normal : normal * -1.0 );
}
// obrót w płaszczyźnie wysięgnika, wokół osi X
vec2 rotate( vec2 const &Vector, double const Angle ) {
    auto const cosine { std::cos( Angle ) };
    auto const sine { std::sin( Angle ) };
    return { Vector.y * cosine - Vector.z * sine, Vector.y * sine + Vector.z * cosine };
}
vec2 to_vec( cantilever_point const &Point ) { return { Point.y, Point.z }; }

// kierunki spoczynkowe części: tak część jest ułożona w swoim modelu
vec2 const toward_track { -1.0, 0.0 };
vec2 const toward_support { 1.0, 0.0 };
vec2 const downward { 0.0, -1.0 };
vec2 const upward { 0.0, 1.0 };

// część leżąca w płaszczyźnie wysięgnika: zero w podanym punkcie, obrócona wokół osi X (wzdłuż toru) tak,
// żeby kierunek spoczynkowy Rest z modelu pokrył się z kierunkiem Direction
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

// obrót części o 90 stopni wokół jej własnej osi podłużnej (lokalnej Y), po ustawieniu w płaszczyźnie wysięgnika
void roll_quarter( cantilever_placement &Placement ) {
    auto const cosine { Placement.rotation[ 4 ] };
    auto const sine { Placement.rotation[ 7 ] };
    // kolumny: X = -( dawne Z ), Y bez zmian, Z = dawne X
    std::array const rolled { 0.0, 0.0, 1.0,  sine, cosine, 0.0,  -cosine, sine, 0.0 };
    std::ranges::copy( rolled, std::begin( Placement.rotation ) );
}

// końce i początki wpisów, na których staje pominięcie zepsutego wpisu. Początków lpn, arrester i earthing_arm tu nie ma, bo są
// też słowami w innych wpisach (earthing_line, lpn, pole): pominięcie stanęłoby w środku zepsutego wpisu
std::set<std::string, std::less<>> const block_ends { "endpart", "endregistration", "endscheme", "endrules", "endpole", "endmount", "endassembly", "endlpn", "endlpn_mount", "enddisconnector_unit",
    "endmast", "endbeam", "endearthing_line", "endearthing_arm", "endarrester" };
std::set<std::string, std::less<>> const block_starts { "part", "registration", "scheme", "rules", "models", "pole", "mount", "assembly", "mast", "beam", "earthing_line", "lpn_mount", "disconnector_unit" };

// opis argumentów klocka sposobu składania; nullptr dla nieznanego
std::string const *step_signature( std::string const &Op );
// sprawdzenie zapisu argumentów klocka
bool valid_step( std::string const &Op, std::vector<std::string> const &Words, std::string &Reason );

} // namespace

namespace {

// co zgłosić o zepsutym wpisie, gdy brak wartości: nic, "bad or missing value" zawsze albo tylko bez wcześniejszego komunikatu o nim
enum class bad_value { never, always, unless_reported };

// czytanie pliku katalogu: słowa, miejsce w nich, czytany wpis i lista błędów
struct block_reader {
    std::vector<std::string> const &tokens;
    std::string const &source;
    std::vector<std::string> &errors;
    std::size_t const count { tokens.size() };
    std::size_t index { 0 };
    std::string entry;   // czytany wpis, do komunikatów

    void report( std::string const &Entry, std::string const &Reason ) const {
        errors.push_back( "Bad cantilever file \"" + source + "\"" + ( Entry.empty() ? "" : ", " + Entry ) + ": " + Reason );
    }
    // kolejna liczba wpisu; brak albo zły zapis psują wpis
    void number( double &Value, bool &Good ) {
        if( index >= count || false == to_number( tokens[ index ], Value ) ) { Good = false; return; }
        ++index;
    }
    // kolejne słowo wpisu; brak psuje wpis
    void text( std::string &Value, bool &Good ) {
        if( index < count ) { Value = tokens[ index++ ]; } else { Good = false; }
    }
    // nazwa wpisu za słowem Keyword; false (z komunikatem) na końcu pliku
    bool name( std::string const &Keyword, std::string &Name ) {
        if( index >= count ) { report( "", "\"" + Keyword + "\" without a name" ); return false; }
        Name = tokens[ index++ ];
        return true;
    }
    // pominięcie reszty zepsutego wpisu
    void skip() {
        while( index < count && !block_ends.contains( tokens[ index ] ) && !block_starts.contains( tokens[ index ] ) ) { ++index; }
        if( index < count && block_ends.contains( tokens[ index ] ) ) { ++index; }
    }
    // wpis zepsuty albo bez słowa Ending: komunikat i pominięcie jego reszty; true dla dobrego, zamkniętego wpisu
    bool accepted( bool const Good, bool const Closed, std::string const &Ending, bad_value const Bad ) {
        if( Good && Closed ) { return true; }
        if( Good ) { report( entry, "missing \"" + Ending + "\"" ); }
        else if( Bad == bad_value::always || ( Bad == bad_value::unless_reported && ( errors.empty() || errors.back().find( entry ) == std::string::npos ) ) ) { report( entry, "bad or missing value" ); }
        skip();
        return false;
    }
};

// słowo kluczowe w treści wpisu i to, co czyta jego wartości
template <typename Item>
struct item_key {
    std::string_view name;
    void ( *read )( block_reader &, Item &, bool & );
};

// treść wpisu do słowa Ending według tabeli słów; true, jeśli wpis nim zamknięto. Nieznane słowo psuje wpis i zostaje dla pominięcia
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

// pierwsza definicja zostaje, kolejna z komunikatem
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
    // składowa X punktu (wzdłuż toru): pointx <nazwa> <x>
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
    // description <słowa...> enddescription
    std::string text;
    while( Reader.index < Reader.count && Reader.tokens[ Reader.index ] != "enddescription" ) { text += ( text.empty() ? "" : " " ) + Reader.tokens[ Reader.index++ ]; }
    if( Reader.index < Reader.count ) { ++Reader.index; } else { Good = false; }
    Line.description = text;
}

void line_arms( block_reader &Reader, catenary::earthing_line &Line, bool &Good ) {
    // arms <wysięgnik> ... (do następnego słowa kluczowego - nazwy wpisów earthing_arm)
    static std::set<std::string, std::less<>> const keywords { "endearthing_line", "diameter", "feeder", "description", "arms", "insulator", "insulator_new",
        "mass", "tension", "gantry", "gantry_arm", "brackets", "jumper", "guide", "chain" };
    while( Reader.index < Reader.count && false == keywords.contains( Reader.tokens[ Reader.index ] ) ) { Line.arms.push_back( Reader.tokens[ Reader.index++ ] ); }
    if( Line.arms.empty() ) { Good = false; }
}

// insulator <część> wire <z>
void line_insulator( block_reader &Reader, std::string &Part, double &Wire, bool &Good ) {
    Reader.text( Part, Good );
    if( Reader.index < Reader.count && Reader.tokens[ Reader.index ] == "wire" ) { ++Reader.index; Reader.number( Wire, Good ); } else { Good = false; }
}

void line_gantry( block_reader &Reader, catenary::earthing_line &Line, bool &Good ) {
    // gantry <część> top <m> wire <x> <y> <z>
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
    // guide <część> x y z [x y z ...]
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
    // części do następnego słowa kluczowego: para nazwa - długość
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
    // earthing_line <nazwa> diameter <m> mass <kg/m> tension <daN> chain <rodzaj> <część> <m> ... endearthing_line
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
    // lpn <nazwa> model <ścieżka> through|strain [high] [arrester] wire <x> <y> <z> ... endlpn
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
    // lpn_mount <nazwa> model <ścieżka> width <m> [spread] endlpn_mount / lpn_mount <nazwa> model <ścieżka> gantry <x> <y> <z> endlpn_mount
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
    // profile <mocowanie> <szerokość słupa> - wysięgniki starej normy wg ceownika słupa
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
    // earthing_arm <nazwa> [body <wysięgnik>] back <tył> wire <x> <y> <z> plate <m> mount <mocowanie> <głębokość max> ... endearthing_arm
    // arrester <nazwa> ... endarrester - odgromnik rożkowy 7310, te same pola (wire = punkt wpięcia linki 9812-6)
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

// ścieżka modelu albo tekstury słupa: ukośniki w jedną stronę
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
} ) };

// półbramka: dźwigar w modelu słupa - w katalogu pojedynczy element bez modelu, pod nazwą słupa
void register_semi_beam( block_reader const &Reader, gantry_mast const &Mast, std::map<std::string, gantry_beam, std::less<>> &Beams ) {
    gantry_beam integrated;
    integrated.name = Mast.name;
    integrated.span = Mast.semi;
    integrated.drop = Mast.drop;
    integrated.single = true;
    integrated.semi = true;
    if( false == Beams.try_emplace( Mast.name, integrated ).second ) { Reader.report( Reader.entry, "is a semi-gantry with the name of a beam; its beam isn't registered" ); }
}

// słup bramki z mocowaniami wysięgnika to też słup dla wysięgników (pod tą samą nazwą): bez modelu - stawia go
// bramka; głębokość w stronę toru to wymiar wzdłuż dźwigara, mocowania najwyżej pod dźwigarem dolnego poziomu
void register_mast_pole( block_reader const &Reader, gantry_mast const &Mast, std::map<std::string, cantilever_pole, std::less<>> &Poles ) {
    cantilever_pole pole;
    pole.name = Mast.name;
    pole.gantry = true;
    pole.top = Mast.height;
    pole.length = Mast.height;
    // ściana słupa od strony toru tam, gdzie kończy się dźwigar (gantry_beam_ends: oś + offset) - zgłoszenie 2026-10-22:
    // z length (0,60) mocowania stały ~0,18 m przed ścianą słupa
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

// konstrukcje bramek: mast <nazwa> model … endmast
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
} ) };

// konstrukcje bramek: beam <nazwa> model … endbeam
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

// liczba argumentów z opisu klocka; "line" ma po punkcie początkowym jeden z trzech sposobów. false dla nieznanego klocka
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

// klocek sposobu składania z jego argumentami; false psuje wpis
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
    // pulloff_drop <liczba par> a b a b ...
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

// spójność: schemat ma wskazywać istniejące części i zestaw ramion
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
        else if( token == "lpn_mount" ) { more = parse_lpn_mount( reader, m_lpn_mounts ); }
        else if( token == "earthing_arm" || token == "arrester" ) { more = parse_earthing_arm( reader, token, m_arresters, m_earthing_arms ); }
        else if( token == "pole" ) { more = parse_pole( reader, m_poles ); }
        else if( token == "mount" ) { more = parse_mount( reader, m_mounts ); }
        else if( token == "mast" ) { more = parse_mast( reader, m_masts, m_beams, m_poles ); }
        else if( token == "beam" ) { more = parse_beam( reader, m_beams ); }
        else if( token == "assembly" ) { more = parse_assembly( reader, m_assemblies ); }
        else if( token == "models" ) { more = parse_models( reader, m_models ); }
        else if( token == "rules" ) { parse_rules( reader, rules ); }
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

double cantilever_pole::depth( double const Height ) const {
    // zbieżność liczona od góry słupa; nad górą wymiar górny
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
    // "beam none": sam słup półbramki bez dźwigara (użytkownik 2026-12-19: słupy przestrzenne stoją czasem same), pojedynczy element bez
    // modelu i długości; poza listą dźwigarów katalogu - nie do wyboru jako pojedynczy element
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

// ---- sposób składania: wyrażenia, odwołania do punktów, kierunki

// znane pola części dostępne w wyrażeniach jako <rola>.<pole>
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

// wyrażenie: składniki rozdzielone znakami + i -, bez spacji, np. "strut_insulator.length+rules.clamp_margin", "-steady.hook.y"
struct term { double sign { 1.0 }; std::string text; double number { 0.0 }; bool constant { false }; };

// koniec składnika zaczętego w Start: następny znak + albo -, który nie jest częścią zapisu wykładnika liczby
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

// wyrażenie rozłożone raz na składniki (Jan 2026-12-05: składanie wysięgników rozkładało te same napisy setki tysięcy razy - zmiana
// temperatury i wczytanie stały na tym); pusta lista - błędne wyrażenie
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

// rodzaje argumentów klocków: n nazwa nowego symbolu, p punkt (nazwa albo <człon>@<wyrażenie>), l człon, e wyrażenie,
// E wyrażenie albo "-", r rola (z ? na początku: opcjonalna), R rola albo "-", d kierunek, a oś spoczynkowa części, i liczba całkowita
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
        // line <nazwa> <początek> toward <punkt> | dir <dy> <dz> | along <człon>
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

// prosta w płaszczyźnie wysięgnika: oś członu albo kierunek pomocniczy, z nazwanymi położeniami wzdłuż niej
struct line {
    vec2 origin;
    vec2 direction;
    vec2 normal;                        // prostopadła skierowana w górę
    std::map<std::string, double, std::less<>> stations;
    vec2 at( double const Distance ) const { return origin + direction * Distance; }
};

// położenie ukośnika peronowego przy danym obniżeniu zaczepu, parze otworów i długości odciągu
struct platform_pose {
    bool ok { false };
    vec2 origin;
    vec2 direction;
    vec2 pivot;
};

// najlepsze znalezione położenie ukośnika peronowego
struct platform_choice {
    double score { 1e9 };
    platform_pose pose;
    double drop { 0.0 };
    double station { 0.0 };
    int hole { -1 };
};

// ukośnik peronowy wsparty odciągiem: zaczepy, lina i wymiary części, te same dla wszystkich sprawdzanych położeń
struct platform_frame {
    vec2 mount;
    vec2 staymount;
    vec2 messenger;
    double lugradius;                   // oko ukośnika - ucho odciągu
    double lugangle;                    // kąt ucha nad osią rury, widziany z oka
    double pivotside;                   // oś blachy pod rurą
    double column;                      // długość kolumny od osi blachy do liny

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
        // dwa punkty przecięcia; ucho jest po stronie toru (mniejsze Y)
        auto const first { origin + axis * along + normal * across };
        auto const second { origin + axis * along - normal * across };
        auto const lugpoint { ( first.y < second.y ? first : second ) };
        auto const toward { unit( lugpoint - origin ) };
        auto const angle { std::atan2( toward.z, toward.y ) + lugangle };
        // rura idzie w stronę toru (Y maleje); ucho leży nad nią
        vec2 const direction { std::cos( angle ), std::sin( angle ) };
        if( direction.y > -0.05 || direction.z < 0.0 ) { return result; }
        auto const up { upward_normal( direction ) };
        result.ok = true;
        result.origin = origin;
        result.direction = direction;
        result.pivot = origin + direction * Station - up * pivotside;
        return result;
    }
    // f(drop) = odległość osi blachy od liny - długość kolumny
    double excess( double const Drop, double const Station, double const Stay ) const {
        auto const p { pose( Drop, Station, Stay ) };
        return p.ok ? length( p.pivot - messenger ) - column : 1e9;
    }
    // miejsce zerowe f(drop) między Low i High (połowienie); Flow - f(Low)
    double zero( double Low, double High, double Flow, double const Station, double const Stay ) const {
        for( int step = 0; step < 50; ++step ) {
            auto const middle { 0.5 * ( Low + High ) };
            auto const fmiddle { excess( middle, Station, Stay ) };
            if( ( fmiddle <= 0.0 ) == ( Flow <= 0.0 ) ) { Low = middle; Flow = fmiddle; } else { High = middle; }
        }
        return Low;
    }
    // położenie z kolumną sięgającą liny: zostaje, gdy lepsze od dotychczasowego
    void consider( double const Drop, double const Station, double const Stay, int const Hole, platform_choice &Best ) const {
        auto const p { pose( Drop, Station, Stay ) };
        auto const hanging { unit( messenger - p.pivot ) };
        auto const tilt { std::abs( std::atan2( hanging.y, -hanging.z ) ) };
        auto const score { std::abs( Drop ) + 0.2 * tilt };
        if( p.ok && hanging.z < 0.0 && score < Best.score ) { Best = { score, p, Drop, Station, Hole }; }
    }
    // szukane miejsca zerowe f(drop) w -1,0 .. 2,5 m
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

// środki par sąsiednich otworów hole_N ukośnika peronowego (pod U-śrubę), wzdłuż rury od oka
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

// stan składania jednego wysięgnika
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
        // obejma linki na wysięgu pomocniczym (6011, 6111) przesunięta wzdłuż niego (korekta z terenu, użytkownik 2026-11-18)
        if( auto const shift { Input.overrides.find( "#cord_shift" ) }; shift != Input.overrides.end() && m_points.contains( "registration" ) ) {
            m_points[ "registration" ].y += std::stod( shift->second );
        }
    }

    bool run( std::vector<cantilever_step> const &Steps ) {
        return run( Steps, 0, Steps.size() );
    }

private:
    // błąd przerywający składanie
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
    // powtarzanie do ustalenia się punktu; ostrzeżenia zostają tylko z ostatniego przebiegu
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

    // nazwa części przypisanej roli; pusta, gdy schemat jej nie ma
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
    // nazwany punkt modelu części (Y, Z)
    vec2 point_of( cantilever_part const &Part, std::string const &Name ) {
        auto const found { Part.points.find( Name ) };
        if( found == Part.points.end() ) { fail( "part \"" + Part.name + "\" has no point \"" + Name + "\"" ); }
        return vec2 { found->second.first, found->second.second };
    }
    // rola z nazwą części do komunikatów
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

    // reguła podana nazwą (rules.<reguła>)
    double rule_value( std::string const &Name ) {
        auto const &rules { m_catalog.rules };
        // odstęp uchwytu odciągu wymuszony we wpisie (korekta z terenu): najmniejszy, zalecany i największy naraz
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
    // nazwany punkt modelu części: <rola>.<punkt>.y albo .z; false, gdy rola go nie ma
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
    // współrzędna punktu: <punkt>.y albo <punkt>.z; false, gdy takiej nie ma
    bool point_value( std::string const &Text, double &Result ) const {
        auto const last { Text.rfind( '.' ) };
        auto const pointat { m_points.find( Text.substr( 0, last ) ) };
        if( pointat == m_points.end() ) { return false; }
        auto const axis { std::string_view { Text }.substr( last + 1 ) };
        if( axis == "y" ) { Result = pointat->second.y; return true; }
        if( axis == "z" ) { Result = pointat->second.z; return true; }
        return false;
    }
    // wartość jednego składnika wyrażenia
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
            // pierwszy składnik bez dodawania do zera, żeby wynik był co do bitu taki, jak przy zapisie wprost
            if( first ) { result = ( item.sign < 0.0 ? -part : part ); first = false; }
            else if( item.sign < 0.0 ) { result = result - part; }
            else { result = result + part; }
        }
        return result;
    }
    // granica przedziału: "-" zostawia ją otwartą (Open)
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
    // kierunek: <człon>, -<człon>, <człon>.up, <człon>.down (prostopadła w górę / w dół)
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
    // obrót części o 180 stopni wokół pionu
    static void turn_back( cantilever_placement &Placement ) {
        for( int column : { 0, 1 } ) { for( int row = 0; row < 3; ++row ) { Placement.rotation[ row * 3 + column ] = -Placement.rotation[ row * 3 + column ]; } }
    }
    // obrót wokół osi X przez punkt przewodu: położenie i osie części (Pc, Ps - cosinus i sinus kąta)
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
    // zestaw ramion stawiany zerem w punkcie przewodu "wire"; Flip: zestaw od słupa (obrót o 180 stopni wokół pionu).
    // Zestaw ze składnikami (member) stawia składniki zamiast siebie
    // Tilt [stopnie]: cały zestaw pochylony wokół osi przewodu (wzdłuż toru), dodatnio - koniec z zawieszeniem w górę
    // (korekta z terenu, użytkownik 2026-11-18: łapki na linie w 127x i podobnych pochylone w stronę mocowania)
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
            // zestaw z osobnych modeli: każdy składnik w swoim położeniu i obrocie wokół pionu, cały zestaw obracany jak zwykły.
            // rozstaw członów wzdłuż toru wymuszony we wpisie (korekta z terenu): połowa rozstawu zamiast X z danych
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
                // zaczep przewodu każdego ramienia zestawu (zero modelu ramienia) - dane dla edytora
                auto const *memberpart { m_catalog.part( member.part ) };
                if( memberpart != nullptr && memberpart->kind == "arms" ) {
                    m_result.values[ placement.role + ".wire.x" ] = placement.position[ 0 ];
                    m_result.values[ placement.role + ".wire.y" ] = placement.position[ 1 ];
                    m_result.values[ placement.role + ".wire.z" ] = placement.position[ 2 ];
                }
            }
        }
    }

    // linka na opaskę na ukośniku zamiast do uchwytu liny (korekta z terenu, użytkownik 2026-11-18): opaska na osi ukośnika
    // w podanej odległości od uchwytu głównego w stronę konstrukcji; To - ucho opaski. false, gdy wpis jej nie chce
    bool cord_band( vec2 &To ) {
        auto const band { m_input.overrides.find( "#cord_band" ) };
        auto const at { m_input.overrides.find( "#cord_band_at" ) };
        auto const strut { m_lines.find( "strut" ) };
        if( band == m_input.overrides.end() || at == m_input.overrides.end() || strut == m_lines.end() || false == strut->second.stations.contains( "head_clamp" ) ) { return false; }
        auto const *bandpart { m_catalog.part( band->second ) };
        if( bandpart == nullptr ) { m_result.warnings.push_back( "cantilever " + m_label + ": cord band \"" + band->second + "\" isn't in the catalogue" ); return false; }
        auto const station { strut->second.stations.at( "head_clamp" ) - std::stod( at->second ) };
        auto const axis { strut->second.at( station ) };
        // opaska z punktem "eye" w modelu (4500: ucho w +Z modelu) - jak 4500 na rurze w 100x, ucho w dół;
        // obejma z samym "eye" (odległość ucha od osi) - jak uchwyt główny
        auto const eyepoint { bandpart->points.find( "eye" ) };
        auto const witheye { eyepoint != bandpart->points.end() };
        put( place( "cord_band", bandpart->name, axis, direction( "strut.down" ), rest_axis( witheye ? "+z" : "-z" ) ) );
        To = axis - strut->second.normal * ( witheye ? eyepoint->second.second : bandpart->eye );
        return true;
    }

    // część ustawiona drugi raz (w kolejnym przebiegu "repeat") zastępuje poprzednie ustawienie
    void put( cantilever_placement const &Input ) {
        auto Placement { Input };
        // część z innym plikiem modelu (lina 9832-2 z modelu linki 4490-00)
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

    // część w dowolnym kierunku w przestrzeni: oś spoczynkowa Axis (+y -y +z -z) wzdłuż Direction (wektor jednostkowy X Y Z),
    // oś X części możliwie wzdłuż toru
    cantilever_placement place_3d( std::string_view Role, std::string_view Part, vec2 const &Origin, std::array<double, 3> const &Direction, std::string const &Axis ) const {
        cantilever_placement placement;
        placement.role = Role;
        placement.part = Part;
        placement.position[ 1 ] = Origin.y;
        placement.position[ 2 ] = Origin.z;
        auto const sign { Axis[ 0 ] == '-' ? -1.0 : 1.0 };
        std::array const main { Direction[ 0 ] * sign, Direction[ 1 ] * sign, Direction[ 2 ] * sign };
        // X części: oś toru bez składowej wzdłuż głównej osi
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
        // punkt na członie, odsunięty od jego osi wzdłuż prostopadłej skierowanej w górę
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
        // część wisząca w jednej linii z linką: zero w punkcie zawieszenia, prosta od punktu "end" do "hook" części
        // idzie wzdłuż kierunku od punktu zaczepu linki do punktu zawieszenia
        auto const &role { w[ 0 ] };
        auto const &hung { part( role ) };
        vec2 const hook { hung.hook[ 0 ], hung.hook[ 1 ] };
        vec2 const end { hung.end[ 0 ], hung.end[ 1 ] };
        if( length( hook - end ) < 1e-4 ) { fail( "part \"" + hung.name + R"(" has no "hook" and "end" points)" ); }
        auto const axis { unit( hook - end ) };
        auto const origin { point( w[ 1 ] ) };
        // linka poszła na opaskę na ukośniku (korekta z terenu): uchwyt liny bez linki wisi swobodnie, pionowo pod hakiem
        // (użytkownik 2026-11-18: ma wisieć tam, gdzie ciągnie go siła - ciężar liny)
        auto const loose { role == "messenger_clamp" && m_input.overrides.contains( "#cord_band" ) };
        auto const pull { loose ? vec2 { 0.0, 1.0 } : unit( origin - point( w[ 2 ] ) ) };
        auto const turn { std::atan2( pull.z, pull.y ) - std::atan2( axis.z, axis.y ) };
        m_points[ role + ".hook" ] = origin + rotate( hook, turn );
        m_points[ role + ".end" ] = origin + rotate( end, turn );
        make_line( role, origin, pull );
        put( place( role, hung.name, origin, pull, axis ) );
    }

    void step_hangat( std::vector<std::string> const &w ) {
        // uchwyt liny wiszący pionowo hakiem w punkcie Hook (drugi uchwyt liny na ukośniku, 102x); zero (oś liny) trafia
        // do punktu <rola>, haczyk i koniec do <rola>.hook, <rola>.end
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
        // uchwyt liny z zerem w punkcie Rope, zawieszony hakiem na uchu uchwytu stawianego na członie Line (ucho odsunięte o Side
        // wzdłuż prostopadłej): ucho tam, gdzie jego odległość od liny równa się odległości haka od zera uchwytu (wyżej z dwóch
        // rozwiązań); położenie ucha na członie trafia do stacji Station. Drugi uchwyt liny na ukośniku (102x)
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
        // człon z punktu, styczny do okręgu o promieniu Radius wokół punktu Center; okrąg leży pod członem.
        // położenie Station to punkt styczności (rzut środka okręgu na oś członu)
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
        // położenie na członie, w którym punkt odsunięty o Side wzdłuż prostopadłej wypada na wysokości punktu Target
        auto &found { line_named( w[ 0 ] ) };
        if( std::abs( found.direction.z ) < 1e-6 ) { fail( "line \"" + w[ 0 ] + "\" is level, nothing on it can be set to a height" ); }
        auto const side { number( w[ 3 ] ) };
        found.stations[ w[ 1 ] ] = ( point( w[ 2 ] ).z - found.origin.z - side * found.normal.z ) / found.direction.z;
    }

    void step_across( std::vector<std::string> const &w ) {
        // położenie na członie, w którym punkt odsunięty o Side wzdłuż prostopadłej wypada w poziomie (Y) punktu Target
        auto &found { line_named( w[ 0 ] ) };
        if( std::abs( found.direction.y ) < 1e-6 ) { fail( "line \"" + w[ 0 ] + "\" is vertical, nothing on it can be set across" ); }
        auto const side { number( w[ 3 ] ) };
        found.stations[ w[ 1 ] ] = ( point( w[ 2 ] ).y - found.origin.y - side * found.normal.y ) / found.direction.y;
    }

    void step_project( std::vector<std::string> const &w ) {
        // rzut punktu na człon, najdalej do End - Inset; wystawanie członu za tym położeniem trafia do <człon>.overhang,
        // a brakujący kawałek do <człon>.short
        auto &found { line_named( w[ 0 ] ) };
        auto const nominal { dot( point( w[ 2 ] ) - found.origin, found.direction ) };
        auto const end { number( w[ 3 ] ) };
        auto const inset { number( w[ 4 ] ) };
        auto const along { std::min( nominal, end - inset ) };
        found.stations[ w[ 1 ] ] = along;
        m_result.values[ w[ 0 ] + ".overhang" ] = end - along;
        m_result.values[ w[ 0 ] + ".short" ] = std::max( 0.0, nominal - ( end - inset ) );
        // gdy człon nie sięga położenia nominalnego, część staje przy jego końcu (z zapasem Inset); katalog nie podaje
        // sztywnej odległości, więc to nie jest uwaga do logu (Jan, 2026-10-13: obejma 4210)
        if( nominal < 0.0 ) { warn( described( w[ 0 ] ) + " starts beyond the " + w[ 1 ] ); }
    }

    void step_limit( std::vector<std::string> const &w ) {
        // za położeniem Station musi zostać co najmniej Margin członu, który kończy się w End
        auto const at { station( w[ 0 ], w[ 1 ] ) };
        auto const overhang { number( w[ 2 ] ) - at };
        auto const margin { number( w[ 3 ] ) };
        m_result.values[ w[ 0 ] + ".overhang" ] = overhang;
        if( overhang < margin ) { warn( described( w[ 0 ] ) + " is " + to_text( margin - overhang ) + " m too short for the " + w[ 1 ] ); }
    }

    void step_export( std::vector<std::string> const &w ) {
        // punkt do wyniku (values <punkt>.y, <punkt>.z) - dane dla edytora, np. zaczep drugiego przewodu na 4120 (117x/118x)
        auto const at { point( w[ 0 ] ) };
        m_result.values[ w[ 0 ] + ".y" ] = at.y;
        m_result.values[ w[ 0 ] + ".z" ] = at.z;
    }

    void step_atleast( std::vector<std::string> const &w ) {
        // położenie na członie nie bliżej początku niż Min (uchwyt liny ramion za izolatorem ukośnika, 105x/125x)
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
        // zaczep przesuwany w pionie tak, żeby łańcuch o długości Length + jeden z otworów części Holes sięgnął punktu
        // Target; wybierany otwór z najmniejszym przesunięciem (zaczep odciągu na słupie jest regulowany, "~1,20 m")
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
            // brak do 2 cm: odciąg w poziomie na ostatnim otworze (luz na sworzniu, na oko niewidoczne; 0738/0748 na granicy)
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
        // łańcuch o długości skokowej (Length + jeden z otworów części Holes) od punktu Anchor do punktu odsuniętego
        // o Side od osi członu, w położeniu Station dobieranym tak, żeby odstęp Reference - Station leżał
        // w przedziale Min..Max możliwie blisko Nominal ("-" zamiast Min albo Max - bez tej granicy)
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
        // otwór wymuszony we wpisie (korekta z terenu, użytkownik 2026-11-18: w który otwór 4400 wchodzi sworzeń); 0 - dobór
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
            // łańcuch za krótki, żeby w ogóle sięgnąć członu: położenie zalecane, części ustawione w linii mimo luki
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
        // ćwierć obrotu wokół własnej osi; z warunkiem: tylko gdy schemat ma podaną rolę
        if( w[ 1 ] != "-" && false == has_role( w[ 1 ] ) ) { return; }
        auto *target { placed( w[ 0 ] ) };
        if( target == nullptr ) { fail( R"("roll" of ")" + w[ 0 ] + "\", which isn't placed yet" ); }
        // linka rozciągnięta wzdłuż swojej osi Z (armropes): obrót wokół Y stawiał ją w poprzek, wzdłuż toru (1250, Jan 2026-12-26)
        if( target->scale[ 2 ] != target->scale[ 0 ] && target->scale[ 1 ] == target->scale[ 0 ] ) { return; }
        roll_quarter( *target );
    }

    void step_flip( std::vector<std::string> const &w ) {
        // pół obrotu wokół własnej osi podłużnej (lokalnej Y): lokalne X i Z na przeciwną stronę (6010: ucho odciągu u góry, obejma wysięgu u dołu)
        auto *target { placed( w[ 0 ] ) };
        if( target == nullptr ) { fail( R"("flip" of ")" + w[ 0 ] + "\", which isn't placed yet" ); }
        for( auto const index : { 0, 3, 6, 2, 5, 8 } ) { target->rotation[ index ] = -target->rotation[ index ]; }
    }

    void step_snap( std::vector<std::string> const &w ) {
        // położenie na członie przesunięte do najbliższego środka między sąsiednimi punktami <prefix>_1, _2, ... części roli
        // (punkty leżą wzdłuż -Y części, zero części na początku członu): uchwyt 6710 jak U-śruba przez dwa otwory 6010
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
        // ukośnik peronowy 6010 (rola strut) wsparty odciągiem bez izolatora: oko ukośnika na zaczepie StrutMount przesuwanym
        // w pionie, odciąg (stay + otwór stay_end) od zaczepu StayMount do stałego ucha "eye" ukośnika, kolumna od osi blachy
        // 6710 (plate) do liny Messenger odchyla się swobodnie (Jan). Dla każdej pary otworów pod U-śrubę (hole_N, rola
        // hanger_mount) i każdego otworu końcówki odciągu szukane jest takie obniżenie zaczepu ukośnika, przy którym kolumna
        // dokładnie sięga liny; wybierane jest najmniejsze obniżenie, przy równych - kolumna najbliżej pionu.
        auto const mount { point( w[ 0 ] ) };
        auto const staymount { point( w[ 1 ] ) };
        auto const messenger { point( w[ 2 ] ) };
        auto const &strutpart { part( "strut" ) };
        auto const &endpart { part( "stay_end" ) };
        auto const lug { point_of( strutpart, "eye" ) };                     // (Y, Z) w układzie rury: Y wzdłuż -rury
        auto const lugstation { -lug.y };
        auto const lugside { lug.z };                                        // ucho odciągu nad osią rury (modele 6010 od 2026-10-16)
        auto const pivotside { -point_of( part( "hanger_mount" ), "eye" ).z }; // oś blachy pod rurą
        auto const &plate { part( "plate" ) };
        auto const &hanger { part( "hanger" ) };
        auto const &clamp { part( "messenger_clamp" ) };
        auto const column { ( point_of( plate, "pivot" ).z - point_of( plate, "eye" ).z ) + part( "hanger_insulator" ).length - point_of( hanger, "eye" ).z + clamp.hook[ 1 ] };
        auto const pairs { hole_pairs( strutpart ) };
        if( pairs.empty() ) { fail( "part \"" + strutpart.name + R"(" has no pairs of "hole_N" points)" ); }
        auto const lugradius { std::sqrt( lugstation * lugstation + lugside * lugside ) };
        auto const lugangle { std::atan2( lugside, lugstation ) };          // kąt ucha nad osią rury, widziany z oka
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
        // obniżenie zaczepu nie jest ostrzeżeniem: rura peronowa jest z polimeru, mocowanie może zejść nawet metr nad ziemię (Jan)
    }

    // punkty, którymi pręt górny łączy się z uchem ukośnika teowego: "eye", otwory hole_N, a bez nich koniec pręta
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
    // kąt sprowadzony do przedziału -pi .. pi
    static double normalized( double Angle ) {
        auto const pi { std::numbers::pi };
        while( Angle > pi ) { Angle -= 2.0 * pi; }
        while( Angle < -pi ) { Angle += 2.0 * pi; }
        return Angle;
    }

    void step_tee( std::vector<std::string> const &w ) {
        // wysięgnik z teownika (stary katalog Kolprojekt, 01xx, 09xx): izolator 7110 (rola strut_insulator) na zaczepie
        // StrutMount i ukośnik teowy 6101 (rola strut) to jedna sztywna bryła obracająca się wokół zaczepu; pręt górny
        // (rola stay, długość do punktu "eye") z izolatorem 7120 (rola stay_insulator) od zaczepu StayMount leży poziomo i łączy
        // się z punktem "eye" ukośnika; lina nośna leży w siodle (rola messenger_clamp, punkt "rope") na poziomym ramieniu
        // ukośnika, w zakresie slide_horizontal_min..max. Pozycja bryły: kąt z warunku poziomego pręta przy danym położeniu
        // zaczepu górnego w poziomie, wysokość zaczepu dolnego z wysokości liny (wartość strut.drop), wysokość zaczepu górnego
        // z wysokości ucha ukośnika (stay_mount.shift). Człony: strut_insulator, tee (oś poziomego ramienia, obrót bryły),
        // stay (pręt), leg (linia slide_min..slide_max skośnego ramienia, położenie "end" na jej końcu).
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
        auto const legdir { unit( slidemax - slidemin ) };                 // skośne ramię w układzie części (w -Y i w górę)
        auto const insulator { part( "strut_insulator" ).length };
        auto const topinsulator { part( "stay_insulator" ).length };
        auto const base { legdir * insulator };                             // od zaczepu do zera ukośnika, bryła w spoczynku
        auto const body { base + eye };                                     // od zaczepu do ucha ukośnika
        // pręt poziomy łączy się z uchem ukośnika swoim punktem "eye" (przechylne, 4310) albo jednym z otworów hole_N
        // (nieprzechylne, 4320; otwór z najmniejszym obrotem bryły, bez preferencji - Jan 2026-10-18); punkt pręta leży
        // o -z pod jego osią. Obrót bryły wokół zaczepu dolnego tak, żeby ucho wypadło o długość pręta przed zaczepem górnym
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
        // lina w siodle: położenie siodła na ramieniu i wysokość zaczepu dolnego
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
        // wszystkie nazwane punkty ukośnika w układzie wysięgnika: strut.<punkt> (np. strut.hole_2 - uchwyt linki 4230)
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
        // teownik nieprzechylny z siodłem na pręcie górnym (0109 wyk. 1 i 5): pręt (rola stay) z izolatorem (stay_insulator)
        // poziomo od zaczepu StayMount, siodło (messenger_clamp, punkt "rope") na pręcie w zakresie slide_horizontal_min..max,
        // ukośnik (strut) z izolatorem (strut_insulator) jako sztywna bryła z zaczepu StrutMount, punkt ukośnika Point w punkcie
        // "eye" pręta. Wysokość pręta z liny (stay_mount.shift), obrót bryły z odległości w poziomie, wysokość zaczepu dolnego
        // z wysokości ucha pręta (strut.drop). Oś izolatora: slide_min..slide_max ukośnika albo prosta od zera do Point.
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
        // pręt: oś na wysokości liny minus siodło
        auto const barz { rope.z - ropez - flatmin.z };
        vec2 const stay { upper.y, barz };
        vec2 const barzero { upper.y - topinsulator, barz };
        auto const eye { barzero + bareye };
        // ukośnik: obrót bryły tak, żeby punkt Point wypadł w poziomie ucha pręta
        auto const base { axis * insulator };
        auto const body { base + joint };
        auto const reach { length( body ) };
        auto const dy { eye.y - mount.y };
        if( std::abs( dy ) > reach ) { fail( "the strut \"" + strutpart.name + "\" can't reach the eye of the top bar \"" + barpart.name + "\"" ); }
        auto const angle { std::acos( dy / reach ) };                       // kierunek bryły nad poziomem, w górę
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
        // nazwane punkty pręta w układzie wysięgnika: stay.<punkt> (np. stay.hole_1 - uchwyt linki 4230 na końcu pręta)
        for( auto const &[pointName, pointAt] : barpart.points ) {
            m_points[ "stay." + pointName ] = barzero + vec2 { pointAt.first, pointAt.second };
        }
        make_line( "strut_insulator", strutpin, rotate( axis, tilt ) );
        make_line( "tee", strutpin + rotate( base, tilt ), rotate( toward_track, tilt ) );
        make_line( "stay", stay, toward_track );
        // zakres przesuwu na ukośniku (węzeł 4360 na 6103): człon "leg" od slide_min do slide_max, położenie "end"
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
        // część rozciągnięta między dwoma punktami, skalowana wzdłuż swojej osi spoczynkowej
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

    // część rozciągnięta na długość Span wzdłuż osi spoczynkowej Rest (+y, -z ...), w poprzek pogrubiona
    static void stretch_part( cantilever_placement &Placement, cantilever_part const &Part, std::string const &Rest, double const Span ) {
        auto const axis { ( Rest[ 1 ] == 'y' ? 1 : 2 ) };
        if( Part.length > 1e-6 ) { Placement.scale[ axis ] = Span / Part.length; }
        for( int across = 0; across < 3; ++across ) { if( across != axis ) { Placement.scale[ across ] *= Part.girth; } }
    }

    void step_vee( std::vector<std::string> const &w ) {
        // dwie jednakowe części rozciągnięte od punktu From do dwóch punktów po obu stronach punktu To, rozsuniętych
        // wzdłuż toru (X) o +-Spread: linka w kształcie V. Druga część dostaje rolę <rola>_2
        auto role { w[ 0 ] };
        auto const optional { role[ 0 ] == '?' };
        if( optional ) { role.erase( 0, 1 ); }
        auto const from { point( w[ 1 ] ) };
        auto to { point( w[ 2 ] ) };
        // linka na opaskę na ukośniku (korekta z terenu): jedna linka do ucha opaski zamiast "V" do liny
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

    // zestaw ramion na linie (127x i podobne, użytkownik 2026-11-18): pochylony wokół osi przewodu tak, żeby ramiona celowały
    // w ucho liny na ukośniku (gdy ucho nie wypada na wysokości zawieszenia - mocowania przesunięte, ograniczenia na rurze)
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
    // postawione ramiona (rola zaczynająca się od arms) z punktem Point; Armsonly: tylko części rodzaju "arms"
    std::vector<cantilever_placement> placed_arms( std::string const &Point, bool const Armsonly ) const {
        std::vector<cantilever_placement> arms;
        for( auto const &placed : m_result.parts ) {
            if( placed.role.rfind( "arms", 0 ) != 0 ) { continue; }
            if( auto const *armpart { m_catalog.part( placed.part ) }; armpart == nullptr || ( Armsonly && armpart->kind != "arms" ) || !armpart->points.contains( Point ) ) { continue; }
            arms.push_back( placed );
        }
        return arms;
    }
    // punkt X Y Z układu postawionej części w układzie wysięgnika
    static void placed_point( cantilever_placement const &Placement, double const X, double const Y, double const Z, std::array<double, 3> &Out ) {
        for( int row = 0; row < 3; ++row ) {
            Out[ row ] = Placement.position[ row ] + Placement.rotation[ row * 3 + 0 ] * X + Placement.rotation[ row * 3 + 1 ] * Y + Placement.rotation[ row * 3 + 2 ] * Z;
        }
    }
    // linka Cord w przestrzeni od From do To. Turned: obrócona o 90 stopni wokół własnej osi. Za krótkiej nie stawia
    void put_cord( std::string const &Role, cantilever_part const &Cord, std::array<double, 3> const &From, std::array<double, 3> const &To, bool const Turned ) {
        std::array<double, 3> d { To[ 0 ] - From[ 0 ], To[ 1 ] - From[ 1 ], To[ 2 ] - From[ 2 ] };
        auto const span { std::sqrt( d[ 0 ] * d[ 0 ] + d[ 1 ] * d[ 1 ] + d[ 2 ] * d[ 2 ] ) };
        if( span < 1e-6 ) { return; }
        for( auto &value : d ) { value /= span; }
        // Z części wzdłuż linki, X części: oś toru bez składowej wzdłuż linki
        std::array<double, 3> x { 1.0 - d[ 0 ] * d[ 0 ], -d[ 0 ] * d[ 1 ], -d[ 0 ] * d[ 2 ] };
        auto const size { std::sqrt( x[ 0 ] * x[ 0 ] + x[ 1 ] * x[ 1 ] + x[ 2 ] * x[ 2 ] ) };
        for( auto &value : x ) { value /= size; }
        std::array<double, 3> const y { d[ 1 ] * x[ 2 ] - d[ 2 ] * x[ 1 ], d[ 2 ] * x[ 0 ] - d[ 0 ] * x[ 2 ], d[ 0 ] * x[ 1 ] - d[ 1 ] * x[ 0 ] };
        cantilever_placement placement;
        placement.role = Role;
        placement.part = Cord.name;
        for( int row = 0; row < 3; ++row ) {
            placement.position[ row ] = From[ row ];
            // obrót o 90 stopni wokół osi linki: X części = dawne Y, Y części = -dawne X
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
        // liny ramion (105x, 125x, 127x): od punktu From do ucha (holder) każdego postawionego ramienia (rola zaczynająca się od arms,
        // część z punktem holder) - przy parze dwie osobne liny. Linka obrócona o 90 stopni wokół własnej osi względem stretch
        // (płaska strona pionowo). Role: Rope, Rope.2, ...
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
        // linki ramion odciągowych do liny nośnej (106x, 1054): na każdym postawionym ramieniu (rola zaczynająca się od arms) z punktem
        // "cord_nom" obejma Clamp w tym punkcie (obrócona jak ramię, rura wzdłuż Y ramienia), z jej ucha linka Cord do punktu To
        // (lina nośna). Jedno ramię: linka w V do dwóch punktów rozsuniętych wzdłuż toru o +-Spread; kilka ramion: każde
        // pionowo do punktu To przesuniętego wzdłuż toru o +-Spread po stronie ramienia. Bez ramion z punktem cord_nom nic nie robi.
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
        // zestaw ramion bez wspornika na rurze (ramiona na linie, 105x, 125x): zestaw zerem w punkcie przewodu, Side jak w hangarms;
        // punkt zawieszenia (holder) zestawu trafia do punktu <rola>_holder. Bez roli zestawu nic nie robi
        auto setrole { w[ 0 ] };
        if( setrole[ 0 ] == '?' ) { setrole.erase( 0, 1 ); }
        if( false == has_role( setrole ) ) { return; }
        auto const &set { part( setrole ) };
        auto const flip { point( w[ 1 ] ).y < 0.0 };
        auto const found { set.points.find( "holder" ) };
        if( found == set.points.end() ) { fail( "part \"" + set.name + R"(" has no "holder" point)" ); }
        put_arm_set( setrole, set, flip );
        m_points[ setrole + "_holder" ] = m_points[ "wire" ] + vec2 { ( flip ? -1.0 : 1.0 ) * found->second.first, found->second.second };
        // zestaw na linie: "armropes" pochyla go potem w stronę ucha liny
        m_hung_role = setrole;
        m_hung_flip = flip;
    }

    // nazwany punkt modelu części; nullptr, gdy go nie ma
    static std::pair<double, double> const *find_point( cantilever_part const &Part, char const *Name ) {
        auto const found { Part.points.find( Name ) };
        return ( found != Part.points.end() ? &found->second : nullptr );
    }
    // głowica wspornika ramion z uchem w podanym punkcie
    void put_arm_head( std::string const &Role, cantilever_part const *Head, vec2 const &At, bool const Flip ) {
        if( Head == nullptr ) { return; }
        auto headplacement { place( Role, Head->name, At, toward_support, toward_support ) };
        if( Flip ) { turn_back( headplacement ); }
        put( headplacement );
    }
    // wspornik z otworami (4290): otwór najbliższy punktowi zawieszenia Drop pod zerem wspornika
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
    // zwis wspornika regulowany płynnie: uwaga, gdy wypada poza zakres
    void check_arm_slide( cantilever_part const &Bracket, double const Low, double const High, double const Drop ) {
        if( Drop < Low - 1e-3 || Drop > High + 1e-3 ) {
            warn( "arm holder \"" + Bracket.name + "\" would need " + to_text( Drop ) + " m between the tube and the arms, its range is " + to_text( Low ) + "-" + to_text( High ) + " m" );
        }
    }
    // wspornik ramion musi siedzieć na rurze
    void check_arm_tube( cantilever_part const &Bracket, std::string const &Tube, double const Along ) {
        if( auto const *tubepart { has_role( Tube ) ? &part( Tube ) : nullptr }; tubepart != nullptr && ( Along < 0.0 || Along > tubepart->length ) ) {
            warn( "arm holder \"" + Bracket.name + "\" falls " + to_text( Along < 0.0 ? -Along : Along - tubepart->length ) + " m off the " + Tube + " tube" );
        }
    }

    void step_hangarms( std::vector<std::string> const &w ) {
        // zestaw ramion odciągowych: gotowy model z zerem w osi przewodu jezdnego i punktem "holder" (zawieszenie na wsporniku);
        // wspornik na rurze członu Line: zero na spodzie rury, wprost nad punktem zawieszenia. Wspornik z punktami
        // slide_min/slide_max (4240) ma zwis regulowany płynnie i głowicę (rola Head, punkt "eye" w głowicy); wspornik z punktem
        // "eye" (4250, 4260) jest stały. Zestaw po stronie toru przeciwnej słupowi (punkt Side z Y < 0) jest obrócony o 180 stopni.
        // Bez roli zestawu w schemacie klocek nic nie robi.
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
        // punkt zawieszenia względem przewodu, przy którym stoi zestaw (dwie sieci: przewód sieci B przestawiony na "wire")
        vec2 const hang { m_points[ "wire" ].y + side * hold->first, m_points[ "wire" ].z + hold->second };
        // zero wspornika: przesunięte od punktu zawieszenia o ucho głowicy (w głowicy ucho w -Y, po obróceniu w +Y)
        auto offset { 0.0 };
        if( head != nullptr ) {
            auto const *eye { find_point( *head, "eye" ) };
            if( eye != nullptr ) { offset = -side * eye->first; }
        }
        auto const bracket_y { hang.y + offset };
        // punkt na spodzie rury nad tym miejscem
        if( std::abs( tube.direction.y ) < 1e-6 ) { fail( "line \"" + w[ 3 ] + "\" is vertical, the arm holder can't be placed" ); }
        auto const radius { has_role( w[ 3 ] ) ? part( w[ 3 ] ).radius : 0.019 };
        // wspornik siedzi na rurze i przechyla się razem z nią (pochylony wysięg 6115 w 0194, Jan 2026-10-18): oś Y wspornika wzdłuż
        // rury w stronę słupa, Z prostopadle w górę; wspornik ze stałym uchem (bez zwisu i otworów) stawiany tak, żeby ucho wypadło
        // w poziomie punktu zawieszenia. Przy rurze poziomej wszystko jak dawniej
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
        // ucho wspornika ze stałym uchem na pochylonej rurze: wysokość ucha liczona po przechyle
        if( fixedeye != nullptr ) { drop = zero.z + up.z * fixedeye->second - fixedeye->second - hang.z; }
        if( slide_min != nullptr && slide_max != nullptr ) {
            auto const low { -slide_min->second };
            auto const high { -slide_max->second };
            check_arm_slide( bracket, low, high, drop );
            m_result.values[ setrole + ".slide" ] = drop;
            put_arm_head( headrole, head, vec2 { bracket_y, hang.z }, flip );
        }
        else if( find_point( bracket, "hole_1" ) != nullptr ) {
            // wspornik z otworami (4290): głowica w otworze najbliższym punktowi zawieszenia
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
        // ramiona odciągowe: stałe położenie względem przewodów jezdnych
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

    // klocki sposobu składania po nazwie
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
    std::string m_hung_role;            // zestaw ramion postawiony przez "setarms" (na linie)
    bool m_hung_flip { false };
    std::map<std::string, line, std::less<>> m_lines;

public:
    // kierunek członu, gdy istnieje (do wyników zgodnych z dawnym solverem)
    bool line_direction( std::string const &Name, vec2 &Direction ) const {
        auto const lookup { m_lines.find( Name ) };
        if( lookup == m_lines.end() ) { return false; }
        Direction = lookup->second.direction;
        return true;
    }
    bool role_given( std::string const &Role ) const { return has_role( Role ); }
    // wskaźnik We na wysięgniku (karta 13-2100, użytkownik 2026-11-30): tablica pionowo między dwoma członami, na płaskowniku 20 x 2 mm
    // od ucha dolnego uchwytu do ucha górnego (Jan 2026-12-06: tablica nie ma z tyłu mocowań i lewitowała); położenie wynika z odstępu
    // członów. Pod ukośnikiem: obejma Foot na wysięgu pomocniczym i uchwyt Top na ukośniku; Above - nad nim: uchwyt Top na ukośniku,
    // u góry drugi na rurze odciągu, a na pręcie (6007) płaskownik zagięty w hak. Facing: +1 - lico w +X wysięgnika, -1 - w -X.
    // Części: "sign" (model Model spoza katalogu części, względem katalogu modeli), "sign_clamp", "sign_cord_clamp", "sign_bar" (bez
    // modelu: zero w dolnym końcu, X - szerokość, -Y - lico, scale: promień osi haka albo 0, wznios pręta na metr X, długość)
    // druga tablica na tym samym płaskowniku, licem w drugą stronę (użytkownik 2026-12-17: wskaźniki po obu stronach wysięgnika)
    struct sign_plate {
        double romb { 0.762 };
        double height { 0.762 };
        double back { 0.0 };
        std::string model;
    };
    struct sign_input {
        double facing { 1.0 };
        bool above { false };
        double romb { 0.762 };          // wysokość rombu i całej tablicy (z tabliczką nad rombem), tył tablicy za zerem modelu
        double height { 0.762 };
        double back { 0.0 };
        std::string model;
        std::string foot;
        std::string top;
        std::string role { "sign" };    // rola tablicy ("sign2" - wskaźnik z drugiej strony, osobno)
        std::optional<sign_plate> twin;
    };
    bool place_sign( sign_input const &Sign, std::string &Reason ) {
        // cała tablica z zapasem na uszy uchwytów; bez zapasu; z tabliczką nad rombem obok górnego członu (4 cm od osi rur);
        // z drugą tablicą odstęp wg wyższej z nich, bez tabliczki obok członu (płaskownik w osi rur)
        auto const height { Sign.twin.has_value() ? std::max( Sign.height, Sign.twin->height ) : Sign.height };
        if( place_sign_at( Sign, height + 2.0 * kSignMargin, kSignMargin, 0.0, Reason ) ) { return true; }
        if( place_sign_at( Sign, height, 0.0, 0.0, Reason ) ) { return true; }
        return false == Sign.twin.has_value() && Sign.romb < Sign.height && place_sign_at( Sign, Sign.romb, 0.0, 0.039, Reason );
    }

private:
    static constexpr double kSignMargin { 0.03 };       // m od ucha uchwytu do rogu tablicy
    static constexpr double kSignBarEnd { 0.015 };      // m płaskownika za osią ucha
    static constexpr double kSignBarHalf { 0.001 };     // m, pół grubości płaskownika
    static constexpr double kSignRod { 0.0069 };        // m, promień pręta odciągu 6007 (z modelu)

    // uchwyty w odstępie Gap (ucho - ucho), dolny róg tablicy Low nad dolnym uchem, płaskownik Aside od osi rur w stronę lica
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
        auto const hook { Sign.above && ( upperpart == nullptr || upperpart->radius < 0.025 ) };     // pręt, nie rura 60 mm
        auto const &S { upperline->second };
        auto const &T { lowerline->second };
        auto const eye { hook ? 0.0 : toppart->eye };
        // the clamps meet where S.o - S.n*e2 + S.d*s equals T.o + T.n*e1 + (0, Gap) + T.d*t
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
        // hak: płaskownik przechodzi obok pręta, od strony lica; z drugą tablicą tak daleko, żeby ona minęła pręt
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
            // tyłem do drugiego boku płaskownika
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
    // punkt członu na samej rurze / pręcie (położenie względem początku części)
    bool on_tube( cantilever_placement const &Tube, line const &Line, vec2 const &Point ) const {
        auto const along { dot( Point - vec2 { Tube.position[ 1 ], Tube.position[ 2 ] }, Line.direction ) };
        auto const *tube { m_catalog.part( Tube.part ) };
        return tube != nullptr && along >= 0.0 && along <= tube->length;
    }

public:
    // kroki dokładane do gotowego wysięgnika: gdy się nie złożą, wysięgnik zostaje bez nich (części i uwagi sprzed),
    // z jedną uwagą Reason i przyczyną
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
// dlaczego dostawiony zastrzał 6506 nie pasuje; pusty tekst, gdy pasuje.
// klocki nie pilnują końców członów: oba otwory płaskownika w uszach uchwytów, uchwyt 4760 na samej rurze ukośnika
// (przy ukośniku prawie równoległym do wysięgu pomocniczego wysokość wypada daleko za rurą)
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

// zastrzał 6506 z 102x jako opcja innych wysięgników rurowych (Jan 2026-11-01): role link, link_clamp, link_cord_clamp
// dokłada wpis (nadpisania), kroki daje złożenie "brace"; złożenia, które stawiają go same (102x), go nie dostają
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

// wskaźniki We (wpisy "sign" i "sign2" podwieszenia): "#sign" = 1 / -1 - strona lica pierwszego, "#sign2" - drugi, licem w drugą
// stronę; oba w tym samym miejscu (pod ukośnikiem albo nad nim) - na jednym płaskowniku, tyłem do siebie, inaczej każdy osobno.
// Obejmy z podmian albo 4210-02 / 4760-01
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

    // wartości z nazwami używanymi przez wysięgniki przechylne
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

// podniesienia rury wysięgu do wypróbowania; zero, gdy schemat nie ma regulowanego uchwytu ramion
std::vector<double> tube_raises( cantilever_scheme const &Scheme ) {
    if( Scheme.tube_steps.empty() ) { return { 0.0 }; }
    auto raises { Scheme.tube_steps };
    // od najbliższego preferowanemu; przy równej odległości niższe
    std::ranges::stable_sort( raises, [ & ]( double const Left, double const Right ) {
        return std::abs( Left - Scheme.tube_prefer ) < std::abs( Right - Scheme.tube_prefer ) - 1e-9; } );
    return raises;
}

// wybór z kolejnych prób: najmniej ostrzeżeń, przy równej liczbie wcześniejsza (bliższa preferowanej) próba
template <typename Attempt>
bool solve_with_raises( cantilever_scheme const &Scheme, cantilever_result &Result, Attempt const &Solve ) {
    auto const raises { tube_raises( Scheme ) };
    // wypadnięcie wspornika ramion poza rurę nie steruje wysokością rury: zmiana wysokości go nie usuwa, a przesuwa resztę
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
        // zaczepy w schemacie odpowiadają podniesieniu preferowanemu
        input.strut_mount.z += Raise - Scheme.tube_prefer;
        return solve_cantilever_once( Catalog, Scheme, input, Attempt ); } );
}

cantilever_scene_part cantilever_to_scene( cantilever_placement const &Placement, double const Heading ) {

    cantilever_scene_part part;
    // układ wysięgnika (X wzdłuż toru, Y do konstrukcji, Z w górę) a lokalny układ scenerii: x = -X, y = Z, z = Y.
    // tak samo symulator przestawia osie wierzchołków modelu t3d, więc macierz obrotu części R przechodzi w C R C^T
    auto const &r { Placement.rotation };
    std::array<std::array<double, 3>, 3> const rotation { {
        {  r[ 0 ], -r[ 2 ], -r[ 1 ] },
        { -r[ 6 ],  r[ 8 ],  r[ 7 ] },
        { -r[ 3 ],  r[ 5 ],  r[ 4 ] } } };
    // rozkład na obroty Y, X, Z w kolejności, w jakiej składa je symulator: R = Ry Rx Rz
    auto const pitch { -std::asin( std::clamp( rotation[ 1 ][ 2 ], -1.0, 1.0 ) ) };
    double yaw;
    double roll;
    if( std::abs( std::cos( pitch ) ) > 1e-6 ) {
        yaw = std::atan2( rotation[ 0 ][ 2 ], rotation[ 2 ][ 2 ] );
        roll = std::atan2( rotation[ 1 ][ 0 ], rotation[ 1 ][ 1 ] );
    }
    else {
        // część ustawiona pionowo: obroty Y i Z się zlewają, cały idzie na Y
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
    // położenie: zamiana osi, potem obrót wokół Y o kierunek do konstrukcji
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
struct pole_task {
    cantilever_catalog const &catalog;
    cantilever_scheme const &scheme;
    cantilever_pole const &pole;
    double distance;
    double railhead;
    cantilever_umbrella const &umbrella;
};
bool solve_on_pole_once( pole_task const &Task, cantilever_point const &Messenger, std::map<std::string, std::string, std::less<>> const &Overrides,
    std::map<std::string, cantilever_point, std::less<>> const &Points, cantilever_result &Result );
}

bool cantilever_scheme::strut_follows() const {
    return steady_mounted || ( mount_strut > height && false == roles.contains( "arms" ) && false == roles.contains( "contact_clamp" ) && false == roles.contains( "contact_clamp_a" ) );
}

bool solve_cantilever_on_pole( cantilever_catalog const &Catalog, cantilever_scheme const &Scheme, cantilever_pole const &Pole,
    double const Distance, double const RailHead, cantilever_point const &Messenger, std::map<std::string, std::string, std::less<>> const &Overrides, cantilever_result &Result ) {
    return solve_cantilever_on_pole( Catalog, Scheme, Pole, Distance, RailHead, Messenger, Overrides, cantilever_umbrella(), Result );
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
        if( gap > Catalog.rules.umbrella_spread + 1e-9 ) { return; }
        candidates.emplace_back( gap, A, B, Nutside );
    };
    for( auto const *role : { "stay", "strut", "steady" } ) { consider( role, role, 1 ); }
    consider( "strut", "stay", 1 );     // 4670: śruby po stronie ukośnika
    consider( "stay", "strut", 0 );
    std::ranges::stable_sort( candidates, []( candidate const &L, candidate const &R ) { return L.gap < R.gap; } );
    for( auto const &pair : candidates ) {
        if( FirstSide.shared.contains( pair.first ) || SecondSide.shared.contains( pair.second ) ) { continue; }
        double a;
        double b;
        height( First, pair.first, a );
        height( Second, pair.second, b );
        // średnia nie wychodzi ponad najwyższe położenie mocowania na słupie (odciąg ścięty do mount_max po jednej stronie)
        auto shared { 0.5 * ( a + b ) };
        if( Pole.mount_max != 0.0 ) { shared = std::min( shared, std::max( Pole.mount_max, std::min( a, b ) ) ); }
        SecondSide.shared[ pair.second ] = shared;
        FirstSide.shared[ pair.first ] = shared;
        if( pair.nutside == 0 ) { FirstSide.nuts.insert( pair.first ); }
        else { SecondSide.nuts.insert( pair.second ); }
    }
}

bool solve_cantilever_on_pole( cantilever_catalog const &Catalog, cantilever_scheme const &Scheme, cantilever_pole const &Pole,
    double const Distance, double const RailHead, cantilever_point const &Messenger, std::map<std::string, std::string, std::less<>> const &Overrides,
    cantilever_umbrella const &Umbrella, cantilever_result &Result ) {

    auto const *registration { Catalog.registration( Scheme.registration ) };
    return solve_with_raises( Scheme, Result, [ &Catalog, &Scheme, &Pole, Distance, RailHead, &Messenger, &Overrides, &Umbrella, registration ]( double const Raise, cantilever_result &Attempt ) {
        // schemat bez regulacji, z dolnym zaczepem ukośnika podniesionym razem z rurą wysięgu
        auto scheme { Scheme };
        scheme.tube_steps.clear();
        scheme.tube_prefer = 0.0;
        scheme.mount_strut += Raise - Scheme.tube_prefer;
        std::map<std::string, cantilever_point, std::less<>> points;
        if( registration != nullptr && Raise != 0.0 ) { points[ "registration" ] = { registration->clamp, registration->tube + Raise }; }
        return solve_on_pole_once( { Catalog, scheme, Pole, Distance, RailHead, Umbrella }, Messenger, Overrides, points, Attempt ); } );
}

namespace {
// składanie wysięgnika na słupie: słup z mocowaniami na wysokościach ze schematu i wysięgnik między nimi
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
        // słup bramki stawia bramka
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

        // szekla odciągu wisi na uchu mocowania, a izolator na szekli: zaczep izolatora leży o długość szekli dalej wzdłuż odciągu,
        // którego kierunek zależy od złożenia, więc dwa przebiegi
        m_shackle_length = shackle_length();
        m_input.stay_mount = { m_stayeye.y - m_shackle_length, m_stayeye.z };
        solve();
        follow_anchor();
        follow_strut_drop();
        if( m_solved && m_shackle_length > 0.0 ) { hang_on_shackle(); }
        add_notes();
        for( auto const &[ key, height ] : m_heights ) { m_result.values[ key == "pulloff_drop" ? std::string( "pulloff.drop" ) : "mount." + key ] = height; }
        if( false == m_solved ) { return false; }
        // wysięgnik pomocniczy bez ukośnika i odciągu (0167, 0169 - tylko zaczep na wysokości przewodu): bez ich mocowań na słupie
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
    // wysięgniki rozstawione: mocowania -06 tej samej karty (4610-06, 4620-06, 4630-06) na konsoli słupa (4890); rozstawione
    // wysięgi pomocnicze (0167, bez ukośnika i odciągu) na belce 4690 (steady_console, karta 33-0519), gdy słup ją ma
    std::string on_console( std::string const &Name ) const {
        if( false == m_umbrella.spread || Name.empty() ) { return Name; }
        return Name.substr( 0, Name.find( '-' ) ) + "-06";
    }
    bool find_consoles() {
        for( auto const *role : { "stay", "strut", "steady" } ) {
            if( ( std::string( role ) != "steady" && m_steadyonly ) || ( std::string( role ) == "steady" && false == m_scheme.steady_mounted ) ) { continue; }
            // sam wysięg pomocniczy (0167) na belce 4690; wysięg wysięgnika trzyzaczepowego na tej samej konsoli 4890, co reszta
            auto const &name { m_steadyonly && false == m_pole.steady_console.empty() ? m_pole.steady_console : m_pole.console };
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
            // model obrócony wokół pionu (zwis na bramce: profil szerszym bokiem wzdłuż toru)
            auto const angle { m_pole.turn * std::numbers::pi / 180.0 };
            auto const c { std::cos( angle ) };
            auto const s { std::sin( angle ) };
            std::array<double, 9> const turned { c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0 };
            std::ranges::copy(turned, m_poleparts.back().rotation.begin() );
        }
        // fundament ma to samo zero co słup (oś słupa na wysokości główki szyny)
        if( false == m_pole.foundation.empty() ) { add( "foundation", m_pole.name + "_foundation", m_pole.foundation, m_distance, m_railhead + m_pole.lift, m_polex ); }
    }
    // przechył słupa w stronę toru (-Y) wokół jego podstawy (Y = Distance, Z = RailHead)
    cantilever_point leaned( cantilever_point const &Point ) const {
        auto const dy { Point.y - m_distance };
        auto const dz { Point.z - m_railhead };
        return cantilever_point { m_distance + m_leancos * dy - m_leansin * dz, m_railhead + m_leansin * dy + m_leancos * dz };
    }
    // mocowanie z osią śrub na wysokości Bolts; zwraca punkt zaczepu izolatora
    cantilever_point fix( std::string const &Role, cantilever_mount const &Mount, double Bolts ) {
        // parasol: mocowanie dwustronne na wspólnej wysokości, bez tyłu; po stronie z nakrętkami jego połówka "twin"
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
            // konsola na słupie (jedna na rolę, stawia ją jedna strona), mocowanie na jej punkcie, bliżej toru o jej grubość
            if( m_umbrella.console_parts ) { add_console( Role, *console, face, depth, Bolts ); }
            face += console->console_face;
        }
        add( Role + "_mount", ( twin && m_umbrella.nuts.contains( Role ) ) ? Mount.twin : Mount.name, "", face, Bolts );
        if( false == twin && console == nullptr && false == Mount.back.empty() ) { add( Role + "_back", Mount.back, "", face + depth, Bolts ); }
        if( false == Mount.hinge.empty() ) { add( Role + "_hinge", Mount.hinge, "", face + Mount.point[ 0 ], Bolts + Mount.point[ 1 ] ); }
        if( false == Mount.rod.empty() ) { add( Role + "_rod", Mount.rod, "", face + Mount.point[ 0 ], Bolts + Mount.point[ 1 ] ); }
        // przechylony słup: zaczep idzie z nim (części słupa obraca się na końcu)
        return leaned( cantilever_point { face + Mount.attach_y(), Bolts + Mount.attach_z() } );
    }
    void add_console( std::string const &Role, cantilever_mount const &Console, double const Face, double const Depth, double const Bolts ) {
        add( Role + "_console", Console.name, "", Face, Bolts, m_polex );
        if( false == Console.back.empty() ) { add( Role + "_console_back", Console.back, "", Face + Depth, Bolts, m_polex ); }
    }
    // części mocowania z rolą zaczynającą się od Prefix znikają
    void remove_mount( std::string const &Prefix ) {
        std::erase_if( m_poleparts, [ &Prefix ]( cantilever_placement const &Placement ) { return Placement.role.compare( 0, Prefix.size(), Prefix ) == 0; } );
    }

    // oś śrub mocowania ukośnika
    double strut_bolts() const { return m_scheme.mount_strut + ( m_scheme.strut_follows() ? m_raise : 0.0 ) - m_strut->attach_z(); }
    // oś śrub mocowania odciągu, najwyżej na mount_max słupa
    void place_stay_bolts() {
        m_staybolts = m_scheme.mount_stay + m_raise - m_stay->attach_z();
        if( m_pole.mount_max != 0.0 && m_staybolts - m_railhead > m_pole.mount_max ) {
            m_notes.push_back( "the stay mount was lowered to the highest mount position of the pole (" + to_text( m_pole.mount_max ) + " m above the rail head)" );
            m_staybolts = m_railhead + m_pole.mount_max;
        }
    }
    // odciąg z góry (zaczep odciągu nad zaczepem ukośnika w schemacie), który po ścięciu do mount_max wypadłby na wysokości
    // dolnego zaczepu albo niżej: konstrukcja wyszłaby odwrócona (101x na słupie 1701 - Jan 2026-10-15), więc nie składamy
    bool too_short() const {
        auto const strutbolts { strut_bolts() };
        auto const designgap { ( m_scheme.mount_stay + m_raise - m_stay->attach_z() ) - strutbolts };
        return designgap > 0.3 && m_staybolts - strutbolts < 0.5 * designgap;
    }
    void fix_steady() {
        auto steadyeye { m_scheme.mount_steady };
        if( m_scheme.pulloff ) {
            // odciąg sieci: zaczep obniżony pod przewód jezdny o b(a), a - odległość zaczepu od osi toru. Osi toru solver nie zna:
            // przewód na łuku stoi odsunięty w stronę słupa (odciąg jest na zewnątrz łuku), więc a = czoło słupa od przewodu + 0,30
            // (ZAŁOŻENIE, odsuw typowy; błąd b do ok. 1 cm)
            auto const face { m_distance - 0.5 * m_pole.depth( 0.0 - m_railhead ) };
            steadyeye = -m_catalog.rules.pulloff_drop_at( face + 0.30 );
            m_heights[ "pulloff_drop" ] = -steadyeye;   // do wyniku razem z wysokościami mocowań (Result jest czyszczony przy składaniu)
        }
        m_input.steady_mount = fix( "steady", *m_steady, steadyeye - m_steady->attach_z() );
        // odciąg podwójny: górna lina na drugim mocowaniu tego samego rodzaju, za liną nośną
        if( m_scheme.upper_mounted ) { m_input.points[ "upper_mount" ] = fix( "upper", *m_steady, m_scheme.mount_upper + m_raise - m_steady->attach_z() ); }
    }
    // zwis na bramce: mocowania nie mogą zejść poniżej jego końca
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
    // zaczep odciągu przesunięty przez sposób składania (krok anchor): mocowanie na słupie idzie za nim. Słup zwęża się ku górze,
    // więc przesunięte mocowanie stoi w innej odległości od toru i kotwa przesuwa się znowu, trochę mniej: kilka przebiegów, aż
    // przesunięcie zniknie (uwagi zostają z ostatniego)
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
    // zaczep ukośnika obniżony przez sposób składania (krok platform): mocowanie na słupie idzie za nim
    void follow_strut_drop() {
        if( auto const dropped { m_result.values.find( "strut.drop" ) }; m_solved && dropped != m_result.values.end() && std::abs( dropped->second ) > 1e-4 ) {
            auto const drop { dropped->second };
            remove_mount( "strut_" );
            m_input.strut_mount = fix( "strut", *m_strut, strut_bolts() - drop );
            solve();
        }
    }
    // drugi przebieg z szeklą w kierunku odciągu
    void hang_on_shackle() {
        auto const *insulator { m_result.find( "stay_insulator" ) };
        if( insulator == nullptr ) { insulator = m_result.find( "stay" ); }   // odciąg bez izolatora (peronowe): cięgno wprost na szekli
        if( insulator != nullptr ) {
            // kierunek odciągu do toru to -Y części
            m_input.stay_mount = { m_stayeye.y - insulator->rotation[ 4 ] * m_shackle_length, m_stayeye.z - insulator->rotation[ 7 ] * m_shackle_length };
            solve();
        }
    }

    // słup z mocowaniami przechylony wokół podstawy (oś wzdłuż toru)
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
    // słup z mocowaniami obrócony wokół swojej osi (X = polex, Y = Distance); wysięgnik zostaje w swojej płaszczyźnie (zawiasy)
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
    bool const m_steadyonly;                    // sam wysięg pomocniczy, bez ukośnika i odciągu
    double const m_polex;                       // oś słupa wzdłuż toru: przy wysięgnikach rozstawionych przesunięta od płaszczyzny wysięgnika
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
    double m_raise { 0.0 };                     // lina nośna ponad wysokością konstrukcyjną schematu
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
