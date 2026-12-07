#include "world/catenary_cantilever.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <numbers>
#include <format>
#include <fstream>
#include <initializer_list>
#include <iterator>
#include <locale>
#include <ranges>
#include <set>
#include <sstream>
#include <string_view>

namespace catenary {

namespace {

bool to_number( std::string const &Text, double &Value ) {
    std::istringstream stream { Text };
    stream.imbue( std::locale::classic() );
    stream >> Value;
    return false == stream.fail() && stream.eof();
}

std::string to_text( double const Value, int const Precision = 3 ) {
    std::ostringstream stream;
    stream.imbue( std::locale::classic() );
    stream.setf( std::ios::fixed );
    stream.precision( Precision );
    stream << Value;
    return stream.str();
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

std::set<std::string, std::less<>> const block_ends { "endpart", "endregistration", "endscheme", "endrules", "endpole", "endmount", "endassembly" };
std::set<std::string, std::less<>> const block_starts { "part", "registration", "scheme", "rules", "models", "pole", "mount", "assembly" };

// opis argumentów klocka sposobu składania; nullptr dla nieznanego
std::string const *step_signature( std::string const &Op );
// sprawdzenie zapisu argumentów klocka
bool valid_step( std::string const &Op, std::vector<std::string> const &Words, std::string &Reason );

// ---- rozbiór pliku danych

// stan rozbioru pliku: słowa pliku, bieżące położenie i lista błędów
struct TokenReader {
    std::vector<std::string> const &tokens;
    std::string const &source;
    std::vector<std::string> &errors;
    std::size_t index { 0 };

    bool more() const { return index < tokens.size(); }
    // kolejne słowo pliku; tylko gdy more()
    std::string const &next() { return tokens[ index++ ]; }
    void report( std::string const &entry, std::string const &reason ) const {
        errors.push_back( "Bad cantilever file \"" + source + "\"" + ( entry.empty() ? "" : ", " + entry ) + ": " + reason );
    }
    // kolejna liczba wpisu; brak albo zły zapis psują wpis
    void number( double &value, bool &good ) {
        if( index >= tokens.size() || false == to_number( tokens[ index ], value ) ) { good = false; return; }
        ++index;
    }
    // kolejne słowo wpisu; brak psuje wpis
    void text( std::string &value, bool &good ) {
        if( index < tokens.size() ) { value = tokens[ index++ ]; } else { good = false; }
    }
    // ścieżka modelu: kolejne słowo wpisu, z ukośnikami w jedną stronę
    void path( std::string &value, bool &good ) {
        text( value, good );
        std::ranges::replace( value, '\\', '/' );
    }
    // kolejne liczby wpisu, do słowa, które liczbą nie jest; lista bez żadnej liczby psuje wpis
    void numberList( std::vector<double> &values, bool &good ) {
        double value { 0.0 };
        while( index < tokens.size() && to_number( tokens[ index ], value ) ) { values.push_back( value ); ++index; }
        if( values.empty() ) { good = false; }
    }
    // pominięcie reszty zepsutego wpisu
    void skip() {
        while( index < tokens.size() && !block_ends.contains( tokens[ index ] ) && !block_starts.contains( tokens[ index ] ) ) { ++index; }
        if( index < tokens.size() && block_ends.contains( tokens[ index ] ) ) { ++index; }
    }
};

// jak skończył się rozbiór treści wpisu
struct BlockState {
    bool good { true };     // żadnej wartości nie zabrakło i żadna nie była zła
    bool closed { false };  // wpis doszedł do swojego słowa końcowego
};

// treść wpisu słowo po słowie, do słowa końcowego. parseKey rozbiera jedno słowo kluczowe z jego wartościami i zwraca
// false, gdy go nie zna
template <typename KeyParser>
BlockState readBlock( TokenReader &reader, std::string const &entry, std::string_view ending, KeyParser const &parseKey, bool const good = true ) {
    BlockState state { good, false };
    while( reader.more() && state.good && false == state.closed ) {
        auto const &key { reader.next() };
        if( key == ending ) { state.closed = true; }
        else if( false == parseKey( key, state.good ) ) { reader.report( entry, "unknown keyword \"" + key + "\"" ); state.good = false; --reader.index; }
    }
    return state;
}

// zgłoszenie wpisu zepsutego albo niezamkniętego i pominięcie jego reszty; zła wartość nie jest zgłaszana, gdy ostatni
// błąd na liście dotyczy tego samego wpisu
void rejectBlock( TokenReader &reader, BlockState const &state, std::string const &entry, std::string const &ending ) {
    if( state.good ) { reader.report( entry, "missing \"" + ending + "\"" ); } else if( reader.errors.empty() || reader.errors.back().find( entry ) == std::string::npos ) { reader.report( entry, "bad or missing value" ); }
    reader.skip();
}

// to samo dla wpisów bramek, w których zła wartość jest zgłaszana zawsze
void rejectGantryBlock( TokenReader &reader, BlockState const &state, std::string const &entry, std::string const &ending ) {
    if( state.good ) { reader.report( entry, "missing \"" + ending + "\"" ); } else { reader.report( entry, "bad or missing value" ); }
    reader.skip();
}

void partPoint( TokenReader &reader, cantilever_part &part, bool &good ) {
    if( false == reader.more() ) { good = false; return; }
    auto const &name { reader.next() };
    double y { 0.0 };
    double z { 0.0 };
    reader.number( y, good ); reader.number( z, good );
    part.points[ name ] = { y, z };
}

// składowa X punktu (wzdłuż toru): pointx <nazwa> <x>
void partPointX( TokenReader &reader, cantilever_part &part, bool &good ) {
    if( false == reader.more() ) { good = false; return; }
    auto const &name { reader.next() };
    double x { 0.0 };
    reader.number( x, good );
    part.points_x[ name ] = x;
}

void partMember( TokenReader &reader, cantilever_part &part, bool &good ) {
    cantilever_member member;
    reader.text( member.part, good );
    for( auto &value : member.position ) { reader.number( value, good ); }
    reader.number( member.yaw, good );
    if( good ) { part.members.push_back( member ); }
}

bool partKey( TokenReader &reader, cantilever_part &part, std::string_view key, bool &good ) {
    if( key == "kind" ) { reader.text( part.kind, good ); }
    else if( key == "length" ) { reader.number( part.length, good ); }
    else if( key == "clearance" ) { reader.number( part.clearance, good ); }
    else if( key == "pin" ) { reader.number( part.pin, good ); }
    else if( key == "radius" ) { reader.number( part.radius, good ); }
    else if( key == "model" ) { reader.text( part.model, good ); }
    else if( key == "girth" ) { reader.number( part.girth, good ); }
    else if( key == "eye" ) { reader.number( part.eye, good ); }
    else if( key == "hook" ) { reader.number( part.hook[ 0 ], good ); reader.number( part.hook[ 1 ], good ); }
    else if( key == "end" ) { reader.number( part.end[ 0 ], good ); reader.number( part.end[ 1 ], good ); }
    else if( key == "point" ) { partPoint( reader, part, good ); }
    else if( key == "pointx" ) { partPointX( reader, part, good ); }
    else if( key == "member" ) { partMember( reader, part, good ); }
    else if( key == "holes" ) { reader.numberList( part.holes, good ); }
    else { return false; }
    return true;
}

void parsePart( TokenReader &reader, std::map<std::string, cantilever_part, std::less<>> &parts ) {
    if( false == reader.more() ) { reader.report( "", "\"part\" without a name" ); return; }
    cantilever_part part;
    part.name = reader.next();
    auto const entry { "part \"" + part.name + "\"" };
    if( auto const state { readBlock( reader, entry, "endpart", [ &reader, &part ]( std::string const &word, bool &valid ) { return partKey( reader, part, word, valid ); } ) };
        false == state.good || false == state.closed ) { rejectBlock( reader, state, entry, "endpart" ); return; }
    if( parts.contains( part.name ) ) { reader.report( entry, "defined more than once, the first definition stays" ); return; }
    parts.try_emplace( part.name, part );
}

void registrationItem( TokenReader &reader, cantilever_registration &registration, bool &good ) {
    cantilever_item item;
    reader.text( item.part, good );
    for( auto &value : item.position ) { reader.number( value, good ); }
    for( auto &value : item.rotation ) { reader.number( value, good ); }
    if( good ) { registration.items.push_back( item ); }
}

bool registrationKey( TokenReader &reader, cantilever_registration &registration, std::string_view key, bool &good ) {
    if( key == "tube" ) { reader.number( registration.tube, good ); }
    else if( key == "clamp" ) { reader.number( registration.clamp, good ); }
    else if( key == "item" ) { registrationItem( reader, registration, good ); }
    else { return false; }
    return true;
}

void parseRegistration( TokenReader &reader, std::map<std::string, cantilever_registration, std::less<>> &registrations ) {
    if( false == reader.more() ) { reader.report( "", "\"registration\" without a name" ); return; }
    cantilever_registration registration;
    registration.name = reader.next();
    auto const entry { "registration \"" + registration.name + "\"" };
    if( auto const state { readBlock( reader, entry, "endregistration",
        [ &reader, &registration ]( std::string const &word, bool &valid ) { return registrationKey( reader, registration, word, valid ); } ) };
        false == state.good || false == state.closed ) { rejectBlock( reader, state, entry, "endregistration" ); return; }
    if( registrations.contains( registration.name ) ) { reader.report( entry, "defined more than once, the first definition stays" ); return; }
    registrations.try_emplace( registration.name, registration );
}

void schemeMount( TokenReader &reader, cantilever_scheme &scheme, std::string const &entry, bool &good ) {
    auto const which { reader.more() ? reader.next() : std::string() };
    if( which == "stay" ) { reader.number( scheme.mount_stay, good ); }
    else if( which == "strut" ) { reader.number( scheme.mount_strut, good ); }
    else if( which == "steady" ) { reader.number( scheme.mount_steady, good ); scheme.steady_mounted = true; }
    else { reader.report( entry, "unknown mount \"" + which + "\"" ); good = false; }
}

void schemeRole( TokenReader &reader, cantilever_scheme &scheme, bool &good ) {
    if( reader.index + 1 < reader.tokens.size() ) { scheme.roles[ reader.tokens[ reader.index ] ] = reader.tokens[ reader.index + 1 ]; reader.index += 2; } else { good = false; }
}

bool schemeKey( TokenReader &reader, cantilever_scheme &scheme, std::string const &entry, std::string_view key, bool &good ) {
    if( key == "reach" ) { reader.number( scheme.reach_min, good ); reader.number( scheme.reach_max, good ); }
    else if( key == "height" ) { reader.number( scheme.height, good ); }
    else if( key == "registration" ) { reader.text( scheme.registration, good ); }
    else if( key == "assembly" ) { reader.text( scheme.assembly, good ); }
    else if( key == "tube_steps" ) { reader.numberList( scheme.tube_steps, good ); std::ranges::sort( scheme.tube_steps ); }
    else if( key == "tube_prefer" ) { reader.number( scheme.tube_prefer, good ); }
    else if( key == "mount" ) { schemeMount( reader, scheme, entry, good ); }
    else if( key == "role" ) { schemeRole( reader, scheme, good ); }
    else { return false; }
    return true;
}

void parseScheme( TokenReader &reader, std::map<std::pair<int, int>, cantilever_scheme> &schemes ) {
    cantilever_scheme scheme;
    auto good { true };
    double card { 0.0 };
    double execution { 0.0 };
    auto const &tokens { reader.tokens };
    auto const name { ( reader.index < tokens.size() ? tokens[ reader.index ] : std::string() ) + ( reader.index + 1 < tokens.size() ? " " + tokens[ reader.index + 1 ] : std::string() ) };
    auto const entry { "scheme \"" + name + "\"" };
    reader.number( card, good );
    reader.number( execution, good );
    scheme.card = static_cast<int>( card );
    scheme.execution = static_cast<int>( execution );
    if( auto const state { readBlock( reader, entry, "endscheme",
        [ &reader, &scheme, &entry ]( std::string const &word, bool &valid ) { return schemeKey( reader, scheme, entry, word, valid ); }, good ) };
        false == state.good || false == state.closed ) { rejectBlock( reader, state, entry, "endscheme" ); return; }
    auto const key { std::make_pair( scheme.card, scheme.execution ) };
    if( schemes.contains( key ) ) { reader.report( entry, "defined more than once, the first definition stays" ); return; }
    schemes.try_emplace( key, scheme );
}

bool poleKey( TokenReader &reader, cantilever_pole &pole, std::string_view key, bool &good ) {
    if( key == "model" ) { reader.path( pole.model, good ); }
    else if( key == "foundation" ) { reader.path( pole.foundation, good ); }
    else if( key == "top" ) { reader.number( pole.top, good ); }
    else if( key == "length" ) { reader.number( pole.length, good ); }
    else if( key == "depth" ) { reader.number( pole.depth_top, good ); reader.number( pole.depth_base, good ); }
    else if( key == "width" ) { reader.number( pole.width, good ); }
    else if( key == "mount_max" ) { reader.number( pole.mount_max, good ); }
    else if( key == "mount_min" ) { reader.number( pole.mount_min, good ); pole.has_mount_min = true; }
    else if( key == "turn" ) { reader.number( pole.turn, good ); }
    else if( key == "drop" ) { reader.text( pole.drop, good ); }
    else if( key == "strut" ) { reader.text( pole.strut, good ); }
    else if( key == "stay" ) { reader.text( pole.stay, good ); }
    else if( key == "steady" ) { reader.text( pole.steady, good ); }
    else if( key == "console" ) { reader.text( pole.console, good ); }
    else if( key == "steady_console" ) { reader.text( pole.steady_console, good ); }
    else { return false; }
    return true;
}

void parsePole( TokenReader &reader, std::map<std::string, cantilever_pole, std::less<>> &poles ) {
    if( false == reader.more() ) { reader.report( "", "\"pole\" without a name" ); return; }
    cantilever_pole pole;
    pole.name = reader.next();
    auto const entry { "pole \"" + pole.name + "\"" };
    if( auto const state { readBlock( reader, entry, "endpole", [ &reader, &pole ]( std::string const &word, bool &valid ) { return poleKey( reader, pole, word, valid ); } ) };
        false == state.good || false == state.closed ) { rejectBlock( reader, state, entry, "endpole" ); return; }
    if( pole.length <= 0.0 || pole.depth_top <= 0.0 || pole.depth_base <= 0.0 ) {
        reader.report( entry, R"(needs "length" and both "depth" values above zero)" ); return;
    }
    if( poles.contains( pole.name ) ) { reader.report( entry, "defined more than once, the first definition stays" ); return; }
    poles.try_emplace( pole.name, pole );
}

bool mountKey( TokenReader &reader, cantilever_mount &mount, std::string_view key, bool &good ) {
    if( key == "back" ) { reader.text( mount.back, good ); }
    else if( key == "console" ) { mount.console = true; reader.number( mount.console_x[ 0 ], good ); reader.number( mount.console_x[ 1 ], good ); reader.number( mount.console_face, good ); }
    else if( key == "hinge" ) { reader.text( mount.hinge, good ); reader.number( mount.hinge_eye[ 0 ], good ); reader.number( mount.hinge_eye[ 1 ], good ); }
    else if( key == "rod" ) { reader.text( mount.rod, good ); }
    else if( key == "twin" ) { reader.text( mount.twin, good ); }
    else if( key == "axis" || key == "eye" ) { reader.number( mount.point[ 0 ], good ); reader.number( mount.point[ 1 ], good ); }
    else { return false; }
    return true;
}

void parseMount( TokenReader &reader, std::map<std::string, cantilever_mount, std::less<>> &mounts ) {
    if( false == reader.more() ) { reader.report( "", "\"mount\" without a name" ); return; }
    cantilever_mount mount;
    mount.name = reader.next();
    auto const entry { "mount \"" + mount.name + "\"" };
    if( auto const state { readBlock( reader, entry, "endmount", [ &reader, &mount ]( std::string const &word, bool &valid ) { return mountKey( reader, mount, word, valid ); } ) };
        false == state.good || false == state.closed ) { rejectBlock( reader, state, entry, "endmount" ); return; }
    if( mounts.contains( mount.name ) ) { reader.report( entry, "defined more than once, the first definition stays" ); return; }
    mounts.try_emplace( mount.name, mount );
}

bool mastKey( TokenReader &reader, gantry_mast &mast, std::string_view key, bool &good ) {
    if( key == "model" ) { reader.path( mast.model, good ); }
    else if( key == "width" ) { reader.number( mast.width, good ); }
    else if( key == "length" ) { reader.number( mast.length, good ); }
    else if( key == "height" ) { reader.number( mast.height, good ); }
    else if( key == "mount" ) { reader.number( mast.mount_low, good ); reader.number( mast.mount_high, good ); }
    else if( key == "offset" ) { reader.number( mast.offset, good ); }
    else if( key == "through" ) { mast.through = true; }
    else if( key == "end" ) { mast.through = false; }
    else if( key == "strut" ) { reader.text( mast.strut, good ); }
    else if( key == "stay" ) { reader.text( mast.stay, good ); }
    else if( key == "steady" ) { reader.text( mast.steady, good ); }
    else if( key == "below_beam" ) { reader.number( mast.below_beam, good ); }
    else { return false; }
    return true;
}

// słup bramki z mocowaniami wysięgnika to też słup dla wysięgników (pod tą samą nazwą): bez modelu - stawia go
// bramka; głębokość w stronę toru to wymiar wzdłuż dźwigara, mocowania najwyżej pod dźwigarem dolnego poziomu
cantilever_pole gantryPole( gantry_mast const &mast ) {
    cantilever_pole pole;
    pole.name = mast.name;
    pole.gantry = true;
    pole.top = mast.height;
    pole.length = mast.height;
    // ściana słupa od strony toru tam, gdzie kończy się dźwigar (gantry_beam_ends: oś + offset) - zgłoszenie 2026-10-22:
    // z length (0,60) mocowania stały ~0,18 m przed ścianą słupa
    auto const depth { mast.offset > 0.0 ? 2.0 * mast.offset : mast.length };
    pole.depth_top = depth;
    pole.depth_base = depth;
    pole.mast_low = mast.mount_low;
    pole.mast_high = mast.mount_high > 0.0 ? mast.mount_high : mast.mount_low;
    pole.below_beam = mast.below_beam;
    pole.mount_max = mast.mount_low - mast.below_beam;
    pole.strut = mast.strut;
    pole.stay = mast.stay;
    pole.steady = mast.steady;
    return pole;
}

// konstrukcje bramek: mast <nazwa> model … endmast, beam <nazwa> model … endbeam
void parseMast( TokenReader &reader, std::map<std::string, gantry_mast, std::less<>> &masts, std::map<std::string, cantilever_pole, std::less<>> &poles ) {
    if( false == reader.more() ) { reader.report( "", "\"mast\" without a name" ); return; }
    gantry_mast mast;
    mast.name = reader.next();
    auto const entry { "mast \"" + mast.name + "\"" };
    if( auto const state { readBlock( reader, entry, "endmast", [ &reader, &mast ]( std::string const &word, bool &valid ) { return mastKey( reader, mast, word, valid ); } ) };
        false == state.good || false == state.closed ) { rejectGantryBlock( reader, state, entry, "endmast" ); return; }
    if( mast.model.empty() || mast.mount_low <= 0.0 ) { reader.report( entry, R"(needs "model" and "mount")" ); return; }
    if( false == masts.try_emplace( mast.name, mast ).second ) { reader.report( entry, "defined more than once, the first definition stays" ); return; }
    if( mast.strut.empty() || mast.stay.empty() ) { return; }
    if( false == poles.try_emplace( mast.name, gantryPole( mast ) ).second ) { reader.report( entry, "has the name of a pole, it can't carry cantilevers" ); }
}

bool beamKey( TokenReader &reader, gantry_beam &beam, std::string_view key, bool &good ) {
    if( key == "model" ) { reader.path( beam.model, good ); }
    else if( key == "span" ) { reader.number( beam.span, good ); }
    else if( key == "drop" ) { reader.text( beam.drop, good ); }
    else if( key == "single" ) { beam.single = true; }
    else { return false; }
    return true;
}

void parseBeam( TokenReader &reader, std::map<std::string, gantry_beam, std::less<>> &beams ) {
    if( false == reader.more() ) { reader.report( "", "\"beam\" without a name" ); return; }
    gantry_beam beam;
    beam.name = reader.next();
    auto const entry { "beam \"" + beam.name + "\"" };
    if( auto const state { readBlock( reader, entry, "endbeam", [ &reader, &beam ]( std::string const &word, bool &valid ) { return beamKey( reader, beam, word, valid ); } ) };
        false == state.good || false == state.closed ) { rejectGantryBlock( reader, state, entry, "endbeam" ); return; }
    if( beam.model.empty() || beam.span <= 0.0 ) { reader.report( entry, R"(needs "model" and "span")" ); return; }
    if( false == beams.try_emplace( beam.name, beam ).second ) { reader.report( entry, "defined more than once, the first definition stays" ); }
}

// ile argumentów klocka "line" idzie za słowem sposobu
std::size_t lineDirectionArguments( std::string_view how ) {
    if( how == "dir" ) { return 2; }
    if( how == "toward" || how == "along" ) { return 1; }
    return 0;
}

// liczba argumentów z opisu klocka; "line" ma po punkcie początkowym jeden z trzech sposobów. false dla nieznanego klocka
bool stepArgumentCount( TokenReader const &reader, std::string const &op, std::size_t &wanted ) {
    if( op == "line" ) {
        wanted = 3;
        if( reader.index + 2 < reader.tokens.size() ) { wanted += lineDirectionArguments( reader.tokens[ reader.index + 2 ] ); }
        return true;
    }
    auto const signature { step_signature( op ) };
    if( signature == nullptr ) { return false; }
    wanted = signature->size();
    return true;
}

// argumenty jednego klocka; false, gdy klocek jest nieznany albo źle zapisany (błąd jest wtedy zgłoszony)
bool readStep( TokenReader &reader, std::string const &entry, cantilever_step &step ) {
    std::size_t wanted { 0 };
    if( false == stepArgumentCount( reader, step.op, wanted ) ) { reader.report( entry, "unknown step \"" + step.op + "\"" ); return false; }
    std::size_t word { 0 };
    while( word < wanted && reader.more() ) {
        step.words.push_back( reader.next() );
        ++word;
    }
    if( std::string reason; step.words.size() != wanted || false == valid_step( step.op, step.words, reason ) ) {
        reader.report( entry, "step \"" + step.op + "\": " + ( reason.empty() ? std::string( "missing arguments" ) : reason ) );
        return false;
    }
    return true;
}

// pary "repeat" - "endrepeat": "repeat" dostaje indeks kroku za swoim "endrepeat". false dla "endrepeat" bez pary
bool pairRepeat( cantilever_assembly &assembly, std::vector<std::size_t> &open, std::string_view op ) {
    if( op == "repeat" ) { open.push_back( assembly.steps.size() ); }
    if( op == "endrepeat" ) {
        if( open.empty() ) { return false; }
        assembly.steps[ open.back() ].end = assembly.steps.size() + 1;
        open.pop_back();
    }
    return true;
}

// klocki sposobu składania, do słowa "endassembly"
BlockState readSteps( TokenReader &reader, std::string const &entry, cantilever_assembly &assembly, std::vector<std::size_t> &open ) {
    BlockState state;
    while( reader.more() && state.good && false == state.closed ) {
        cantilever_step step;
        step.op = reader.next();
        if( step.op == "endassembly" ) { state.closed = true; }
        else if( false == readStep( reader, entry, step ) ) { state.good = false; }
        else if( false == pairRepeat( assembly, open, step.op ) ) { reader.report( entry, R"("endrepeat" without "repeat")" ); state.good = false; }
        else { assembly.steps.push_back( step ); }
    }
    return state;
}

void parseAssembly( TokenReader &reader, std::map<std::string, cantilever_assembly, std::less<>> &assemblies ) {
    if( false == reader.more() ) { reader.report( "", "\"assembly\" without a name" ); return; }
    cantilever_assembly assembly;
    assembly.name = reader.next();
    auto const entry { "assembly \"" + assembly.name + "\"" };
    std::vector<std::size_t> open;
    if( auto const state { readSteps( reader, entry, assembly, open ) };
        false == state.good || false == state.closed ) {
        if( state.good ) { reader.report( entry, "missing \"endassembly\"" ); }
        reader.skip();
        return;
    }
    if( false == open.empty() ) { reader.report( entry, R"("repeat" without "endrepeat")" ); return; }
    if( assemblies.contains( assembly.name ) ) { reader.report( entry, "defined more than once, the first definition stays" ); return; }
    assemblies.try_emplace( assembly.name, assembly );
}

void parseModels( TokenReader &reader, std::string &models ) {
    if( false == reader.more() ) { reader.report( "", "\"models\" without a path" ); return; }
    models = reader.next();
    std::ranges::replace( models, '\\', '/' );
    if( models.back() != '/' ) { models += '/'; }
}

bool rulesKey( TokenReader &reader, cantilever_rules &rules, std::string_view key, bool &good ) {
    if( key == "stay_gap" ) { reader.number( rules.stay_gap_min, good ); reader.number( rules.stay_gap, good ); reader.number( rules.stay_gap_max, good ); }
    else if( key == "clamp_margin" ) { reader.number( rules.clamp_margin, good ); }
    else if( key == "cord_clamp_inset" ) { reader.number( rules.cord_clamp_inset, good ); }
    else if( key == "umbrella_spread" ) { reader.number( rules.umbrella_spread, good ); }
    else { return false; }
    return true;
}

// ustawienia zmieniają się tylko wtedy, gdy cały wpis jest dobry
void parseRules( TokenReader &reader, cantilever_rules &rules ) {
    auto changed { rules };
    if( auto const state { readBlock( reader, "rules", "endrules", [ &reader, &changed ]( std::string const &word, bool &valid ) { return rulesKey( reader, changed, word, valid ); } ) };
        false == state.good || false == state.closed ) { rejectBlock( reader, state, "rules", "endrules" ); return; }
    rules = changed;
}

// spójność: schemat ma wskazywać istniejące części i zestaw ramion
void checkSchemes( TokenReader const &reader, std::map<std::pair<int, int>, cantilever_scheme> const &schemes, std::map<std::string, cantilever_registration, std::less<>> const &registrations,
    std::map<std::string, cantilever_assembly, std::less<>> const &assemblies, std::map<std::string, cantilever_part, std::less<>> const &parts ) {
    for( auto const &scheme : std::views::values( schemes ) ) {
        auto const entry { std::format( "scheme \"{} {}\"", scheme.card, scheme.execution ) };
        if( false == scheme.registration.empty() && !registrations.contains( scheme.registration ) ) { reader.report( entry, "unknown registration \"" + scheme.registration + "\"" ); }
        if( !assemblies.contains( scheme.assembly ) ) { reader.report( entry, "unknown assembly \"" + scheme.assembly + "\"" ); }
        for( auto const &[ role, partName ] : scheme.roles ) {
            if( !parts.contains( partName ) ) { reader.report( entry, "role \"" + role + "\" uses unknown part \"" + partName + "\"" ); }
        }
    }
}

// spójność: składniki zestawów ramion mają być częściami katalogu
void checkMembers( TokenReader const &reader, std::map<std::string, cantilever_part, std::less<>> const &parts ) {
    for( auto const &[ partName, part ] : parts ) {
        for( auto const &member : part.members ) {
            if( !parts.contains( member.part ) ) { reader.report( "part \"" + partName + "\"", "member uses unknown part \"" + member.part + "\"" ); }
        }
    }
}

} // namespace

void cantilever_catalog::parse( std::vector<std::string> const &Tokens, std::string const &Source, std::vector<std::string> &Errors ) {

    TokenReader reader { Tokens, Source, Errors };
    while( reader.more() ) {
        auto const &token { reader.next() };
        if( token == "part" ) { parsePart( reader, m_parts ); }
        else if( token == "registration" ) { parseRegistration( reader, m_registrations ); }
        else if( token == "scheme" ) { parseScheme( reader, m_schemes ); }
        else if( token == "pole" ) { parsePole( reader, m_poles ); }
        else if( token == "mount" ) { parseMount( reader, m_mounts ); }
        else if( token == "mast" ) { parseMast( reader, m_masts, m_poles ); }
        else if( token == "beam" ) { parseBeam( reader, m_beams ); }
        else if( token == "assembly" ) { parseAssembly( reader, m_assemblies ); }
        else if( token == "models" ) { parseModels( reader, m_models ); }
        else if( token == "rules" ) { parseRules( reader, rules ); }
        else { reader.report( "", "unexpected token \"" + token + "\"" ); }
    }
    checkSchemes( reader, m_schemes, m_registrations, m_assemblies, m_parts );
    checkMembers( reader, m_parts );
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

cantilever_mount const *cantilever_catalog::mount( std::string const &Name ) const {
    auto const lookup { m_mounts.find( Name ) };
    return ( lookup != m_mounts.end() ? &lookup->second : nullptr );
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

gantry_beam const *cantilever_catalog::beam( std::string const &Name ) const {
    auto const lookup { m_beams.find( Name ) };
    return ( lookup != m_beams.end() ? &lookup->second : nullptr );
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

// koniec składnika: następny znak + albo -, który nie jest częścią zapisu wykładnika liczby
std::size_t termEnd( std::string const &Text, std::size_t const start ) {
    auto end { start };
    while( end < Text.size() ) {
        if( auto const c { Text[ end ] }; ( c == '+' || c == '-' ) && end > start && false == ( ( Text[ end - 1 ] == 'e' || Text[ end - 1 ] == 'E' ) && std::isdigit( static_cast<unsigned char>( Text[ start ] ) ) ) ) { break; }
        ++end;
    }
    return end;
}

// składnik ze swoim znakiem; false, gdy jest pusty albo zaczyna się jak liczba, a liczbą nie jest
bool makeTerm( std::string_view text, double const sign, term &item ) {
    item.sign = sign;
    item.text = text;
    if( item.text.empty() ) { return false; }
    item.constant = to_number( item.text, item.number );
    if( false == item.constant && ( std::isdigit( static_cast<unsigned char>( item.text[ 0 ] ) ) || item.text[ 0 ] == '.' ) ) { return false; }
    return true;
}

bool split_expression( std::string const &Text, std::vector<term> &Terms ) {
    Terms.clear();
    if( Text.empty() ) { return false; }
    std::size_t start { 0 };
    double sign { 1.0 };
    if( Text[ 0 ] == '+' || Text[ 0 ] == '-' ) { sign = ( Text[ 0 ] == '-' ? -1.0 : 1.0 ); start = 1; }
    while( start <= Text.size() ) {
        auto const end { termEnd( Text, start ) };
        term item;
        if( false == makeTerm( Text.substr( start, end - start ), sign, item ) ) { return false; }
        Terms.push_back( item );
        if( end >= Text.size() ) { break; }
        sign = ( Text[ end ] == '-' ? -1.0 : 1.0 );
        start = end + 1;
        if( start >= Text.size() ) { return false; }
    }
    return false == Terms.empty();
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
    { "chain", "lnpeernEEE" }, { "place", "rpda" }, { "roll", "rR" }, { "stretch", "rppa" }, { "registration", "" },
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

// ---- części klocków sposobu składania, które nie potrzebują stanu składania

// nazwany punkt części albo nic
std::pair<double, double> const *findPoint( cantilever_part const &Part, char const *Name ) {
    auto const found { Part.points.find( Name ) };
    return ( found != Part.points.end() ? &found->second : nullptr );
}

// część obrócona o 180 stopni wokół pionu, gdy stoi po stronie toru przeciwnej słupowi
void turnAround( cantilever_placement &Placement, bool const flip ) {
    if( flip ) { for( int column : { 0, 1 } ) { for( int row = 0; row < 3; ++row ) { Placement.rotation[ row * 3 + column ] = -Placement.rotation[ row * 3 + column ]; } } }
}

// punkt X Y Z układu części w układzie wysięgnika
void placedPoint( cantilever_placement const &Placement, double const X, double const Y, double const Z, std::array<double, 3> &Out ) {
    for( int row = 0; row < 3; ++row ) {
        Out[ row ] = Placement.position[ row ] + Placement.rotation[ row * 3 + 0 ] * X + Placement.rotation[ row * 3 + 1 ] * Y + Placement.rotation[ row * 3 + 2 ] * Z;
    }
}

// klocek chain: czego szuka wybór otworu i co wybrał
struct ChainSearch {
    vec2 pinbase;
    double along { 0.0 };
    double base { 0.0 };
    double reference { 0.0 };
    double gapmin { 0.0 };
    double gap { 0.0 };
    double gapmax { 0.0 };
};
struct ChainChoice {
    int hole { -1 };
    double distance { 0.0 };
    double penalty { 0.0 };
    bool fits { false };
};

ChainChoice chainChoice( std::vector<double> const &Holes, ChainSearch const &Search ) {
    ChainChoice best;
    for( std::size_t hole = 0; hole < Holes.size(); ++hole ) {
        auto const reach { Search.base + Holes[ hole ] };
        auto const discriminant { Search.along * Search.along - dot( Search.pinbase, Search.pinbase ) + reach * reach };
        if( discriminant < 0.0 ) { continue; }
        for( auto const sign : { -1.0, 1.0 } ) {
            auto const distance { -Search.along + sign * std::sqrt( discriminant ) };
            auto const offset { Search.reference - distance };
            auto const fits { offset >= Search.gapmin - 1e-9 && offset <= Search.gapmax + 1e-9 };
            auto const penalty { std::abs( offset - Search.gap ) };
            if( best.hole < 0 || ( fits && false == best.fits ) || ( fits == best.fits && penalty < best.penalty ) ) {
                best.hole = static_cast<int>( hole );
                best.distance = distance;
                best.penalty = penalty;
                best.fits = fits;
            }
        }
    }
    return best;
}

// klocek platform: punkty i wymiary, między którymi szukane jest położenie ukośnika peronowego
struct PlatformStrut {
    vec2 mount;
    vec2 staymount;
    vec2 messenger;
    double lugradius { 0.0 };
    double lugangle { 0.0 };
    double pivotside { 0.0 };
    double column { 0.0 };
};
struct PlatformPose {
    bool ok { false };
    vec2 origin;
    vec2 direction;
    vec2 pivot;
};
// para otworów pod U-śrubę (jej środek na rurze), długość odciągu z otworem jego końcówki i ten otwór
struct PlatformTrial {
    double station { 0.0 };
    double stay { 0.0 };
    int hole { -1 };
};
struct PlatformChoice {
    double score { 1e9 };
    PlatformPose pose;
    double drop { 0.0 };
    double station { 0.0 };
    int hole { -1 };
};

// środki par sąsiednich otworów hole_N części, licząc od jej zera wzdłuż -Y
std::vector<double> holePairs( cantilever_part const &Part ) {
    std::vector<double> pairs;
    std::vector<double> marks;
    for( int index = 1; ; ++index ) {
        auto const found { Part.points.find( std::format( "hole_{}", index ) ) };
        if( found == Part.points.end() ) { break; }
        marks.push_back( -found->second.first );
    }
    std::ranges::sort( marks );
    for( std::size_t index = 0; index + 1 < marks.size(); ++index ) { pairs.push_back( 0.5 * ( marks[ index ] + marks[ index + 1 ] ) ); }
    return pairs;
}

// ukośnik peronowy przy obniżeniu zaczepu Drop, z uchwytem w położeniu Station i odciągiem długości Stay
PlatformPose platformPose( PlatformStrut const &Strut, double const Drop, double const Station, double const Stay ) {
    PlatformPose result;
    vec2 const origin { Strut.mount.y, Strut.mount.z - Drop };
    auto const between { Strut.staymount - origin };
    auto const distance { length( between ) };
    if( distance > Strut.lugradius + Stay || distance < std::abs( Strut.lugradius - Stay ) ) { return result; }
    auto const along { ( Strut.lugradius * Strut.lugradius - Stay * Stay + distance * distance ) / ( 2.0 * distance ) };
    auto const across { std::sqrt( std::max( 0.0, Strut.lugradius * Strut.lugradius - along * along ) ) };
    auto const axis { unit( between ) };
    vec2 const normal { -axis.z, axis.y };
    // dwa punkty przecięcia; ucho jest po stronie toru (mniejsze Y)
    auto const first { origin + axis * along + normal * across };
    auto const second { origin + axis * along - normal * across };
    auto const lugpoint { ( first.y < second.y ? first : second ) };
    auto const toward { unit( lugpoint - origin ) };
    auto const angle { std::atan2( toward.z, toward.y ) + Strut.lugangle };
    // rura idzie w stronę toru (Y maleje); ucho leży nad nią
    vec2 const direction { std::cos( angle ), std::sin( angle ) };
    if( direction.y > -0.05 || direction.z < 0.0 ) { return result; }
    auto const up { upward_normal( direction ) };
    result.ok = true;
    result.origin = origin;
    result.direction = direction;
    result.pivot = origin + direction * Station - up * Strut.pivotside;
    return result;
}

// f(drop) = odległość osi blachy od liny - długość kolumny
double platformGap( PlatformStrut const &Strut, double const Drop, PlatformTrial const &Trial ) {
    auto const p { platformPose( Strut, Drop, Trial.station, Trial.stay ) };
    return p.ok ? length( p.pivot - Strut.messenger ) - Strut.column : 1e9;
}

// miejsce zerowe f między obniżeniami low i high, ocena znalezionego położenia i zapamiętanie lepszego
void platformRefine( PlatformStrut const &Strut, PlatformTrial const &Trial, double low, double high, double flow, PlatformChoice &Best ) {
    for( int step = 0; step < 50; ++step ) {
        auto const middle { 0.5 * ( low + high ) };
        auto const fmiddle { platformGap( Strut, middle, Trial ) };
        if( ( fmiddle <= 0.0 ) == ( flow <= 0.0 ) ) { low = middle; flow = fmiddle; } else { high = middle; }
    }
    auto const p { platformPose( Strut, low, Trial.station, Trial.stay ) };
    auto const hanging { unit( Strut.messenger - p.pivot ) };
    auto const tilt { std::abs( std::atan2( hanging.y, -hanging.z ) ) };
    auto const score { std::abs( low ) + 0.2 * tilt };
    if( p.ok && hanging.z < 0.0 && score < Best.score ) { Best.score = score; Best.pose = p; Best.drop = low; Best.station = Trial.station; Best.hole = Trial.hole; }
}

// szukane miejsce zerowe f w -1,0 .. 2,5 m
void platformScan( PlatformStrut const &Strut, PlatformTrial const &Trial, PlatformChoice &Best ) {
    double previous { -1.0 };
    double fprevious { platformGap( Strut, previous, Trial ) };
    double drop { -1.0 + 0.02 };
    while( drop <= 2.5 ) {
        auto const fnow { platformGap( Strut, drop, Trial ) };
        if( fprevious < 1e8 && fnow < 1e8 && ( fprevious <= 0.0 ) != ( fnow <= 0.0 ) ) {
            platformRefine( Strut, Trial, previous, drop, fprevious, Best );
        }
        previous = drop; fprevious = fnow;
        drop += 0.02;
    }
}

// klocek tee: punkty pręta górnego, którymi może się łączyć z uchem ukośnika, i obrót bryły ukośnika z wybranym z nich
using BarJoints = std::vector<std::pair<std::string, vec2>>;
struct TeeTurn {
    double tilt { 0.0 };
    int best { -1 };
    vec2 joint;
};

double normalizedAngle( double Angle ) {
    auto const pi { std::numbers::pi };
    while( Angle > pi ) { Angle -= 2.0 * pi; }
    while( Angle < -pi ) { Angle += 2.0 * pi; }
    return Angle;
}

TeeTurn teeTurn( BarJoints const &joints, double const upperY, double const topinsulator, double const mountY, double const reach, double const alpha ) {
    TeeTurn turn;
    for( std::size_t index = 0; index < joints.size(); ++index ) {
        auto const need { upperY - ( topinsulator - joints[ index ].second.y ) - mountY };
        if( std::abs( need ) > reach ) { continue; }
        auto const turn0 { std::acos( need / reach ) };
        auto const first { normalizedAngle( turn0 - alpha ) };
        auto const second { normalizedAngle( -turn0 - alpha ) };
        auto const candidate { std::abs( first ) < std::abs( second ) ? first : second };
        if( turn.best < 0 || std::abs( candidate ) < std::abs( turn.tilt ) ) { turn.tilt = candidate; turn.best = static_cast<int>( index ); turn.joint = joints[ index ].second; }
    }
    return turn;
}

// klocek hangarms: zestaw ramion zawieszony na wsporniku siedzącym na rurze
struct ArmHanging {
    std::string setRole;
    std::string headRole;
    cantilever_part const *bracket { nullptr };
    cantilever_part const *head { nullptr };
    bool flip { false };
    double bracketY { 0.0 };
    vec2 hang;
    vec2 zero;
    double drop { 0.0 };
};
// postawione ramię i jego część z katalogu
struct PlacedArm {
    cantilever_placement placement;
    cantilever_part const *part { nullptr };
};
// punkt zawieszenia zestawu, miejsce wspornika w poziomie i strona toru (-1: przeciwna słupowi)
struct HangPoint {
    vec2 hang;
    double bracketY { 0.0 };
    double side { 1.0 };
};
// miejsce wspornika na rurze: kierunek rury w stronę słupa, zero wspornika, położenie wzdłuż rury i zwis do punktu zawieszenia
struct HolderSeat {
    vec2 sup;
    vec2 zero;
    double along { 0.0 };
    double drop { 0.0 };
};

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
                if( step.op != "repeat" ) {
                    execute( step );
                    ++index;
                    continue;
                }
                if( false == repeat( Steps, index ) ) { return false; }
                index = step.end;
            }
        }
        catch( failure const & ) { return false; }
        return true;
    }

    // powtarzanie do ustalenia się punktu; ostrzeżenia zostają tylko z ostatniego przebiegu
    bool repeat( std::vector<cantilever_step> const &Steps, std::size_t const index ) {
        auto const &step { Steps[ index ] };
        auto const passes { static_cast<int>( number( step.words[ 0 ] ) ) };
        auto const warnings { m_result.warnings.size() };
        for( int pass = 0; pass < passes; ++pass ) {
            m_result.warnings.resize( warnings );
            auto const before { point( step.words[ 1 ] ) };
            if( false == run( Steps, index + 1, step.end - 1 ) ) { return false; }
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

    // wartość jednego składnika wyrażenia
    double value( std::string const &Text ) {
        double result;
        if( to_number( Text, result ) ) { return result; }
        if( auto const dot { Text.find( '.' ) }; dot != std::string::npos ) {
            auto const head { Text.substr( 0, dot ) };
            auto const tail { Text.substr( dot + 1 ) };
            if( head == "rules" ) { return ruleValue( tail ); }
            if( stationValue( head, tail, result ) ) { return result; }
            if( is_part_field( tail ) ) {
                part_field( part( head ), tail, result );
                return result;
            }
            if( partPointValue( head, tail, result ) ) { return result; }
            if( auto const valueat { m_result.values.find( Text ) }; valueat != m_result.values.end() ) { return valueat->second; }
            if( pointValue( Text, result ) ) { return result; }
        }
        fail( "unknown value \"" + Text + "\"" );
    }
    double ruleValue( std::string const &tail ) {
        auto const &rules { m_catalog.rules };
        if( tail == "stay_gap_min" ) { return rules.stay_gap_min; }
        if( tail == "stay_gap" ) { return rules.stay_gap; }
        if( tail == "stay_gap_max" ) { return rules.stay_gap_max; }
        if( tail == "clamp_margin" ) { return rules.clamp_margin; }
        if( tail == "cord_clamp_inset" ) { return rules.cord_clamp_inset; }
        fail( "unknown rule \"" + tail + "\"" );
    }
    // nazwane położenie na członie: <człon>.<położenie>
    bool stationValue( std::string const &head, std::string const &tail, double &result ) const {
        if( auto const lineat { m_lines.find( head ) }; lineat != m_lines.end() ) {
            auto const stationat { lineat->second.stations.find( tail ) };
            if( stationat != lineat->second.stations.end() ) { result = stationat->second; return true; }
        }
        return false;
    }
    // nazwany punkt modelu części: <rola>.<punkt>.y albo .z
    bool partPointValue( std::string const &head, std::string const &tail, double &result ) {
        if( false == has_role( head ) ) { return false; }
        auto const last { tail.rfind( '.' ) };
        if( last == std::string::npos ) { return false; }
        auto const &named { part( head ).points };
        auto const found { named.find( tail.substr( 0, last ) ) };
        if( found == named.end() ) { return false; }
        if( tail.ends_with( ".y" ) ) { result = found->second.first; return true; }
        if( tail.ends_with( ".z" ) ) { result = found->second.second; return true; }
        return false;
    }
    // współrzędna punktu: <punkt>.y albo <punkt>.z
    bool pointValue( std::string const &Text, double &result ) const {
        auto const last { Text.rfind( '.' ) };
        auto const pointat { m_points.find( Text.substr( 0, last ) ) };
        if( pointat == m_points.end() ) { return false; }
        if( Text.substr( last + 1 ) == "y" ) { result = pointat->second.y; return true; }
        if( Text.substr( last + 1 ) == "z" ) { result = pointat->second.z; return true; }
        return false;
    }
    double number( std::string const &Text ) {
        std::vector<term> terms;
        if( false == split_expression( Text, terms ) ) { fail( "bad expression \"" + Text + "\"" ); }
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
    // zestaw ramion stawiany zerem w punkcie przewodu "wire"; Flip: zestaw od słupa (obrót o 180 stopni wokół pionu).
    // Zestaw ze składnikami (member) stawia składniki zamiast siebie
    void put_arm_set( std::string const &setrole, cantilever_part const &set, bool const flip ) {
        auto const side { flip ? -1.0 : 1.0 };
        auto const turn = [ & ]( cantilever_placement &Placement ) {
            if( flip ) { for( int column : { 0, 1 } ) { for( int row = 0; row < 3; ++row ) { Placement.rotation[ row * 3 + column ] = -Placement.rotation[ row * 3 + column ]; } } }
        };
        if( set.members.empty() ) {
            auto placement { place( setrole, set.name, m_points[ "wire" ], toward_support, toward_support ) };
            turn( placement );
            put( placement );
        }
        else {
            // zestaw z osobnych modeli: każdy składnik w swoim położeniu i obrocie wokół pionu, cały zestaw obracany jak zwykły
            auto const &wire { m_points[ "wire" ] };
            for( std::size_t index = 0; index < set.members.size(); ++index ) {
                auto const &member { set.members[ index ] };
                cantilever_placement placement;
                placement.role = std::format( "{}.{}", setrole, index + 1 );
                placement.part = member.part;
                placement.position[ 0 ] = side * member.position[ 0 ];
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

    // nazwany punkt modelu części; bez niego klocka nie da się wykonać
    vec2 namedPoint( cantilever_part const &Part, std::string const &Name ) {
        auto const found { Part.points.find( Name ) };
        if( found == Part.points.end() ) { fail( "part \"" + Part.name + "\" has no point \"" + Name + "\"" ); }
        return vec2 { found->second.first, found->second.second };
    }

    void stepPoint( std::vector<std::string> const &w ) {
        m_points[ w[ 0 ] ] = point( w[ 1 ] );
    }

    void stepShift( std::vector<std::string> const &w ) {
        auto const base { point( w[ 1 ] ) };
        m_points[ w[ 0 ] ] = base + vec2 { number( w[ 2 ] ), number( w[ 3 ] ) };
    }

    void stepSide( std::vector<std::string> const &w ) {
        // punkt na członie, odsunięty od jego osi wzdłuż prostopadłej skierowanej w górę
        auto const &found { line_named( w[ 1 ] ) };
        m_points[ w[ 0 ] ] = found.at( number( w[ 2 ] ) ) + found.normal * number( w[ 3 ] );
    }

    void stepLine( std::vector<std::string> const &w ) {
        auto const origin { point( w[ 1 ] ) };
        if( auto const &how { w[ 2 ] }; how == "toward" ) { make_line( w[ 0 ], origin, unit( point( w[ 3 ] ) - origin ) ); }
        else if( how == "dir" ) { make_line( w[ 0 ], origin, unit( vec2 { number( w[ 3 ] ), number( w[ 4 ] ) } ) ); }
        else { make_line( w[ 0 ], origin, line_named( w[ 3 ] ).direction ); }
    }

    void stepHang( std::vector<std::string> const &w ) {
        // część wisząca w jednej linii z linką: zero w punkcie zawieszenia, prosta od punktu "end" do "hook" części
        // idzie wzdłuż kierunku od punktu zaczepu linki do punktu zawieszenia
        auto const &role { w[ 0 ] };
        auto const &hung { part( role ) };
        vec2 const hook { hung.hook[ 0 ], hung.hook[ 1 ] };
        vec2 const end { hung.end[ 0 ], hung.end[ 1 ] };
        if( length( hook - end ) < 1e-4 ) { fail( "part \"" + hung.name + R"(" has no "hook" and "end" points)" ); }
        auto const axis { unit( hook - end ) };
        auto const origin { point( w[ 1 ] ) };
        auto const pull { unit( origin - point( w[ 2 ] ) ) };
        auto const turn { std::atan2( pull.z, pull.y ) - std::atan2( axis.z, axis.y ) };
        m_points[ role + ".hook" ] = origin + rotate( hook, turn );
        m_points[ role + ".end" ] = origin + rotate( end, turn );
        make_line( role, origin, pull );
        put( place( role, hung.name, origin, pull, axis ) );
    }

    void stepHangat( std::vector<std::string> const &w ) {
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

    void stepHangto( std::vector<std::string> const &w ) {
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

    void stepTangent( std::vector<std::string> const &w ) {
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

    void stepLevel( std::vector<std::string> const &w ) {
        // położenie na członie, w którym punkt odsunięty o Side wzdłuż prostopadłej wypada na wysokości punktu Target
        auto &found { line_named( w[ 0 ] ) };
        if( std::abs( found.direction.z ) < 1e-6 ) { fail( "line \"" + w[ 0 ] + "\" is level, nothing on it can be set to a height" ); }
        auto const side { number( w[ 3 ] ) };
        found.stations[ w[ 1 ] ] = ( point( w[ 2 ] ).z - found.origin.z - side * found.normal.z ) / found.direction.z;
    }

    void stepAcross( std::vector<std::string> const &w ) {
        // położenie na członie, w którym punkt odsunięty o Side wzdłuż prostopadłej wypada w poziomie (Y) punktu Target
        auto &found { line_named( w[ 0 ] ) };
        if( std::abs( found.direction.y ) < 1e-6 ) { fail( "line \"" + w[ 0 ] + "\" is vertical, nothing on it can be set across" ); }
        auto const side { number( w[ 3 ] ) };
        found.stations[ w[ 1 ] ] = ( point( w[ 2 ] ).y - found.origin.y - side * found.normal.y ) / found.direction.y;
    }

    void stepProject( std::vector<std::string> const &w ) {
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

    void stepLimit( std::vector<std::string> const &w ) {
        // za położeniem Station musi zostać co najmniej Margin członu, który kończy się w End
        auto const at { station( w[ 0 ], w[ 1 ] ) };
        auto const overhang { number( w[ 2 ] ) - at };
        auto const margin { number( w[ 3 ] ) };
        m_result.values[ w[ 0 ] + ".overhang" ] = overhang;
        if( overhang < margin ) { warn( described( w[ 0 ] ) + " is " + to_text( margin - overhang ) + " m too short for the " + w[ 1 ] ); }
    }

    void stepExport( std::vector<std::string> const &w ) {
        // punkt do wyniku (values <punkt>.y, <punkt>.z) - dane dla edytora, np. zaczep drugiego przewodu na 4120 (117x/118x)
        auto const at { point( w[ 0 ] ) };
        m_result.values[ w[ 0 ] + ".y" ] = at.y;
        m_result.values[ w[ 0 ] + ".z" ] = at.z;
    }

    void stepAtleast( std::vector<std::string> const &w ) {
        // położenie na członie nie bliżej początku niż Min (uchwyt liny ramion za izolatorem ukośnika, 105x/125x)
        auto &found { line_named( w[ 0 ] ) };
        auto const at { station( w[ 0 ], w[ 1 ] ) };
        found.stations[ w[ 1 ] ] = std::max( at, number( w[ 2 ] ) );
    }

    void stepWindow( std::vector<std::string> const &w ) {
        auto const at { station( w[ 0 ], w[ 1 ] ) };
        if( w[ 2 ] != "-" && at < number( w[ 2 ] ) ) { warn( "the " + w[ 1 ] + " falls too close to the start of the " + w[ 0 ] ); }
        if( w[ 3 ] != "-" && at > number( w[ 3 ] ) ) { warn( "the " + w[ 1 ] + " falls too close to the end of the " + w[ 0 ] ); }
    }

    void stepAnchor( std::vector<std::string> const &w ) {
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

    void stepChain( std::vector<std::string> const &w ) {
        // łańcuch o długości skokowej (Length + jeden z otworów części Holes) od punktu Anchor do punktu odsuniętego
        // o Side od osi członu, w położeniu Station dobieranym tak, żeby odstęp Reference - Station leżał
        // w przedziale Min..Max możliwie blisko Nominal
        auto &found { line_named( w[ 0 ] ) };
        auto const &newstation { w[ 1 ] };
        auto const anchor { point( w[ 2 ] ) };
        auto const side { number( w[ 3 ] ) };
        ChainSearch search;
        search.base = number( w[ 4 ] );
        auto const &holes { part( w[ 5 ] ) };
        search.reference = station( w[ 0 ], w[ 6 ] );
        search.gapmin = number( w[ 7 ] );
        search.gap = number( w[ 8 ] );
        search.gapmax = number( w[ 9 ] );
        if( holes.holes.empty() ) { fail( "part \"" + holes.name + "\" has no adjustment holes" ); }
        search.pinbase = found.origin + found.normal * side - anchor;
        search.along = dot( search.pinbase, found.direction );
        auto const choice { chainChoice( holes.holes, search ) };
        auto best { choice.hole };
        auto chosen { search.reference - search.gap };
        if( best < 0 ) {
            // łańcuch za krótki, żeby w ogóle sięgnąć członu: położenie zalecane, części ustawione w linii mimo luki
            warn( described( w[ 5 ] ) + " can't make the chain from the " + w[ 2 ] + " reach the " + w[ 0 ] );
            best = static_cast<int>( holes.holes.size() ) - 1;
        }
        else {
            chosen = choice.distance;
            if( false == choice.fits ) {
                warn( "no hole of \"" + holes.name + "\" puts the " + newstation + " " + to_text( search.gapmin, 2 ) + "-" + to_text( search.gapmax, 2 ) + " m from the " + w[ 6 ] + ", the nearest gives " + to_text( search.reference - chosen ) + " m" );
            }
        }
        found.stations[ newstation ] = chosen;
        m_result.values[ newstation + ".hole" ] = best;
        m_result.values[ newstation + ".gap" ] = search.reference - chosen;
    }

    void stepPlace( std::vector<std::string> const &w ) {
        auto role { w[ 0 ] };
        if( role[ 0 ] == '?' ) { role.erase( 0, 1 ); if( false == has_role( role ) ) { return; } }
        auto const &placedpart { part( role ) };
        put( place( role, placedpart.name, point( w[ 1 ] ), direction( w[ 2 ] ), rest_axis( w[ 3 ] ) ) );
    }

    void stepRoll( std::vector<std::string> const &w ) {
        // ćwierć obrotu wokół własnej osi; z warunkiem: tylko gdy schemat ma podaną rolę
        if( w[ 1 ] != "-" && false == has_role( w[ 1 ] ) ) { return; }
        auto *target { placed( w[ 0 ] ) };
        if( target == nullptr ) { fail( R"("roll" of ")" + w[ 0 ] + "\", which isn't placed yet" ); }
        roll_quarter( *target );
    }

    void stepFlip( std::vector<std::string> const &w ) {
        // pół obrotu wokół własnej osi podłużnej (lokalnej Y): lokalne X i Z na przeciwną stronę (6010: ucho odciągu u góry, obejma wysięgu u dołu)
        auto *target { placed( w[ 0 ] ) };
        if( target == nullptr ) { fail( R"("flip" of ")" + w[ 0 ] + "\", which isn't placed yet" ); }
        for( auto const index : { 0, 3, 6, 2, 5, 8 } ) { target->rotation[ index ] = -target->rotation[ index ]; }
    }

    void stepSnap( std::vector<std::string> const &w ) {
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

    void stepPlatform( std::vector<std::string> const &w ) {
        // ukośnik peronowy 6010 (rola strut) wsparty odciągiem bez izolatora: oko ukośnika na zaczepie StrutMount przesuwanym
        // w pionie, odciąg (stay + otwór stay_end) od zaczepu StayMount do stałego ucha "eye" ukośnika, kolumna od osi blachy
        // 6710 (plate) do liny Messenger odchyla się swobodnie (Jan). Dla każdej pary otworów pod U-śrubę (hole_N, rola
        // hanger_mount) i każdego otworu końcówki odciągu szukane jest takie obniżenie zaczepu ukośnika, przy którym kolumna
        // dokładnie sięga liny; wybierane jest najmniejsze obniżenie, przy równych - kolumna najbliżej pionu.
        PlatformStrut data;
        data.mount = point( w[ 0 ] );
        data.staymount = point( w[ 1 ] );
        data.messenger = point( w[ 2 ] );
        auto const &strutpart { part( "strut" ) };
        auto const &endpart { part( "stay_end" ) };
        auto const lug { namedPoint( strutpart, "eye" ) };                   // (Y, Z) w układzie rury: Y wzdłuż -rury
        auto const lugstation { -lug.y };
        auto const lugside { lug.z };                                        // ucho odciągu nad osią rury (modele 6010 od 2026-10-16)
        data.pivotside = -namedPoint( part( "hanger_mount" ), "eye" ).z;     // oś blachy pod rurą
        auto const &plate { part( "plate" ) };
        auto const &hanger { part( "hanger" ) };
        auto const &clamp { part( "messenger_clamp" ) };
        data.column = ( namedPoint( plate, "pivot" ).z - namedPoint( plate, "eye" ).z ) + part( "hanger_insulator" ).length - namedPoint( hanger, "eye" ).z + clamp.hook[ 1 ];
        auto const pairs { holePairs( strutpart ) };
        if( pairs.empty() ) { fail( "part \"" + strutpart.name + R"(" has no pairs of "hole_N" points)" ); }
        data.lugradius = std::sqrt( lugstation * lugstation + lugside * lugside );
        data.lugangle = std::atan2( lugside, lugstation );                   // kąt ucha nad osią rury, widziany z oka
        PlatformChoice best;
        for( auto const station : pairs ) {
            for( std::size_t hole = 0; hole < endpart.holes.size(); ++hole ) {
                auto const stay { number( "stay.length" ) + endpart.holes[ hole ] };
                platformScan( data, { station, stay, static_cast<int>( hole ) }, best );
            }
        }
        if( best.hole < 0 ) { fail( "no position of the platform strut \"" + strutpart.name + "\" lets the stay and the hanging column reach the messenger" ); }
        auto const hanging { unit( data.messenger - best.pose.pivot ) };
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

    void stepTee( std::vector<std::string> const &w ) {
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
        auto const slidemin { namedPoint( strutpart, "slide_min" ) };
        auto const slidemax { namedPoint( strutpart, "slide_max" ) };
        auto const flatmin { namedPoint( strutpart, "slide_horizontal_min" ) };
        auto const flatmax { namedPoint( strutpart, "slide_horizontal_max" ) };
        auto const eye { namedPoint( strutpart, "eye" ) };
        auto const ropez { namedPoint( part( "messenger_clamp" ), "rope" ).z };
        auto const legdir { unit( slidemax - slidemin ) };                 // skośne ramię w układzie części (w -Y i w górę)
        auto const insulator { part( "strut_insulator" ).length };
        auto const topinsulator { part( "stay_insulator" ).length };
        auto const base { legdir * insulator };                             // od zaczepu do zera ukośnika, bryła w spoczynku
        auto const body { base + eye };                                     // od zaczepu do ucha ukośnika
        auto const &barpart { part( "stay" ) };
        auto const joints { barJoints( barpart ) };
        auto const reach { length( body ) };
        auto const alpha { std::atan2( body.z, body.y ) };
        auto const turn { teeTurn( joints, upper.y, topinsulator, mount.y, reach, alpha ) };
        auto const tilt { turn.tilt };
        auto const best { turn.best };
        auto const &joint { turn.joint };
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
        for( auto const &[ pointName, pointYZ ] : strutpart.points ) {
            m_points[ "strut." + pointName ] = strutpin + rotate( base + vec2 { pointYZ.first, pointYZ.second }, tilt );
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

    // pręt poziomy łączy się z uchem ukośnika swoim punktem "eye" (przechylne, 4310) albo jednym z otworów hole_N
    // (nieprzechylne, 4320; otwór z najmniejszym obrotem bryły, bez preferencji - Jan 2026-10-18); punkt pręta leży
    // o -z pod jego osią. Obrót bryły wokół zaczepu dolnego tak, żeby ucho wypadło o długość pręta przed zaczepem górnym
    BarJoints barJoints( cantilever_part const &barpart ) {
        BarJoints joints;
        if( barpart.points.contains( "eye" ) ) { joints.emplace_back( "eye", namedPoint( barpart, "eye" ) ); }
        for( int index = 1; index < 20; ++index ) {
            auto const name { std::format( "hole_{}", index ) };
            if( !barpart.points.contains( name ) ) { break; }
            joints.emplace_back( name, namedPoint( barpart, name ) );
        }
        if( joints.empty() ) { joints.emplace_back( "length", vec2 { -barpart.length, 0.0 } ); }
        return joints;
    }

    void stepTeeBar( std::vector<std::string> const &w ) {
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
        auto const joint { namedPoint( strutpart, w[ 3 ] ) };
        auto const axis { ( strutpart.points.contains( "slide_min" ) && strutpart.points.contains( "slide_max" ) )
            ? unit( namedPoint( strutpart, "slide_max" ) - namedPoint( strutpart, "slide_min" ) ) : unit( joint ) };
        auto const bareye { namedPoint( barpart, "eye" ) };
        auto const flatmin { namedPoint( barpart, "slide_horizontal_min" ) };
        auto const flatmax { namedPoint( barpart, "slide_horizontal_max" ) };
        auto const ropez { namedPoint( part( "messenger_clamp" ), "rope" ).z };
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
        for( auto const &[ pointName, pointYZ ] : strutpart.points ) {
            m_points[ "strut." + pointName ] = strutpin + rotate( base + vec2 { pointYZ.first, pointYZ.second }, tilt );
        }
        // nazwane punkty pręta w układzie wysięgnika: stay.<punkt> (np. stay.hole_1 - uchwyt linki 4230 na końcu pręta)
        for( auto const &[ pointName, pointYZ ] : barpart.points ) {
            m_points[ "stay." + pointName ] = barzero + vec2 { pointYZ.first, pointYZ.second };
        }
        make_line( "strut_insulator", strutpin, rotate( axis, tilt ) );
        make_line( "tee", strutpin + rotate( base, tilt ), rotate( toward_track, tilt ) );
        make_line( "stay", stay, toward_track );
        // zakres przesuwu na ukośniku (węzeł 4360 na 6103): człon "leg" od slide_min do slide_max, położenie "end"
        if( strutpart.points.contains( "slide_min" ) && strutpart.points.contains( "slide_max" ) ) {
            auto const slidemin { namedPoint( strutpart, "slide_min" ) };
            auto const slidemax { namedPoint( strutpart, "slide_max" ) };
            make_line( "leg", strutpin + rotate( base + slidemin, tilt ), rotate( unit( slidemax - slidemin ), tilt ) ).stations[ "end" ] = length( slidemax - slidemin );
        }
        m_result.values[ "strut.drop" ] = mount.z - strutpin.z;
        m_result.values[ "stay_mount.shift" ] = barz - upper.z;
        m_result.values[ "strut.tilt" ] = tilt * 180.0 / std::numbers::pi;
        m_result.values[ "messenger_clamp.slide" ] = slide;
    }

    void stepStretch( std::vector<std::string> const &w ) {
        // część rozciągnięta między dwoma punktami, skalowana wzdłuż swojej osi spoczynkowej
        auto role { w[ 0 ] };
        auto const optional { role[ 0 ] == '?' };
        if( optional ) { role.erase( 0, 1 ); }
        auto const from { point( w[ 1 ] ) };
        auto const to { point( w[ 2 ] ) };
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

    void stepVee( std::vector<std::string> const &w ) {
        // dwie jednakowe części rozciągnięte od punktu From do dwóch punktów po obu stronach punktu To, rozsuniętych
        // wzdłuż toru (X) o +-Spread: linka w kształcie V. Druga część dostaje rolę <rola>_2
        auto role { w[ 0 ] };
        auto const optional { role[ 0 ] == '?' };
        if( optional ) { role.erase( 0, 1 ); }
        auto const from { point( w[ 1 ] ) };
        auto const to { point( w[ 2 ] ) };
        auto const spread { number( w[ 3 ] ) };
        auto const legs { std::sqrt( spread * spread + dot( to - from, to - from ) ) };
        m_result.values[ role + ".span" ] = legs;
        if( optional && false == has_role( role ) ) { return; }
        auto const &stretched { part( role ) };
        for( auto const side : { -1.0, 1.0 } ) {
            std::array const direction { side * spread / legs, ( to.y - from.y ) / legs, ( to.z - from.z ) / legs };
            auto placement { place_3d( side < 0.0 ? role : role + "_2", stretched.name, from, direction, w[ 4 ] ) };
            auto const axis { ( w[ 4 ][ 1 ] == 'y' ? 1 : 2 ) };
            if( stretched.length > 1e-6 ) { placement.scale[ axis ] = legs / stretched.length; }
            for( int across = 0; across < 3; ++across ) { if( across != axis ) { placement.scale[ across ] *= stretched.girth; } }
            put( placement );
        }
    }

    void stepArmropes( std::vector<std::string> const &w ) {
        // liny ramion (105x, 125x, 127x): od punktu From do ucha (holder) każdego postawionego ramienia (rola zaczynająca się od arms,
        // część z punktem holder) - przy parze dwie osobne liny. Linka obrócona o 90 stopni wokół własnej osi względem stretch
        // (płaska strona pionowo). Role: Rope, Rope.2, ...
        auto rope { w[ 0 ] };
        if( rope[ 0 ] == '?' ) { rope.erase( 0, 1 ); }
        if( false == has_role( rope ) ) { return; }
        auto const &cord { part( rope ) };
        auto const from2 { point( w[ 1 ] ) };
        std::array<double, 3> const from { 0.0, from2.y, from2.z };
        auto const arms { placedArms( "holder", true ) };
        for( std::size_t index = 0; index < arms.size(); ++index ) {
            putArmRope( ( index == 0 ? rope : std::format( "{}.{}", rope, index + 1 ) ), cord, from, arms[ index ] );
        }
    }

    // postawione ramiona (rola zaczynająca się od arms) z częścią, która ma punkt Point; armsOnly: tylko części rodzaju "arms"
    std::vector<PlacedArm> placedArms( std::string const &Point, bool const armsOnly ) const {
        std::vector<PlacedArm> arms;
        for( auto const &placed : m_result.parts ) {
            if( placed.role.rfind( "arms", 0 ) != 0 ) { continue; }
            auto const *armpart { m_catalog.part( placed.part ) };
            if( armpart == nullptr || ( armsOnly && armpart->kind != "arms" ) || !armpart->points.contains( Point ) ) { continue; }
            arms.emplace_back( placed, armpart );
        }
        return arms;
    }

    // lina od punktu From do ucha (holder) ramienia Arm
    void putArmRope( std::string_view Role, cantilever_part const &cord, std::array<double, 3> const &from, PlacedArm const &placedArm ) {
        auto const &arm { placedArm.placement };
        auto const *armpart { placedArm.part };
        auto const &[ holdY, holdZ ] { armpart->points.at( "holder" ) };
        auto const foundx { armpart->points_x.find( "holder" ) };
        auto const holdx { foundx != armpart->points_x.end() ? foundx->second : 0.0 };
        std::array<double, 3> to;
        for( int row = 0; row < 3; ++row ) {
            to[ row ] = arm.position[ row ] + arm.rotation[ row * 3 + 0 ] * holdx + arm.rotation[ row * 3 + 1 ] * holdY + arm.rotation[ row * 3 + 2 ] * holdZ;
        }
        std::array d { to[ 0 ] - from[ 0 ], to[ 1 ] - from[ 1 ], to[ 2 ] - from[ 2 ] };
        auto const span { std::sqrt( d[ 0 ] * d[ 0 ] + d[ 1 ] * d[ 1 ] + d[ 2 ] * d[ 2 ] ) };
        if( span < 1e-6 ) { return; }
        for( auto &value : d ) { value /= span; }
        std::array x { 1.0 - d[ 0 ] * d[ 0 ], -d[ 0 ] * d[ 1 ], -d[ 0 ] * d[ 2 ] };
        auto const size { std::sqrt( x[ 0 ] * x[ 0 ] + x[ 1 ] * x[ 1 ] + x[ 2 ] * x[ 2 ] ) };
        for( auto &value : x ) { value /= size; }
        std::array const y { d[ 1 ] * x[ 2 ] - d[ 2 ] * x[ 1 ], d[ 2 ] * x[ 0 ] - d[ 0 ] * x[ 2 ], d[ 0 ] * x[ 1 ] - d[ 1 ] * x[ 0 ] };
        cantilever_placement placement;
        placement.role = Role;
        placement.part = cord.name;
        for( int row = 0; row < 3; ++row ) {
            placement.position[ row ] = from[ row ];
            // obrót o 90 stopni wokół osi linki: X części = dawne Y, Y części = -dawne X
            placement.rotation[ row * 3 + 0 ] = y[ row ];
            placement.rotation[ row * 3 + 1 ] = -x[ row ];
            placement.rotation[ row * 3 + 2 ] = d[ row ];
        }
        if( cord.length > 1e-6 ) { placement.scale[ 2 ] = span / cord.length; }
        placement.scale[ 0 ] *= cord.girth; placement.scale[ 1 ] *= cord.girth;
        m_result.values[ placement.role + ".span" ] = span;
        put( placement );
    }

    void stepArmcords( std::vector<std::string> const &w ) {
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
        auto const arms { placedArms( "cord_nom", false ) };
        if( arms.empty() ) { return; }
        for( std::size_t index = 0; index < arms.size(); ++index ) {
            auto const suffix { std::format( ".{}", index + 1 ) };
            std::array<double, 3> eye;
            putCordClamp( clamprole + suffix, clamp, arms[ index ], eye );
            if( arms.size() == 1 ) { stretchCordPair( cordrole + suffix, cord, eye, to, spread ); }
            else {
                std::array<double, 3> const target { ( eye[ 0 ] < 0.0 ? -spread : spread ), to.y, to.z };
                stretchCord( cordrole + suffix, cord, eye, target );
            }
        }
    }

    // jedno ramię: linka w V do dwóch punktów rozsuniętych wzdłuż toru o +-Spread
    void stretchCordPair( std::string const &Role, cantilever_part const &cord, std::array<double, 3> const &eye, vec2 const &to, double const spread ) {
        for( auto const side : { -1.0, 1.0 } ) {
            std::array<double, 3> const target { side * spread, to.y, to.z };
            stretchCord( Role + ( side < 0.0 ? "" : "_2" ), cord, eye, target );
        }
    }

    // obejma linki na ramieniu Arm w jego punkcie "cord_nom", obrócona jak ramię; Eye: ucho obejmy w układzie wysięgnika
    void putCordClamp( std::string_view Role, cantilever_part const &clamp, PlacedArm const &placedArm, std::array<double, 3> &eye ) {
        auto const &arm { placedArm.placement };
        auto const *armpart { placedArm.part };
        auto const &[ nominalY, nominalZ ] { armpart->points.at( "cord_nom" ) };
        auto const foundx { armpart->points_x.find( "cord_nom" ) };
        std::array<double, 3> at;
        placedPoint( arm, ( foundx != armpart->points_x.end() ? foundx->second : 0.0 ), nominalY, nominalZ, at );
        auto clampplacement { arm };
        clampplacement.role = Role;
        clampplacement.part = clamp.name;
        clampplacement.model.clear();
        std::ranges::fill( clampplacement.scale, 1.0 );
        std::ranges::copy( at, std::begin( clampplacement.position ) );
        put( clampplacement );
        placedPoint( clampplacement, 0.0, 0.0, clamp.eye, eye );
    }

    // linka Cord rozciągnięta w przestrzeni od punktu From do punktu To
    void stretchCord( std::string const &Role, cantilever_part const &cord, std::array<double, 3> const &From, std::array<double, 3> const &To ) {
        std::array d { To[ 0 ] - From[ 0 ], To[ 1 ] - From[ 1 ], To[ 2 ] - From[ 2 ] };
        auto const span { std::sqrt( d[ 0 ] * d[ 0 ] + d[ 1 ] * d[ 1 ] + d[ 2 ] * d[ 2 ] ) };
        if( span < 1e-6 ) { return; }
        for( auto &value : d ) { value /= span; }
        // Z części wzdłuż linki, X części: oś toru bez składowej wzdłuż linki
        std::array x { 1.0 - d[ 0 ] * d[ 0 ], -d[ 0 ] * d[ 1 ], -d[ 0 ] * d[ 2 ] };
        auto const size { std::sqrt( x[ 0 ] * x[ 0 ] + x[ 1 ] * x[ 1 ] + x[ 2 ] * x[ 2 ] ) };
        for( auto &value : x ) { value /= size; }
        std::array const y { d[ 1 ] * x[ 2 ] - d[ 2 ] * x[ 1 ], d[ 2 ] * x[ 0 ] - d[ 0 ] * x[ 2 ], d[ 0 ] * x[ 1 ] - d[ 1 ] * x[ 0 ] };
        cantilever_placement placement;
        placement.role = Role;
        placement.part = cord.name;
        for( int row = 0; row < 3; ++row ) {
            placement.position[ row ] = From[ row ];
            placement.rotation[ row * 3 + 0 ] = x[ row ];
            placement.rotation[ row * 3 + 1 ] = y[ row ];
            placement.rotation[ row * 3 + 2 ] = d[ row ];
        }
        if( cord.length > 1e-6 ) { placement.scale[ 2 ] = span / cord.length; }
        placement.scale[ 0 ] *= cord.girth; placement.scale[ 1 ] *= cord.girth;
        m_result.values[ Role + ".span" ] = span;
        put( placement );
    }

    void stepSetarms( std::vector<std::string> const &w ) {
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
    }

    void stepHangarms( std::vector<std::string> const &w ) {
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
        auto const *hold { findPoint( set, "holder" ) };
        if( hold == nullptr ) { fail( "part \"" + set.name + R"(" has no "holder" point)" ); }
        // punkt zawieszenia względem przewodu, przy którym stoi zestaw (dwie sieci: przewód sieci B przestawiony na "wire")
        vec2 const hang { m_points[ "wire" ].y + side * hold->first, m_points[ "wire" ].z + hold->second };
        // zero wspornika: przesunięte od punktu zawieszenia o ucho głowicy (w głowicy ucho w -Y, po obróceniu w +Y)
        auto offset { 0.0 };
        if( head != nullptr ) {
            auto const *eye { findPoint( *head, "eye" ) };
            if( eye != nullptr ) { offset = -side * eye->first; }
        }
        auto const bracket_y { hang.y + offset };
        auto const seat { holderSeat( tube, w[ 3 ], bracket, { hang, bracket_y, side } ) };
        put_arm_set( setrole, set, flip );
        hangOnHolder( { setrole, headrole, &bracket, head, flip, bracket_y, hang, seat.zero, seat.drop } );
        auto bracketplacement { place( w[ 1 ], bracket.name, seat.zero, seat.sup, toward_support ) };
        turnAround( bracketplacement, flip );
        put( bracketplacement );
        // wspornik musi siedzieć na rurze
        if( auto const *tubepart { has_role( w[ 3 ] ) ? &part( w[ 3 ] ) : nullptr }; tubepart != nullptr && ( seat.along < 0.0 || seat.along > tubepart->length ) ) {
            warn( "arm holder \"" + bracket.name + "\" falls " + to_text( seat.along < 0.0 ? -seat.along : seat.along - tubepart->length ) + " m off the " + w[ 3 ] + " tube" );
        }
    }

    // miejsce wspornika Bracket na rurze członu Tube nad punktem zawieszenia Hang
    HolderSeat holderSeat( line const &tube, std::string const &tubename, cantilever_part const &bracket, HangPoint const &hung ) {
        auto const &hang { hung.hang };
        auto const bracket_y { hung.bracketY };
        auto const side { hung.side };
        HolderSeat seat;
        // punkt na spodzie rury nad tym miejscem
        if( std::abs( tube.direction.y ) < 1e-6 ) { fail( "line \"" + tubename + "\" is vertical, the arm holder can't be placed" ); }
        auto const radius { has_role( tubename ) ? part( tubename ).radius : 0.019 };
        // wspornik siedzi na rurze i przechyla się razem z nią (pochylony wysięg 6115 w 0194, Jan 2026-10-18): oś Y wspornika wzdłuż
        // rury w stronę słupa, Z prostopadle w górę; wspornik ze stałym uchem (bez zwisu i otworów) stawiany tak, żeby ucho wypadło
        // w poziomie punktu zawieszenia. Przy rurze poziomej wszystko jak dawniej
        vec2 const sup { tube.direction.y < 0.0 ? vec2 { -tube.direction.y, -tube.direction.z } : tube.direction };
        vec2 const up { -sup.z, sup.y };
        auto const *fixedeye { ( findPoint( bracket, "slide_min" ) == nullptr && findPoint( bracket, "hole_1" ) == nullptr ) ? findPoint( bracket, "eye" ) : nullptr };
        auto along { ( bracket_y - tube.origin.y ) / tube.direction.y };
        if( fixedeye != nullptr && std::abs( up.y ) > 1e-9 ) {
            along = ( bracket_y - tube.origin.y + up.y * radius - sup.y * side * fixedeye->first - up.y * fixedeye->second ) / tube.direction.y;
        }
        auto const axis { tube.at( along ) };
        vec2 const zero { axis.y - up.y * radius, axis.z - up.z * radius };
        auto drop { zero.z - hang.z };
        // ucho wspornika ze stałym uchem na pochylonej rurze: wysokość ucha liczona po przechyle
        if( fixedeye != nullptr ) { drop = zero.z + up.z * fixedeye->second - fixedeye->second - hang.z; }
        seat.sup = sup;
        seat.zero = zero;
        seat.along = along;
        seat.drop = drop;
        return seat;
    }

    // zestaw na wsporniku: ze zwisem regulowanym płynnie, z otworami albo ze stałym uchem
    void hangOnHolder( ArmHanging const &hanging ) {
        auto const &bracket { *hanging.bracket };
        auto const *slide_min { findPoint( bracket, "slide_min" ) };
        auto const *slide_max { findPoint( bracket, "slide_max" ) };
        if( slide_min != nullptr && slide_max != nullptr ) { hangOnSlide( hanging, -slide_min->second, -slide_max->second ); }
        else if( findPoint( bracket, "hole_1" ) != nullptr ) { hangOnHoles( hanging ); }
        else {
            auto const *eye { findPoint( bracket, "eye" ) };
            if( eye != nullptr && std::abs( hanging.drop + eye->second ) > 0.01 ) {
                warn( "arm holder \"" + bracket.name + "\" holds the arms " + to_text( hanging.drop + eye->second ) + " m off their hanging point" );
            }
        }
    }

    void hangOnSlide( ArmHanging const &hanging, double const low, double const high ) {
        auto const drop { hanging.drop };
        if( drop < low - 1e-3 || drop > high + 1e-3 ) {
            warn( "arm holder \"" + hanging.bracket->name + "\" would need " + to_text( drop ) + " m between the tube and the arms, its range is " + to_text( low ) + "-" + to_text( high ) + " m" );
        }
        m_result.values[ hanging.setRole + ".slide" ] = drop;
        if( hanging.head != nullptr ) { putHead( hanging, hanging.hang.z ); }
    }

    // wspornik z otworami (4290): głowica w otworze najbliższym punktowi zawieszenia
    void hangOnHoles( ArmHanging const &hanging ) {
        auto const &bracket { *hanging.bracket };
        auto const drop { hanging.drop };
        std::pair<double, double> const *best { nullptr };
        std::string bestname;
        for( int hole = 1; hole < 20; ++hole ) {
            auto const name { std::format( "hole_{}", hole ) };
            auto const *found { findPoint( bracket, name.c_str() ) };
            if( found == nullptr ) { break; }
            if( best == nullptr || std::abs( drop + found->second ) < std::abs( drop + best->second ) ) { best = found; bestname = name; }
        }
        if( std::abs( drop + best->second ) > 0.01 ) {
            warn( "no hole of arm holder \"" + bracket.name + "\" fits the arms, " + bestname + " is " + to_text( drop + best->second ) + " m off their hanging point" );
        }
        m_result.values[ hanging.setRole + ".hole" ] = std::stod( bestname.substr( 5 ) );
        if( hanging.head != nullptr ) { putHead( hanging, hanging.zero.z + best->second ); }
    }

    // głowica wspornika na wysokości Z
    void putHead( ArmHanging const &hanging, double const z ) {
        auto headplacement { place( hanging.headRole, hanging.head->name, vec2 { hanging.bracketY, z }, toward_support, toward_support ) };
        turnAround( headplacement, hanging.flip );
        put( headplacement );
    }

    void stepRegistration( std::vector<std::string> const & ) {
        // ramiona odciągowe: stałe położenie względem przewodów jezdnych
        if( m_registration == nullptr ) { fail( "unknown registration \"" + m_scheme.registration + "\"" ); }
        for( auto const &item : m_registration->items ) {
            cantilever_placement placement;
            placement.role = "registration";
            placement.part = item.part;
            std::ranges::copy( item.position, std::begin( placement.position ) );
            std::ranges::copy( item.rotation, std::begin( placement.rotation ) );
            m_result.parts.push_back( placement );
        }
    }

    void execute( cantilever_step const &Step ) {
        using Handler = void ( assembler::* )( std::vector<std::string> const & );
        static std::map<std::string, Handler, std::less<>> const handlers {
            { "point", &assembler::stepPoint }, { "shift", &assembler::stepShift }, { "side", &assembler::stepSide }, { "line", &assembler::stepLine },
            { "hang", &assembler::stepHang }, { "hangat", &assembler::stepHangat }, { "hangto", &assembler::stepHangto }, { "tangent", &assembler::stepTangent },
            { "level", &assembler::stepLevel }, { "across", &assembler::stepAcross }, { "project", &assembler::stepProject }, { "limit", &assembler::stepLimit },
            { "export", &assembler::stepExport }, { "atleast", &assembler::stepAtleast }, { "window", &assembler::stepWindow }, { "anchor", &assembler::stepAnchor },
            { "chain", &assembler::stepChain }, { "place", &assembler::stepPlace }, { "roll", &assembler::stepRoll }, { "flip", &assembler::stepFlip },
            { "snap", &assembler::stepSnap }, { "platform", &assembler::stepPlatform }, { "tee", &assembler::stepTee }, { "tee_bar", &assembler::stepTeeBar },
            { "stretch", &assembler::stepStretch }, { "vee", &assembler::stepVee }, { "armropes", &assembler::stepArmropes }, { "armcords", &assembler::stepArmcords },
            { "setarms", &assembler::stepSetarms }, { "hangarms", &assembler::stepHangarms }, { "registration", &assembler::stepRegistration } };
        auto const handler { handlers.find( Step.op ) };
        if( handler == handlers.end() ) { fail( "unknown assembly step \"" + Step.op + "\"" ); }
        ( this->*handler->second )( Step.words );
    }

    cantilever_catalog const &m_catalog;
    cantilever_scheme const &m_scheme;
    cantilever_input const &m_input;
    cantilever_registration const *m_registration;
    cantilever_result &m_result;
    std::string m_label;
    std::map<std::string, vec2, std::less<>> m_points;
    std::map<std::string, line, std::less<>> m_lines;

public:
    // kierunek członu, gdy istnieje (do wyników zgodnych z dawnym solverem)
    bool line_direction( std::string const &Name, vec2 &Direction ) const {
        auto const lookup { m_lines.find( Name ) };
        if( lookup == m_lines.end() ) { return false; }
        Direction = lookup->second.direction;
        return true;
    }
};

} // namespace

namespace {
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
bool solve_on_pole_once( cantilever_catalog const &Catalog, cantilever_scheme const &Scheme, cantilever_pole const &Pole,
    double const Distance, double const RailHead, cantilever_point const &Messenger, std::map<std::string, std::string, std::less<>> const &Overrides,
    std::map<std::string, cantilever_point, std::less<>> const &Points, cantilever_umbrella const &Umbrella, cantilever_result &Result );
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
        return solve_on_pole_once( Catalog, scheme, Pole, Distance, RailHead, Messenger, Overrides, points, Umbrella, Attempt ); } );
}

namespace {
// jeden wysięgnik stawiany na słupie: mocowania, konsole, słup z fundamentem, uwagi i wysokości mocowań do wyniku
class PoleSide {
public:
    PoleSide( cantilever_catalog const &Catalog, cantilever_scheme const &Scheme, cantilever_pole const &Pole, double const Distance, double const RailHead,
        cantilever_umbrella const &Umbrella, cantilever_result &Result )
        : catalog( Catalog ), scheme( Scheme ), pole( Pole ), distance( Distance ), railHead( RailHead ), umbrella( Umbrella ), result( Result ),
          label( std::format( "{}-{} on pole \"{}\"", Scheme.card, Scheme.execution, Pole.name ) ),
          steadyOnly( !Scheme.roles.contains( "strut" ) && !Scheme.roles.contains( "stay" ) ),
          // oś słupa wzdłuż toru: przy wysięgnikach rozstawionych przesunięta od płaszczyzny wysięgnika
          poleX( Umbrella.spread ? Umbrella.console_x : 0.0 ) {}

    bool solve( cantilever_point const &Messenger, std::map<std::string, std::string, std::less<>> const &Overrides, std::map<std::string, cantilever_point, std::less<>> const &Points ) {
        if( false == findConsoles() ) { return false; }
        auto const *strut { mountPart( onConsole( pole.strut ), "strut" ) };
        auto const *stay { mountPart( onConsole( pole.stay ), "stay" ) };
        auto const *steady { scheme.steady_mounted ? mountPart( onConsole( pole.steady ), "steady arm" ) : nullptr };
        if( strut == nullptr || stay == nullptr || ( scheme.steady_mounted && steady == nullptr ) ) { return false; }
        putPole();
        Mounts mounts { *strut, *stay, Messenger.z - scheme.height };
        auto const raise { mounts.raise };
        mounts.staybolts = scheme.mount_stay + raise - stay->attach_z();
        if( pole.mount_max != 0.0 && mounts.staybolts - railHead > pole.mount_max ) {
            notes.push_back( "the stay mount was lowered to the highest mount position of the pole (" + to_text( pole.mount_max ) + " m above the rail head)" );
            mounts.staybolts = railHead + pole.mount_max;
        }
        if( stayAtOrBelowStrut( mounts ) ) {
            for( auto const &note : notes ) { result.warnings.push_back( "cantilever " + label + ": " + note ); }
            return fail( "the pole is too short: the stay mount would have to be " + to_text( scheme.mount_stay + raise - stay->attach_z() - railHead ) + " m above the rail head, the pole allows "
                + to_text( pole.mount_max ) + " m, which puts the stay at or below the strut; the cantilever isn't assembled" );
        }
        cantilever_input input;
        input.messenger = Messenger;
        input.overrides = Overrides;
        input.points = Points;
        mounts.stayeye = fix( "stay", *stay, mounts.staybolts );
        input.strut_mount = fix( "strut", *strut, scheme.mount_strut + ( scheme.steady_mounted ? raise : 0.0 ) - strut->attach_z() );
        if( steady != nullptr ) { input.steady_mount = fix( "steady", *steady, scheme.mount_steady - steady->attach_z() ); }
        noteLowMounts();
        mounts.shackleLength = shackleLength( Overrides );
        return finish( assemble( input, mounts ) );
    }

private:
    // mocowania ukośnika i odciągu, wysokość osi śrub mocowania odciągu i zaczep jego izolatora: to, za czym idzie składanie
    struct Mounts {
        cantilever_mount const &strut;
        cantilever_mount const &stay;
        double raise { 0.0 };
        double staybolts { 0.0 };
        cantilever_point stayeye {};
        double shackleLength { 0.0 };
    };

    bool fail( std::string const &Reason ) { result.warnings.push_back( "cantilever " + label + ": " + Reason ); return false; }

    cantilever_mount const *mountPart( std::string const &Name, char const *Use ) {
        if( Name.empty() ) { fail( std::string( "the pole has no " ) + Use + " mount" ); return nullptr; }
        auto const *mount { catalog.mount( Name ) };
        if( mount == nullptr ) { fail( std::string( Use ) + " mount \"" + Name + "\" isn't in the catalogue" ); }
        return mount;
    }

    // wysięgniki rozstawione: mocowania -06 tej samej karty (4610-06, 4620-06, 4630-06) na konsoli słupa (4890); rozstawione
    // wysięgi pomocnicze (0167, bez ukośnika i odciągu) na belce 4690 (steady_console, karta 33-0519), gdy słup ją ma
    std::string onConsole( std::string const &Name ) const {
        if( false == umbrella.spread || Name.empty() ) { return Name; }
        return Name.substr( 0, Name.find( '-' ) ) + "-06";
    }

    // konsole wysięgników rozstawionych, po jednej na rolę mocowania; false, gdy słup nie ma konsoli
    bool findConsoles() {
        if( false == umbrella.spread ) { return true; }
        for( auto const *role : { "stay", "strut", "steady" } ) {
            if( ( std::string( role ) != "steady" && steadyOnly ) || ( std::string( role ) == "steady" && false == scheme.steady_mounted ) ) { continue; }
            // sam wysięg pomocniczy (0167) na belce 4690; wysięg wysięgnika trzyzaczepowego na tej samej konsoli 4890, co reszta
            auto const &name { steadyOnly && false == pole.steady_console.empty() ? pole.steady_console : pole.console };
            auto const *found { name.empty() ? nullptr : catalog.mount( name ) };
            if( found == nullptr || false == found->console ) {
                return fail( name.empty() ? R"(the pole has no console for spread cantilevers ("console" / "steady_console" in its entry))" : "console \"" + name + "\" isn't in the catalogue as a console" );
            }
            consoles[ role ] = found;
        }
        return true;
    }

    void add( std::string_view Role, std::string_view Part, std::string_view Model, double const Y, double const Z, double const X = 0.0 ) {
        cantilever_placement placement;
        placement.role = Role;
        placement.part = Part;
        placement.model = Model;
        placement.position[ 0 ] = X;
        placement.position[ 1 ] = Y;
        placement.position[ 2 ] = Z;
        poleParts.push_back( placement );
    }

    // mocowanie z osią śrub na wysokości Bolts; zwraca punkt zaczepu izolatora
    cantilever_point fix( std::string const &Role, cantilever_mount const &Mount, double Bolts ) {
        // parasol: mocowanie dwustronne na wspólnej wysokości, bez tyłu; po stronie z nakrętkami jego połówka "twin"
        auto const shared { umbrella.shared.find( Role ) };
        auto const twin { false == umbrella.spread && shared != umbrella.shared.end() && false == Mount.twin.empty() };
        if( twin || ( umbrella.spread && shared != umbrella.shared.end() ) ) { Bolts = railHead + shared->second; }
        auto const height { Bolts - railHead };
        heights[ Role ] = height;
        if( height > pole.top ) { notes.push_back( Role + " mount " + to_text( height - pole.top ) + " m above the top of the pole" ); }
        auto const depth { pole.depth( height ) };
        auto face { distance - 0.5 * depth };
        auto const found { consoles.find( Role ) };
        auto const *console { found != consoles.end() ? found->second : nullptr };
        if( console != nullptr ) {
            // konsola na słupie (jedna na rolę, stawia ją jedna strona), mocowanie na jej punkcie, bliżej toru o jej grubość
            putConsole( Role, *console, face, depth, Bolts );
            face += console->console_face;
        }
        add( Role + "_mount", ( twin && umbrella.nuts.contains( Role ) ) ? Mount.twin : Mount.name, "", face, Bolts );
        if( false == twin && console == nullptr && false == Mount.back.empty() ) { add( Role + "_back", Mount.back, "", face + depth, Bolts ); }
        if( false == Mount.hinge.empty() ) { add( Role + "_hinge", Mount.hinge, "", face + Mount.point[ 0 ], Bolts + Mount.point[ 1 ] ); }
        if( false == Mount.rod.empty() ) { add( Role + "_rod", Mount.rod, "", face + Mount.point[ 0 ], Bolts + Mount.point[ 1 ] ); }
        return cantilever_point { face + Mount.attach_y(), Bolts + Mount.attach_z() };
    }

    void putConsole( std::string const &Role, cantilever_mount const &console, double const face, double const depth, double const Bolts ) {
        if( umbrella.console_parts ) {
            add( Role + "_console", console.name, "", face, Bolts, poleX );
            if( false == console.back.empty() ) { add( Role + "_console_back", console.back, "", face + depth, Bolts, poleX ); }
        }
    }

    // słup bramki stawia bramka
    void putPole() {
        if( umbrella.pole && false == pole.gantry ) {
            add( "pole", pole.name, pole.model, distance, railHead, poleX );
            if( pole.turn != 0.0 ) {
                // model obrócony wokół pionu (zwis na bramce: profil szerszym bokiem wzdłuż toru)
                auto const angle { pole.turn * std::numbers::pi / 180.0 };
                auto const c { std::cos( angle ) };
                auto const s { std::sin( angle ) };
                std::array const turned { c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0 };
                std::ranges::copy( turned, poleParts.back().rotation.begin() );
            }
            // fundament ma to samo zero co słup (oś słupa na wysokości główki szyny)
            if( false == pole.foundation.empty() ) { add( "foundation", pole.name + "_foundation", pole.foundation, distance, railHead, poleX ); }
        }
    }

    // odciąg z góry (zaczep odciągu nad zaczepem ukośnika w schemacie), który po ścięciu do mount_max wypadłby na wysokości
    // dolnego zaczepu albo niżej: konstrukcja wyszłaby odwrócona (101x na słupie 1701 - Jan 2026-10-15), więc nie składamy
    bool stayAtOrBelowStrut( Mounts const &mounts ) const {
        auto const strutbolts { scheme.mount_strut + ( scheme.steady_mounted ? mounts.raise : 0.0 ) - mounts.strut.attach_z() };
        auto const designgap { ( scheme.mount_stay + mounts.raise - mounts.stay.attach_z() ) - strutbolts };
        return designgap > 0.3 && mounts.staybolts - strutbolts < 0.5 * designgap;
    }

    // zwis na bramce: mocowania nie mogą zejść poniżej jego końca
    void noteLowMounts() {
        if( pole.has_mount_min ) {
            for( auto const &[ mountRole, mountHeight ] : heights ) {
                if( mountHeight < pole.mount_min - 1e-6 ) { notes.push_back( mountRole + " mount " + to_text( pole.mount_min - mountHeight ) + " m below the lowest mount position of the pole" ); }
            }
        }
    }

    // szekla odciągu wisi na uchu mocowania, a izolator na szekli: zaczep izolatora leży o długość szekli dalej wzdłuż odciągu,
    // którego kierunek zależy od złożenia, więc dwa przebiegi
    double shackleLength( std::map<std::string, std::string, std::less<>> const &Overrides ) const {
        std::string shacklename;
        if( Overrides.contains( "stay_shackle" ) ) { shacklename = Overrides.at( "stay_shackle" ); }
        else if( scheme.roles.contains( "stay_shackle" ) ) { shacklename = scheme.roles.at( "stay_shackle" ); }
        auto const *shackle { shacklename.empty() ? nullptr : catalog.part( shacklename ) };
        return shackle != nullptr ? shackle->length : 0.0;
    }

    bool assemble( cantilever_input &input, Mounts &mounts ) {
        input.stay_mount = { mounts.stayeye.y - mounts.shackleLength, mounts.stayeye.z };
        auto solved { solve_cantilever( catalog, scheme, input, result ) };
        solved = followStayShift( input, mounts, solved );
        solved = followStrutDrop( input, mounts, solved );
        return followShackle( input, mounts, solved );
    }

    // zaczep odciągu przesunięty przez sposób składania (krok anchor): mocowanie na słupie idzie za nim
    bool followStayShift( cantilever_input &input, Mounts &mounts, bool const solved ) {
        if( auto const shifted { result.values.find( "stay_mount.shift" ) }; solved && shifted != result.values.end() && std::abs( shifted->second ) > 1e-4 ) {
            auto const shift { shifted->second };
            std::erase_if( poleParts, []( cantilever_placement const &Placement ) { return Placement.role.compare( 0, 5, "stay_" ) == 0; } );
            mounts.staybolts += shift;
            if( pole.mount_max != 0.0 && mounts.staybolts - railHead > pole.mount_max + 1e-6 ) {
                notes.push_back( "the stay mount needs to be " + to_text( mounts.staybolts - railHead - pole.mount_max ) + " m above the highest mount position of the pole" );
            }
            mounts.stayeye = fix( "stay", mounts.stay, mounts.staybolts );
            input.stay_mount = { mounts.stayeye.y - mounts.shackleLength, mounts.stayeye.z };
            return solve_cantilever( catalog, scheme, input, result );
        }
        return solved;
    }

    // zaczep ukośnika obniżony przez sposób składania (krok platform): mocowanie na słupie idzie za nim
    bool followStrutDrop( cantilever_input &input, Mounts const &mounts, bool const solved ) {
        if( auto const dropped { result.values.find( "strut.drop" ) }; solved && dropped != result.values.end() && std::abs( dropped->second ) > 1e-4 ) {
            auto const drop { dropped->second };
            std::erase_if( poleParts, []( cantilever_placement const &Placement ) { return Placement.role.compare( 0, 6, "strut_" ) == 0; } );
            input.strut_mount = fix( "strut", mounts.strut, scheme.mount_strut + ( scheme.steady_mounted ? mounts.raise : 0.0 ) - mounts.strut.attach_z() - drop );
            return solve_cantilever( catalog, scheme, input, result );
        }
        return solved;
    }

    bool followShackle( cantilever_input &input, Mounts const &mounts, bool const solved ) {
        if( solved && mounts.shackleLength > 0.0 ) {
            auto const *insulator { result.find( "stay_insulator" ) };
            if( insulator == nullptr ) { insulator = result.find( "stay" ); }   // odciąg bez izolatora (peronowe): cięgno wprost na szekli
            if( insulator != nullptr ) {
                // kierunek odciągu do toru to -Y części
                input.stay_mount = { mounts.stayeye.y - insulator->rotation[ 4 ] * mounts.shackleLength, mounts.stayeye.z - insulator->rotation[ 7 ] * mounts.shackleLength };
                return solve_cantilever( catalog, scheme, input, result );
            }
        }
        return solved;
    }

    bool finish( bool const solved ) {
        for( auto const &note : notes ) { result.warnings.push_back( "cantilever " + label + ": " + note ); }
        for( auto const &[ mountRole, mountHeight ] : heights ) { result.values[ "mount." + mountRole ] = mountHeight; }
        if( false == solved ) { return false; }
        // wysięgnik pomocniczy bez ukośnika i odciągu (0167, 0169 - tylko zaczep na wysokości przewodu): bez ich mocowań na słupie
        if( !scheme.roles.contains( "strut" ) && !scheme.roles.contains( "stay" ) ) {
            std::erase_if( poleParts, []( cantilever_placement const &Placement ) {
                return Placement.role.compare( 0, 6, "strut_" ) == 0 || Placement.role.compare( 0, 5, "stay_" ) == 0; } );
            result.values.erase( "mount.stay" );
            result.values.erase( "mount.strut" );
        }
        result.parts.insert( result.parts.end(), poleParts.begin(), poleParts.end() );
        return true;
    }

    cantilever_catalog const &catalog;
    cantilever_scheme const &scheme;
    cantilever_pole const &pole;
    double distance;
    double railHead;
    cantilever_umbrella const &umbrella;
    cantilever_result &result;
    std::string label;
    bool steadyOnly;
    double poleX;
    std::map<std::string, cantilever_mount const *, std::less<>> consoles;
    std::vector<cantilever_placement> poleParts;
    std::vector<std::string> notes;
    std::map<std::string, double, std::less<>> heights;
};

bool solve_on_pole_once( cantilever_catalog const &Catalog, cantilever_scheme const &Scheme, cantilever_pole const &Pole,
    double const Distance, double const RailHead, cantilever_point const &Messenger, std::map<std::string, std::string, std::less<>> const &Overrides,
    std::map<std::string, cantilever_point, std::less<>> const &Points, cantilever_umbrella const &Umbrella, cantilever_result &Result ) {

    Result = cantilever_result();
    PoleSide side { Catalog, Scheme, Pole, Distance, RailHead, Umbrella, Result };
    return side.solve( Messenger, Overrides, Points );
}
} // namespace

} // namespace catenary
