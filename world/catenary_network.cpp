#include "world/catenary_network.h"

#include <format>
#include <numbers>
#include <algorithm>
#include <array>
#include <map>
#include <cmath>
#include <fstream>
#include <functional>
#include <iterator>
#include <locale>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace catenary {

namespace {

constexpr double dan { 10.0 }; // naciągi w plikach są w daN, jak w katalogu

std::string trim( std::string_view Text ) {
    auto const first { Text.find_first_not_of( " \t\r\n" ) };
    if( first == std::string::npos ) { return {}; }
    auto const last { Text.find_last_not_of( " \t\r\n" ) };
    return std::string( Text.substr( first, last - first + 1 ) );
}

std::string strip_comment( std::string const &Line ) {
    auto const comment { Line.find( "//" ) };
    return comment == std::string::npos ? Line : Line.substr( 0, comment );
}

bool to_number( std::string const &Text, double &Value ) {
    std::istringstream stream { Text };
    stream.imbue( std::locale::classic() );
    stream >> Value;
    return false == stream.fail();
}

std::vector<double> to_numbers( std::string const &Text ) {
    std::vector<double> values;
    std::istringstream stream { Text };
    stream.imbue( std::locale::classic() );
    double value;
    while( stream >> value ) { values.push_back( value ); }
    return values;
}

// odstępy z reguły: odstęp skrajny przy podwieszeniach, środek podzielony równo na odcinki nie dłuższe od Maxgap
std::vector<double> rule_gaps( double const Length, double Endgap, double Maxgap ) {
    Endgap = std::max( Endgap, 0.5 );
    Maxgap = std::max( Maxgap, 1.0 );
    if( Length <= 2.0 * Endgap + 0.5 ) { return { 0.5 * Length, 0.5 * Length }; } // jeden wieszak w środku
    auto const inner { Length - 2.0 * Endgap };
    auto const count { std::max( 1, static_cast<int>( std::ceil( inner / Maxgap - 1e-9 ) ) ) };
    std::vector<double> gaps;
    gaps.push_back( Endgap );
    gaps.insert( gaps.end(), static_cast<std::size_t>( count ), inner / count );
    gaps.push_back( Endgap );
    return gaps;
}

// odstępy wieszaków dopasowane do rozpiętości przęsła: dobrane do innej rozpiętości (podwieszenie przesunięte po ich doborze)
// rozciągnięte albo ściśnięte w tej samej proporcji - inaczej solver ich nie przyjmuje i przęsło rysuje się bez wieszaków
std::vector<double> fitted_gaps( std::vector<double> Gaps, double const Length ) {
    auto const sum { std::accumulate( Gaps.begin(), Gaps.end(), 0.0 ) };
    if( Gaps.size() < 2 || sum <= 0.0 || std::abs( sum - Length ) <= 0.01 ) { return Gaps; }
    for( auto &gap : Gaps ) { gap *= Length / sum; }
    return Gaps;
}

} // namespace

type_registry &types() {
    static type_registry registry;
    return registry;
}

void type_registry::directory( std::string_view Path ) {
    std::scoped_lock lock { m_mutex };
    m_directory = Path;
    if( false == m_directory.empty() && m_directory.back() != '/' && m_directory.back() != '\\' ) { m_directory += '/'; }
}

void type_registry::report( std::string const &Message ) {
    if( m_reported[ Message ] ) { return; }
    m_reported[ Message ] = true;
    if( on_error ) { on_error( Message ); }
}

void type_registry::load_tables() {
    if( m_tablesloaded ) { return; }
    m_tablesloaded = true;
    auto const filename { m_directory + "traction_tables.txt" };
    std::ifstream file { filename };
    if( !file ) {
        report( "Catenary: can't open file \"" + filename + "\", hanger spacing and wire data unavailable" );
        return;
    }
    std::string line;
    int linenumber { 0 };
    while( std::getline( file, line ) ) {
        ++linenumber;
        line = trim( strip_comment( line ) );
        if( line.empty() || line[ 0 ] == '#' ) { continue; }
        std::istringstream stream { line };
        stream.imbue( std::locale::classic() );
        std::string kind;
        std::string key;
        stream >> kind >> key;
        if( kind == "wire" ) {
            double mass { 0.0 };
            double diameter { 0.0 };
            stream >> mass >> diameter;
            if( stream.fail() || mass <= 0.0 ) { report( std::format( "Catenary: bad wire entry in \"{}\" (line {})", filename, linenumber ) ); continue; }
            // dalej opcjonalnie: przekrój mm² i moduł sprężystości GPa
            double area { 0.0 };
            double modulus { 0.0 };
            if( stream >> area ) { stream >> modulus; }
            m_wires[ key ] = { mass, diameter * 0.001, std::max( 0.0, area ) * 1e-6, std::max( 0.0, modulus ) * 1e9 };
        }
        else if( kind == "spacing" ) {
            int span { 0 };
            stream >> span;
            std::vector<double> gaps;
            double gap;
            while( stream >> gap ) { gaps.push_back( gap ); }
            if( auto const sum { std::accumulate( gaps.begin(), gaps.end(), 0.0 ) }; span <= 0 || gaps.size() < 2 || std::abs( sum - span ) > 0.01 ) {
                report( std::format( "Catenary: bad spacing entry in \"{}\" (line {}), gaps don't add up to the span length", filename, linenumber ) );
                continue;
            }
            m_spacing[ key ][ span ] = gaps;
        }
        // pozostałe wiersze (np. "length" z tablic wzorcowych) nie są potrzebne w symulatorze
    }
}

namespace {

// typ sieci z wpisów jego pliku
class type_reader {
public:
    using wire_map = std::map<std::string, wire_data, std::less<>>;
    using spacing_map = std::map<std::string, std::map<int, std::vector<double>>, std::less<>>;

    type_reader( std::istream &File, wire_map const &Wires, spacing_map const &Spacing, std::function<void( std::string const & )> Warn, network_definition &Definition )
        : wires( Wires ), spacing( Spacing ), warn( std::move( Warn ) ), definition( Definition ), type( Definition.type ) {
        std::string line;
        while( std::getline( File, line ) ) {
            line = strip_comment( line );
            auto const colon { line.find( ':' ) };
            if( colon == std::string::npos ) { continue; } // nawiasy, puste wiersze
            values[ trim( std::string_view( line ).substr( 0, colon ) ) ] = trim( std::string_view( line ).substr( colon + 1 ) );
        }
    }
    // false, gdy typ jest niekompletny albo błędny
    bool read() {
        double value { 0.0 };
        if( number( "traction_code", value, false ) ) { type.code = static_cast<int>( value ); }
        if( number( "contact_wire_num", value, true ) ) { type.contact_count = static_cast<int>( value ); }
        if( number( "catenary_wire_num", value, true ) ) { type.messenger_count = static_cast<int>( value ); }
        if( wire( "contact_wire", definition.contact_wire, true ) ) { type.contact_mass = definition.contact_wire.mass; }
        if( wire( "catenary_wire", definition.messenger_wire, true ) ) { type.messenger_mass = definition.messenger_wire.mass; }
        read_messenger_metal();
        if( number( "catenary_tension", value, true ) ) { type.messenger_tension = value * dan; }
        number( "contact_wire_spacing", definition.contact_spacing, false );
        number( "catenary_stack", type.messenger_stack, false );
        number( "hanger_mass", type.hanger_mass, false );
        number( "height", type.structure_height, true );
        number( "y_hanger_correction", type.y_hanger_drop, false );
        number( "y_junction_drop", type.y_junction_drop, false );
        number( "y_plan_offset", definition.y_plan_offset, false );
        if( number( "contact_tension", value, false ) ) { type.contact_tension = value * dan; }
        read_hanger_wire();
        read_y();
        read_hanger_table();
        if( good ) { check_ranges(); }
        return good;
    }

private:
    void fail( std::string const &Reason ) {
        warn( Reason );
        good = false;
    }
    // zły zapis wpisu wymaganego psuje typ; opcjonalnego jest zgłaszany, a typ zostaje z wartością domyślną
    bool number( char const *Key, double &Value, bool const Required ) {
        auto const lookup { values.find( Key ) };
        if( lookup == values.end() || lookup->second.empty() ) {
            if( Required ) { fail( std::string( "missing entry \"" ) + Key + "\"" ); }
            return false;
        }
        if( double read { 0.0 }; to_number( lookup->second, read ) ) { Value = read; return true; }
        if( Required ) { fail( std::string( "entry \"" ) + Key + "\" is not a number" ); }
        else { warn( std::string( "entry \"" ) + Key + "\" is not a number, it is left out" ); }
        return false;
    }
    bool wire( char const *Key, wire_data &Wire, bool const Required ) {
        auto const lookup { values.find( Key ) };
        if( lookup == values.end() || lookup->second.empty() ) {
            if( Required ) { fail( std::string( "missing entry \"" ) + Key + "\"" ); }
            return false;
        }
        auto const data { wires.find( lookup->second ) };
        if( data == wires.end() ) { fail( "wire \"" + lookup->second + "\" isn't listed in traction_tables.txt" ); return false; }
        Wire = data->second;
        return true;
    }
    void read_messenger_metal() {
        auto const metal { values.find( "catenary_wire_metal" ) };
        if( metal == values.end() ) { return; }
        if( metal->second == "steel" ) { definition.messenger_metal = rope_metal::steel; }
        else if( metal->second == "bronze" ) { definition.messenger_metal = rope_metal::bronze; }
        else if( metal->second != "copper" ) { fail( "entry \"catenary_wire_metal\" has to be copper, steel or bronze" ); }
    }
    // linka wieszaków: domyślnie L10, jak na kartach wieszaków; nieznana jest zgłaszana i zostaje L10
    void read_hanger_wire() {
        auto const lookup { values.find( "hanger_wire" ) };
        auto const name { lookup != values.end() && false == lookup->second.empty() ? lookup->second : std::string( "L10" ) };
        auto data { wires.find( name ) };
        if( data == wires.end() ) {
            warn( "hanger wire \"" + name + "\" isn't listed in traction_tables.txt, " + ( name != "L10" ? "L10 is used" : "the hangers have no wire data" ) );
            data = wires.find( "L10" );
        }
        if( data != wires.end() ) { definition.hanger_wire = data->second; }
    }
    void read_y() {
        double value { 0.0 };
        if( false == ( number( "y_tension", value, false ) && value > 0.0 ) ) { return; }
        type.y_tension = value * dan;
        if( wire( "y_wire", definition.y_wire, true ) ) { type.y_mass = definition.y_wire.mass; }
        // pary: najmniejsza rozpiętość, długość Y; zapisane malejąco wg rozpiętości
        auto const lookup { values.find( "y_length" ) };
        auto const pairs { lookup != values.end() ? to_numbers( lookup->second ) : std::vector<double>{} };
        if( pairs.empty() || pairs.size() % 2 != 0 ) { fail( "entry \"y_length\" needs pairs of numbers: minimum span and Y length" ); }
        for( std::size_t index = 0; index + 1 < pairs.size(); index += 2 ) { type.y_length_by_span.emplace_back( pairs[ index ], pairs[ index + 1 ] ); }
        std::ranges::sort( type.y_length_by_span, []( auto const &Left, auto const &Right ) { return Left.first > Right.first; } );
        if( type.y_tension >= type.messenger_tension ) { fail( R"("y_tension" has to be lower than "catenary_tension")" ); }
    }
    void read_hanger_table() {
        auto const lookup { values.find( "hanger_table" ) };
        if( lookup == values.end() || lookup->second.empty() ) {
            fail( "missing entry \"hanger_table\"" );
            return;
        }
        definition.hanger_table = lookup->second;
        if( !spacing.contains( definition.hanger_table ) ) { fail( "hanger table \"" + definition.hanger_table + "\" isn't listed in traction_tables.txt" ); }
    }
    void check_ranges() {
        if( type.contact_count < 1 || type.contact_count > 2 ) { fail( "\"contact_wire_num\" has to be 1 or 2" ); }
        if( type.messenger_count < 1 || type.messenger_count > 2 ) { fail( "\"catenary_wire_num\" has to be 1 or 2" ); }
        if( type.messenger_tension <= 0.0 ) { fail( "\"catenary_tension\" has to be greater than zero" ); }
    }

    std::map<std::string, std::string, std::less<>> values;
    wire_map const &wires;
    spacing_map const &spacing;
    std::function<void( std::string const & )> warn;
    network_definition &definition;
    network_type &type;
    bool good { true };
};

} // namespace

std::unique_ptr<network_definition> type_registry::load_type( std::string const &Symbol ) {
    auto const filename { m_directory + "traction_" + Symbol + ".txt" };
    std::ifstream file { filename };
    if( !file ) {
        report( "Catenary: unknown network type \"" + Symbol + "\", can't open file \"" + filename + "\"" );
        return nullptr;
    }
    auto definition { std::make_unique<network_definition>() };
    definition->type.symbol = Symbol;
    auto const warn = [ this, &Symbol, &filename ]( std::string const &Reason ) { report( "Catenary: network type \"" + Symbol + "\" (file \"" + filename + "\"): " + Reason ); };
    if( type_reader reader { file, m_wires, m_spacing, warn, *definition }; false == reader.read() ) { return nullptr; }
    return definition;
}

network_definition const *type_registry::find( std::string const &Symbol ) {
    std::scoped_lock lock { m_mutex };
    if( auto const lookup { m_types.find( Symbol ) }; lookup != m_types.end() ) { return lookup->second.get(); }
    load_tables();
    auto &slot { m_types[ Symbol ] };
    slot = load_type( Symbol );
    return slot.get();
}

std::vector<double> type_registry::hanger_gaps( std::string const &Table, double const Length ) {
    std::scoped_lock lock { m_mutex };
    load_tables();
    auto const table { m_spacing.find( Table ) };
    if( table == m_spacing.end() || table->second.empty() ) { return rule_gaps( Length, 2.0, 4.0 ); }
    auto const &rows { table->second };
    auto const span { static_cast<int>( std::lround( Length ) ) };
    auto const row { rows.find( span ) };
    if( row == rows.end() ) {
        // rozpiętość spoza tablicy: reguła oparta na najbliższym wierszu
        auto nearest { rows.lower_bound( span ) };
        if( nearest == rows.end() ) { --nearest; }
        else if( nearest != rows.begin() ) {
            auto const previous { std::prev( nearest ) };
            if( span - previous->first < nearest->first - span ) { nearest = previous; }
        }
        auto const &gaps { nearest->second };
        return rule_gaps( Length, gaps.front(), *std::ranges::max_element( gaps ) );
    }
    auto gaps { row->second };
    // różnicę do rozpiętości całkowitej przejmują po równo największe (środkowe) odstępy
    auto const difference { Length - std::accumulate( gaps.begin(), gaps.end(), 0.0 ) };
    auto const largest { *std::ranges::max_element( gaps ) };
    auto const count { std::ranges::count_if( gaps, [ & ]( double const Gap ) { return std::abs( Gap - largest ) < 1e-6; } ) };
    for( auto &gap : gaps ) {
        if( std::abs( gap - largest ) < 1e-6 ) { gap += difference / static_cast<double>( count ); }
    }
    return gaps;
}

bool solve_span_points( network_definition const &Definition, std::vector<double> const &Hangergaps, span_points const &Points,
                        bool const Ystart, bool const Yend, span_solution &Solution, std::string &Error ) {

    auto const &type { Definition.type };
    auto const &c0 { Points.contact_start };
    auto const &c1 { Points.contact_end };
    auto const &m0 { Points.messenger_start };
    auto const &m1 { Points.messenger_end };
    auto const length { std::hypot( c1.x - c0.x, c1.z - c0.z ) };
    if( length < 0.05 ) { Error = "span shorter than 5 cm"; return false; }
    // między wysięgnikami rozstawionymi na jednym słupie: za krótko na wieszaki i linki Y
    auto const stub { length < 1.0 };

    span_input input;
    input.length = length;
    input.hanger_gaps = fitted_gaps( Hangergaps, length );
    input.height_start = std::max( 0.0, m0.y - c0.y );
    input.height_end = std::max( 0.0, m1.y - c1.y );
    input.y_at_start = Ystart;
    input.y_at_end = Yend;
    input.y_length_start = Points.y_length[ 0 ];
    input.y_length_end = Points.y_length[ 1 ];
    span_result result;
    auto solved { false };
    // nietypowe przęsła (niska wysokość konstrukcyjna jednego końca, naciąg liny obniżony brakującymi ciężarami poniżej naciągu
    // linki Y): zamiast rysowania po staremu najpierw bez linek Y, potem jako odcinek bez wieszaków
    int attempt { 0 };
    while( attempt < 3 && false == solved ) {
        try {
            if( attempt == 2 || stub || Hangergaps.empty() ) { result = solve_free_span( type, length, input.height_start, input.height_end ); }
            else {
                if( attempt == 1 ) {
                    input.y_at_end = false;
                    input.y_at_start = false;
                }
                result = solve_span( type, input, 4.0 );
            }
            solved = true;
        }
        catch( std::exception const &exception ) {
            Error = exception.what();
        }
        ++attempt;
    }
    if( false == solved ) { return false; }
    // lina poniżej przewodu jezdnego (przęsło za długie albo za mała wysokość konstrukcyjna dla tego typu sieci): podciągnięta
    // nad przewód, wieszaki skrócone - przęsło wygląda dziwnie, ale się rysuje
    // (końce zostają tam, gdzie są punkty przęsła: najniżej na prostej między nimi)
    auto const lowest { ( type.messenger_count > 1 ? type.messenger_stack : 0.0 ) + 0.02 };
    for( auto *line : { &result.messenger, &result.y_start, &result.y_end } ) {
        for( auto &point : *line ) {
            auto const chord { input.height_start + ( input.height_end - input.height_start ) * std::clamp( point.x / length, 0.0, 1.0 ) };
            point.y = std::max( point.y, std::min( lowest, chord ) );
        }
    }
    for( auto &hanger : result.hangers ) { hanger.length = std::max( hanger.length, 0.0 ); }
    Solution.length = length;
    Solution.result = std::move( result );
    return true;
}

void join_y( network_definition const &Definition, span_solution &Solution, bool const Atend, y_half const &Neighbour ) {
    join_y( Definition.type, Solution.result, Solution.length, Atend, Neighbour );
}

bool build_span_lines( network_definition const &Definition, std::vector<double> const &Hangergaps, span_points const &Points,
                       double const Fallbackoffset, std::vector<vec3> &Output, std::string &Error ) {
    span_solution solution;
    if( false == solve_span_points( Definition, Hangergaps, Points, true, true, solution, Error ) ) { return false; }
    build_lines( Definition, solution, Points, Fallbackoffset, Output );
    return true;
}

y_side make_y_side( span_solution const &Solution, span_points const &Points, bool const Atend ) {

    y_side side;
    auto const &half { Atend ? Solution.result.y_half_end : Solution.result.y_half_start };
    if( half.reach <= 0.0 ) { return side; }
    auto const &m0 { Points.messenger_start };
    auto const &m1 { Points.messenger_end };
    auto const t { ( Atend ? Solution.length - half.reach : half.reach ) / Solution.length };
    side.valid = true;
    side.reach = half.reach;
    side.axis = ( Atend ? m1 : m0 );
    side.junction = { m0.x + ( m1.x - m0.x ) * t, m0.y + ( m1.y - m0.y ) * t, m0.z + ( m1.z - m0.z ) * t };
    return side;
}

vec3 y_plan::point( double const Distance ) const {
    // łuk drugiego stopnia; parametr wg odległości wzdłuż liny nośnej
    auto const t { std::clamp( ( reach - Distance ) / total, 0.0, 1.0 ) };
    auto const a { ( 1.0 - t ) * ( 1.0 - t ) };
    auto const b { 2.0 * t * ( 1.0 - t ) };
    auto const c { t * t };
    return { a * start.x + b * control.x + c * end.x, 0.0, a * start.z + b * control.z + c * end.z };
}

y_plan solve_y_plan( network_definition const &Definition, y_side const &Mine, y_side const &Other ) {

    y_plan plan;
    if( false == Mine.valid || false == Other.valid ) { return plan; }
    plan.reach = Mine.reach;
    plan.total = Mine.reach + Other.reach;
    plan.start = Mine.junction;
    plan.end = Other.junction;
    // załom liny nośnej w osi podwieszenia i środek cięciwy zacisk–zacisk
    vec3 const axis { 0.5 * ( Mine.axis.x + Other.axis.x ), 0.0, 0.5 * ( Mine.axis.z + Other.axis.z ) };
    vec3 const middle { 0.5 * ( plan.start.x + plan.end.x ), 0.0, 0.5 * ( plan.start.z + plan.end.z ) };
    // środek łuku leży w połowie drogi między punktem kierującym a środkiem cięciwy,
    // więc punkt kierujący jest odsunięty od środka cięciwy o 2 ( 1 - y_plan_offset ) odległości do załomu
    auto const weight { 2.0 * ( 1.0 - std::clamp( Definition.y_plan_offset, 0.0, 1.0 ) ) };
    plan.control = { middle.x + ( axis.x - middle.x ) * weight, 0.0, middle.z + ( axis.z - middle.z ) * weight };
    plan.valid = true;
    return plan;
}

double wire_diameter( wire_data const &Wire ) {
    if( Wire.diameter > 0.0 ) { return Wire.diameter; }
    if( Wire.mass <= 0.0 ) { return 0.004; }
    // linka skręcana z miedzi: przekrój z masy, wypełnienie obrysu ok. 0,76
    constexpr double pi { std::numbers::pi };
    return std::sqrt( 4.0 * ( Wire.mass / 8900.0 ) / ( pi * 0.76 ) );
}

namespace {

// połowa rozstawu przewodów jezdnych (z definicji typu albo zastępcza); jeden przewód leży w osi
double contact_offset( network_definition const &Definition, double const Fallbackoffset ) {
    if( Definition.type.contact_count <= 1 ) { return 0.0; }
    return Definition.contact_spacing > 0.0 ? 0.5 * Definition.contact_spacing : Fallbackoffset;
}

// zbiera elementy i miejsca połączeń jednego przęsła
class geometry_builder {
public:
    geometry_builder( network_definition const &Definition, span_solution const &Solution, span_points const &Points,
                      double const Fallbackoffset, span_geometry &Output, y_plan const &Ystart, y_plan const &Yend )
        : type( Definition.type ), result( Solution.result ), points( Points ), length( Solution.length ), output( Output ), ystart( Ystart ), yend( Yend ),
          along { ( c1.x - c0.x ) / length, 0.0, ( c1.z - c0.z ) / length }, side { along.z, 0.0, -along.x },
          offset( contact_offset( Definition, Fallbackoffset ) ), lasthanger( length ) {
        if( result.hangers.empty() ) { return; }
        firsthanger = length;
        lasthanger = 0.0;
        for( auto const &hanger : result.hangers ) { firsthanger = std::min( firsthanger, hanger.x ); lasthanger = std::max( lasthanger, hanger.x ); }
    }

    void build() {
        // przewody jezdne; w przęśle bez wieszaków ze zwisem, o ile typ podaje ich naciąg
        for( int wire = 0; wire < type.contact_count; ++wire ) { add_contact( wire ); }
        add_messenger();
        add_y_ropes();
        // uchwyty odległościowe dwóch przewodów jezdnych (użytkownik 2026-11-30; Iet-107 4.6.1.8 i Głowacki rys. 7.17): przęsło do 24 m bez,
        // do 50 m jeden w środku, dłuższe dwa w 1/3 i 2/3. Tylko przęsło z wieszakami (przewody na wysokości punktów; odcinek do kotwienia
        // - przewody schodzą się do kotwy, bez uchwytów)
        if( type.contact_count > 1 && length > 24.0 && false == result.hangers.empty() ) { add_spacers(); }
        // wieszaki, przy dwóch przewodach jezdnych na przemian
        for( std::size_t index = 0; index < result.hangers.size(); ++index ) { add_hanger( index ); }
    }

private:
    // połowa rozstawu przewodów jezdnych w odległości X od początku
    double spread( double const X ) const {
        auto half { offset };
        if( points.contact_spread[ 0 ] > 0.0 && X < firsthanger ) {
            auto const t { firsthanger > 1e-6 ? X / firsthanger : 1.0 };
            half = 0.5 * points.contact_spread[ 0 ] * ( 1.0 - t ) + offset * t;
        }
        if( points.contact_spread[ 1 ] > 0.0 && X > lasthanger ) {
            auto const t { length - lasthanger > 1e-6 ? ( length - X ) / ( length - lasthanger ) : 1.0 };
            half = 0.5 * points.contact_spread[ 1 ] * ( 1.0 - t ) + offset * t;
        }
        return half;
    }
    // punkt przewodu jezdnego w odległości X od początku, przesunięty w bok o Shift
    vec3 contact( double const X, double const Shift ) const {
        auto const t { X / length };
        return vec3 { c0.x + ( c1.x - c0.x ) * t + side.x * Shift, c0.y + ( c1.y - c0.y ) * t, c0.z + ( c1.z - c0.z ) * t + side.z * Shift };
    }
    // punkt liny: w poziomie na cięciwie liny nośnej, w pionie Height nad przewodem jezdnym
    vec3 rope( double const X, double const Height ) const {
        auto const t { X / length };
        return vec3 { m0.x + ( m1.x - m0.x ) * t, c0.y + ( c1.y - c0.y ) * t + Height, m0.z + ( m1.z - m0.z ) * t };
    }
    // punkt linki Y: w planie wg policzonego przebiegu, a gdy go nie ma (albo w zacisku) na cięciwie liny nośnej
    vec3 yrope( double const X, double const Height, y_plan const &Plan, bool const Atend ) const {
        auto point { rope( X, Height ) };
        if( false == Plan.valid ) { return point; }
        auto const plan { Plan.point( Atend ? length - X : X ) };
        point.x = plan.x;
        point.z = plan.z;
        return point;
    }
    // linka Y przy jednym podwieszeniu; na łuku dzielona na krótsze odcinki, żeby przebieg w planie był gładki
    std::vector<vec3> yline( std::vector<point2> const &Line, y_plan const &Plan, bool const Atend ) const {
        std::vector<vec3> line;
        for( std::size_t index = 0; index < Line.size(); ++index ) {
            if( index > 0 && Plan.valid ) { add_pieces( Line[ index - 1 ], Line[ index ], Plan, Atend, line ); }
            line.push_back( yrope( Line[ index ].x, Line[ index ].y, Plan, Atend ) );
        }
        return line;
    }
    // punkty linki Y między From a To
    void add_pieces( point2 const &from, point2 const &to, y_plan const &Plan, bool const Atend, std::vector<vec3> &Line ) const {
        auto const pieces { static_cast<int>( std::ceil( ( to.x - from.x ) / 1.0 - 1e-9 ) ) };
        for( int piece = 1; piece < pieces; ++piece ) {
            auto const t { static_cast<double>( piece ) / pieces };
            Line.push_back( yrope( from.x + ( to.x - from.x ) * t, from.y + ( to.y - from.y ) * t, Plan, Atend ) );
        }
    }
    void polyline( std::vector<vec3> const &Line, element_kind const Kind ) {
        for( std::size_t index = 0; index + 1 < Line.size(); ++index ) {
            output.elements.emplace_back( Line[ index ], Line[ index + 1 ], Kind );
        }
    }

    void add_contact( int const wire ) {
        auto sign { 0.0 };
        if( type.contact_count > 1 ) { sign = wire == 0 ? -1.0 : 1.0; }
        std::vector<vec3> line;
        if( result.contact.size() > 1 ) {
            for( auto const &point : result.contact ) {
                auto position { contact( point.x, sign * spread( point.x ) ) };
                position.y += point.y;
                line.push_back( position );
            }
        }
        else {
            line = { contact( 0.0, sign * spread( 0.0 ) ), contact( length, sign * spread( length ) ) };
        }
        polyline( line, element_kind::contact );
    }
    // górna lina nośna
    void add_messenger() {
        std::vector<vec3> line;
        for( auto const &point : result.messenger ) { line.push_back( rope( point.x, point.y ) ); }
        polyline( line, element_kind::messenger );
    }
    // linki Y, a przy dwóch linach dolna lina nośna: przy podwieszeniu przebieg jak linka Y, dalej pod górną liną
    void add_y_ropes() {
        auto const start { yline( result.y_start, ystart, false ) };
        auto const end { yline( result.y_end, yend, true ) };
        polyline( start, element_kind::y_rope );
        if( type.messenger_count > 1 ) { add_lower_messenger( start, end ); }
        polyline( end, element_kind::y_rope );
        // zaciski linki Y na linie nośnej
        if( false == start.empty() ) { output.fittings.emplace_back( start.back(), along, fitting_kind::y_clamp ); }
        if( false == end.empty() ) { output.fittings.emplace_back( end.front(), along, fitting_kind::y_clamp ); }
    }
    void add_lower_messenger( std::vector<vec3> const &start, std::vector<vec3> const &end ) {
        std::vector<vec3> middle;
        if( false == start.empty() ) { middle.push_back( start.back() ); }
        // końce dolnej liny podane osobno (kotwienie): przesunięcie rozłożone liniowo wzdłuż przęsła
        vec3 shiftstart { 0.0, 0.0, 0.0 };
        vec3 shiftend { 0.0, 0.0, 0.0 };
        if( points.messenger2_start_set && false == result.messenger.empty() ) {
            auto const from { rope( result.messenger.front().x, result.messenger.front().y - type.messenger_stack ) };
            shiftstart = vec3 { points.messenger2_start.x - from.x, points.messenger2_start.y - from.y, points.messenger2_start.z - from.z };
        }
        if( points.messenger2_end_set && false == result.messenger.empty() ) {
            auto const to { rope( result.messenger.back().x, result.messenger.back().y - type.messenger_stack ) };
            shiftend = vec3 { points.messenger2_end.x - to.x, points.messenger2_end.y - to.y, points.messenger2_end.z - to.z };
        }
        for( auto const &point : result.messenger ) {
            if( at_support( point.x ) ) { continue; }
            auto at { rope( point.x, point.y - type.messenger_stack ) };
            auto const t { length > 1e-9 ? point.x / length : 0.0 };
            at.x += shiftstart.x * ( 1.0 - t ) + shiftend.x * t;
            at.y += shiftstart.y * ( 1.0 - t ) + shiftend.y * t;
            at.z += shiftstart.z * ( 1.0 - t ) + shiftend.z * t;
            middle.push_back( at );
        }
        if( false == end.empty() ) { middle.push_back( end.front() ); }
        polyline( middle, element_kind::messenger );
    }
    // strefa linki Y przy którymś podwieszeniu
    bool at_support( double const X ) const {
        auto const reachstart { result.y_half_start.reach };
        auto const reachend { result.y_half_end.reach };
        return ( reachstart > 0.0 && X < reachstart + 1e-6 ) || ( reachend > 0.0 && X > length - reachend - 1e-6 );
    }
    void add_spacers() {
        std::vector<double> const places { length <= 50.0 ? std::vector<double> { 0.5 } : std::vector<double> { 1.0 / 3.0, 2.0 / 3.0 } };
        for( auto const place : places ) {
            // w połowie między najbliższymi wieszakami po obu stronach (Jan 2026-12-04: w wieszaku uchwyt wypadał w jego uchwytach)
            auto x { place * length };
            auto before { 0.0 };
            auto after { length };
            for( auto const &hanger : result.hangers ) {
                if( hanger.x <= x ) { before = std::max( before, hanger.x ); }
                else { after = std::min( after, hanger.x ); }
            }
            x = 0.5 * ( before + after );
            output.fittings.emplace_back( contact( x, 0.0 ), along, fitting_kind::spacer, 2.0 * spread( x ) );
        }
    }
    void add_hanger( std::size_t const index ) {
        auto const &hanger { result.hangers[ index ] };
        auto const top { hanger.length + ( hanger.on_y ? type.y_hanger_drop : 0.0 ) };
        if( top <= 0.01 ) { return; } // lina przy samym przewodzie, wieszaka nie ma
        auto shift { 0.0 };
        if( type.contact_count > 1 ) { shift = index % 2 == 0 ? -offset : offset; }
        auto const atstart { hanger.x < 0.5 * length };
        auto const &yplan { atstart ? ystart : yend };
        auto const upper { hanger.on_y ? yrope( hanger.x, top, yplan, false == atstart ) : rope( hanger.x, top ) };
        auto const lower { contact( hanger.x, shift ) };
        output.elements.emplace_back( upper, lower, element_kind::hanger );
        output.fittings.emplace_back( upper, along, fitting_kind::rope_clamp, 0.0, hanger.on_y );
        output.fittings.emplace_back( lower, along, fitting_kind::wire_clamp );
        // przy dwóch linach nośnych: łącznik między liną dolną a górną w każdym punkcie wieszaka,
        // poza strefą przy podwieszeniu, gdzie dolna lina odchodzi od górnej i sama niesie wieszaki
        if( type.messenger_count > 1 && false == hanger.on_y && type.messenger_stack > 0.0 ) {
            auto const above { rope( hanger.x, top + type.messenger_stack ) };
            output.elements.emplace_back( upper, above, element_kind::link );
            output.fittings.push_back( { { upper.x, 0.5 * ( upper.y + above.y ), upper.z }, along, fitting_kind::link_clamp } );
        }
    }

    network_type const &type;
    span_result const &result;
    span_points const &points;
    double const length;
    span_geometry &output;
    y_plan const &ystart;
    y_plan const &yend;
    vec3 const &c0 { points.contact_start };
    vec3 const &c1 { points.contact_end };
    vec3 const &m0 { points.messenger_start };
    vec3 const &m1 { points.messenger_end };
    // kierunek przęsła w poziomie i wektor poziomy w bok od osi przęsła
    vec3 const along;
    vec3 const side;
    // połowa rozstawu przewodów jezdnych wg typu
    double const offset;
    // inny rozstaw przewodów w uchwytach na końcach (ramiona 6207/6208): od uchwytu do pierwszego wieszaka przechodzi w rozstaw typu
    double firsthanger { 0.0 };
    double lasthanger;
};

} // namespace

void build_geometry( network_definition const &Definition, span_solution const &Solution, span_points const &Points,
                     double const Fallbackoffset, span_geometry &Output, y_plan const &Ystart, y_plan const &Yend ) {
    geometry_builder( Definition, Solution, Points, Fallbackoffset, Output, Ystart, Yend ).build();
}

void build_lines( network_definition const &Definition, span_solution const &Solution, span_points const &Points,
                  double const Fallbackoffset, std::vector<vec3> &Output, y_plan const &Ystart, y_plan const &Yend ) {
    span_geometry geometry;
    build_geometry( Definition, Solution, Points, Fallbackoffset, geometry, Ystart, Yend );
    Output.reserve( Output.size() + 2 * geometry.elements.size() );
    for( auto const &element : geometry.elements ) {
        Output.push_back( element.from );
        Output.push_back( element.to );
    }
}

namespace {

vec3 cross( vec3 const &Left, vec3 const &Right ) { return { Left.y * Right.z - Left.z * Right.y, Left.z * Right.x - Left.x * Right.z, Left.x * Right.y - Left.y * Right.x }; }
double norm( vec3 const &Vector ) { return std::sqrt( Vector.x * Vector.x + Vector.y * Vector.y + Vector.z * Vector.z ); }

// ściany boczne graniastosłupa wokół odcinka; trójkąty zwrócone przodem na zewnątrz (kolejność przeciwna do ruchu wskazówek zegara),
// normalne promieniowe, żeby graniastosłup cieniował się jak walec
// zaślepki końców (Jan 2026-12-04: na końcach linki Y i odcinka ogranicznika widać było dziurę): CapFrom / CapTo - wachlarz z obrzeża
void add_prism( std::vector<solid_vertex> &Output, vec3 const &From, vec3 const &To, double const Radius, int const Sides, bool const CapFrom = false, bool const CapTo = false ) {
    constexpr double pi { std::numbers::pi };
    auto axis { To - From };
    auto const length { norm( axis ) };
    if( length < 1e-6 ) { return; }
    axis = axis * ( 1.0 / length );
    auto const reference { std::abs( axis.y ) < 0.9 ? vec3 { 0.0, 1.0, 0.0 } : vec3 { 1.0, 0.0, 0.0 } };
    auto u { cross( axis, reference ) };
    u = u * ( 1.0 / norm( u ) );
    auto const v { cross( axis, u ) };
    for( int side = 0; side < Sides; ++side ) {
        auto const a0 { 2.0 * pi * side / Sides };
        auto const a1 { 2.0 * pi * ( side + 1 ) / Sides };
        auto const n0 { u * std::cos( a0 ) + v * std::sin( a0 ) };
        auto const n1 { u * std::cos( a1 ) + v * std::sin( a1 ) };
        solid_vertex const f0 { From + n0 * Radius, n0 };
        solid_vertex const f1 { From + n1 * Radius, n1 };
        solid_vertex const t0 { To + n0 * Radius, n0 };
        solid_vertex const t1 { To + n1 * Radius, n1 };
        Output.insert( Output.end(), { f0, f1, t0,  f1, t1, t0 } );
        // obieg u -> v jest przeciwny do ruchu wskazówek patrząc od strony osi
        if( CapTo ) { Output.insert( Output.end(), { { To, axis }, { t0.position, axis }, { t1.position, axis } } ); }
        if( CapFrom ) { auto const back { axis * -1.0 }; Output.insert( Output.end(), { { From, back }, { f1.position, back }, { f0.position, back } } ); }
    }
}

// przewód profilowany wzdłuż odcinka: przekrój z contact_profile_edges w stałym pionie (v = pion rzutowany prostopadle do osi), jak
// add_prism - przód na zewnątrz; prawie pionowy odcinek (nie zdarza się) - sześciokąt
void add_profile( std::vector<solid_vertex> &Output, vec3 const &From, vec3 const &To, std::vector<profile_edge> const &Edges, double const Radius,
    bool const CapFrom = false, bool const CapTo = false ) {
    auto axis { To - From };
    auto const length { norm( axis ) };
    if( length < 1e-6 ) { return; }
    axis = axis * ( 1.0 / length );
    vec3 v { vec3 { 0.0, 1.0, 0.0 } - axis * axis.y };
    if( norm( v ) < 0.2 ) { add_prism( Output, From, To, Radius, 6, CapFrom, CapTo ); return; }
    v = v * ( 1.0 / norm( v ) );
    auto const u { cross( v, axis ) };  // cross( axis, u ) == v, jak w add_prism
    auto const unit = []( vec3 const &Vector ) { auto const n { norm( Vector ) }; return n > 1e-12 ? Vector * ( 1.0 / n ) : Vector; };
    for( auto const &edge : Edges ) {
        auto const p0 { u * edge.u0 + v * edge.v0 };
        auto const p1 { u * edge.u1 + v * edge.v1 };
        vec3 n0;
        vec3 n1;
        if( edge.round ) {
            n0 = unit( p0 );
            n1 = unit( p1 );
        }
        else {
            // ściana płaska: normalna na zewnątrz krawędzi obchodzonej przeciwnie do ruchu wskazówek zegara
            n0 = unit( u * ( edge.v1 - edge.v0 ) - v * ( edge.u1 - edge.u0 ) );
            n1 = n0;
        }
        solid_vertex const f0 { From + p0, n0 };
        solid_vertex const f1 { From + p1, n1 };
        solid_vertex const t0 { To + p0, n0 };
        solid_vertex const t1 { To + p1, n1 };
        Output.insert( Output.end(), { f0, f1, t0,  f1, t1, t0 } );
        // przekrój obiega się przeciwnie do ruchu wskazówek patrząc od strony osi (u × v = oś); profil gwiaździsty względem osi
        if( CapTo ) { Output.insert( Output.end(), { { To, axis }, { t0.position, axis }, { t1.position, axis } } ); }
        if( CapFrom ) { auto const back { axis * -1.0 }; Output.insert( Output.end(), { { From, back }, { f1.position, back }, { f0.position, back } } ); }
    }
}

// prostopadłościan o środku Center; Length wzdłuż Along, Width w bok, Height w pionie
void add_box( std::vector<solid_vertex> &Output, vec3 const &Center, vec3 const &Along, double const Length, double const Width, double const Height ) {
    vec3 const side { Along.z, 0.0, -Along.x };
    vec3 const up { 0.0, 1.0, 0.0 };
    vec3 const a { Along * ( 0.5 * Length ) };
    vec3 const s { side * ( 0.5 * Width ) };
    vec3 const h { up * ( 0.5 * Height ) };
    // narożniki: bit 0 wzdłuż, bit 1 w bok, bit 2 w górę
    std::array<vec3, 8> corner;
    for( int index = 0; index < 8; ++index ) {
        corner[ index ] = Center + a * ( index & 1 ? 1.0 : -1.0 ) + s * ( index & 2 ? 1.0 : -1.0 ) + h * ( index & 4 ? 1.0 : -1.0 );
    }
    // ściany jako czwórki narożników obchodzonych przeciwnie do ruchu wskazówek zegara, patrząc z zewnątrz, i ich normalne
    std::array<std::array<int, 4>, 6> const faces { { { 1, 3, 7, 5 }, { 0, 4, 6, 2 }, { 2, 6, 7, 3 }, { 0, 1, 5, 4 }, { 4, 5, 7, 6 }, { 0, 2, 3, 1 } } };
    std::array const normals { Along, Along * -1.0, side, side * -1.0, up, up * -1.0 };
    for( int face = 0; face < 6; ++face ) {
        auto const &f { faces[ face ] };
        auto const &n { normals[ face ] };
        Output.insert( Output.end(), { { corner[ f[ 0 ] ], n }, { corner[ f[ 1 ] ], n }, { corner[ f[ 2 ] ], n },  { corner[ f[ 0 ] ], n }, { corner[ f[ 2 ] ], n }, { corner[ f[ 3 ] ], n } } );
    }
}

} // namespace

// przekrój Djp (Kolprojekt t. 6, karta 26-9871): Djp 100 - D 12 mm, szerokość główki nad rowkami a 8,7, szyjka b <= a - 2,5
// (ścianki rowka co najmniej 1,25), dno rowka ok. 1,38 nad osią, dolna ścianka rowka 27° od poziomu. Djp 150 (D 14,5) - te same
// proporcje (ZAŁOŻENIE: wymiary przeskalowane z Djp 100). Na stronę: łuk spodu w 3 odcinkach, dolna i górna ścianka rowka, łuk
// główki w 2; spód starty płasko o Wear
std::vector<profile_edge> contact_profile_edges( double const Diameter, double const Wear ) {
    constexpr double pi { std::numbers::pi };
    auto const radius { 0.5 * Diameter };
    auto const scale { Diameter / 0.012 };
    auto const neckx { 0.5 * ( 0.0087 - 0.0025 ) * scale };
    auto const necky { 0.00138 * scale };
    auto const headx { 0.5 * 0.0087 * scale };
    auto const heady { std::sqrt( std::max( 0.0, radius * radius - headx * headx ) ) };
    // dolna ścianka rowka od szyjki na zewnątrz i w dół pod 27°, do koła
    auto const dx { std::cos( 27.0 * pi / 180.0 ) };
    auto const dy { -std::sin( 27.0 * pi / 180.0 ) };
    auto const b { neckx * dx + necky * dy };
    auto const t { -b + std::sqrt( std::max( 0.0, b * b - ( neckx * neckx + necky * necky - radius * radius ) ) ) };
    auto const meetx { neckx + t * dx };
    auto const meety { necky + t * dy };
    // spód starty: cięciwa na wysokości -R + Wear (najwyżej do 40% średnicy)
    auto const bottom { -radius + std::clamp( Wear, 0.0, 0.4 * Diameter ) };
    auto const wearx { std::sqrt( std::max( 0.0, radius * radius - bottom * bottom ) ) };
    auto const start { std::atan2( bottom, wearx ) };
    auto const meet { std::atan2( meety, meetx ) };
    auto const head { std::atan2( heady, headx ) };
    // prawa połowa od spodu do wierzchu: punkty i czy odcinek do następnego jest łukiem
    std::vector<std::pair<double, double>> points;
    std::vector<bool> round;
    auto arc = [ &points, &round, radius ]( double const From, double const To, int const Steps ) {
        for( int k = 0; k < Steps; ++k ) {
            auto const angle { From + ( To - From ) * k / Steps };
            points.emplace_back( radius * std::cos( angle ), radius * std::sin( angle ) );
            round.push_back( true );
        }
    };
    arc( start, meet, 3 );
    points.emplace_back( meetx, meety ); round.push_back( false );      // dolna ścianka rowka
    points.emplace_back( neckx, necky ); round.push_back( false );      // górna ścianka rowka
    arc( head, 0.5 * pi, 2 );                                            // od główki do wierzchu
    points.emplace_back( 0.0, radius ); round.push_back( true );
    std::vector<profile_edge> edges;
    // spód (płaski, gdy starty) - od lewej do prawej
    if( wearx > 1e-6 && bottom > -radius + 1e-6 ) { edges.emplace_back( -wearx, bottom, wearx, bottom, false ); }
    for( std::size_t k = 0; k + 1 < points.size(); ++k ) {
        edges.emplace_back( points[ k ].first, points[ k ].second, points[ k + 1 ].first, points[ k + 1 ].second, round[ k ] );
    }
    // lewa połowa: lustro prawej, od wierzchu do spodu
    auto const right { edges.size() };
    for( std::size_t k = right; k-- > 0; ) {
        auto const &edge { edges[ k ] };
        if( edge.v0 == edge.v1 && edge.u0 == -edge.u1 ) { continue; }  // spód już jest
        edges.emplace_back( -edge.u1, edge.v1, -edge.u0, edge.v0, edge.round );
    }
    return edges;
}

void build_solid( network_definition const &Definition, span_geometry const &Geometry, std::vector<solid_vertex> &Wires, std::vector<solid_vertex> &Fittings,
    contact_profile const &Profile ) {

    auto const contactradius { 0.5 * wire_diameter( Definition.contact_wire ) };
    auto const profile { Profile.profiled ? contact_profile_edges( 2.0 * contactradius, Profile.wear ) : std::vector<profile_edge> {} };
    auto const messengerradius { 0.5 * wire_diameter( Definition.messenger_wire ) };
    auto const yradius { 0.5 * wire_diameter( Definition.y_wire ) };
    auto const hangerradius { 0.5 * wire_diameter( Definition.hanger_wire ) };
    // koniec odcinka, którego nie dzieli żaden inny odcinek, dostaje zaślepkę (koniec linki Y w zacisku, przewodu w kotwieniu)
    std::map<std::array<long long, 3>, int> ends;
    auto const key = []( vec3 const &P ) {
        return std::array<long long, 3> { std::llround( P.x * 1e4 ), std::llround( P.y * 1e4 ), std::llround( P.z * 1e4 ) }; };
    for( auto const &element : Geometry.elements ) { ++ends[ key( element.from ) ]; ++ends[ key( element.to ) ]; }
    for( auto const &element : Geometry.elements ) {
        auto const capfrom { ends[ key( element.from ) ] == 1 };
        auto const capto { ends[ key( element.to ) ] == 1 };
        switch( element.kind ) {
            case element_kind::contact: {
                if( profile.empty() ) { add_prism( Wires, element.from, element.to, contactradius, 6, capfrom, capto ); }
                else { add_profile( Wires, element.from, element.to, profile, contactradius, capfrom, capto ); }
                break;
            }
            case element_kind::messenger: { add_prism( Wires, element.from, element.to, messengerradius, 6, capfrom, capto ); break; }
            case element_kind::y_rope:    { add_prism( Wires, element.from, element.to, yradius, 5, capfrom, capto ); break; }
            case element_kind::hanger:    { add_prism( Wires, element.from, element.to, hangerradius, 4, capfrom, capto ); break; }
            case element_kind::link:      { add_prism( Wires, element.from, element.to, hangerradius, 4, capfrom, capto ); break; }
        }
    }
    // bryły zastępcze w miejscach połączeń; wymiary przybliżone, do zastąpienia modelami uchwytów z katalogu
    auto const stack { Definition.type.messenger_stack };
    for( auto const &fitting : Geometry.fittings ) {
        auto center { fitting.position };
        using enum fitting_kind;
        switch( fitting.kind ) {
            case rope_clamp: { center.y -= 0.015; add_box( Fittings, center, fitting.along, 0.05, 0.03, 0.06 ); break; }  // uchwyt wieszaka na linie (5440)
            case wire_clamp: { center.y += 0.015; add_box( Fittings, center, fitting.along, 0.04, 0.025, 0.05 ); break; } // uchwyt wieszaka na przewodzie (5420)
            case y_clamp:    { add_box( Fittings, center, fitting.along, 0.08, 0.035, 0.05 ); break; }                    // zacisk linki Y na linie nośnej
            case link_clamp: { add_box( Fittings, center, fitting.along, 0.05, 0.03, stack + 0.04 ); break; }             // zacisk łączący dwie liny (5430)
            case fitting_kind::limiter_clamp: { center.y += 0.02; add_box( Fittings, center, fitting.along, 0.08, 0.04, 0.05 ); break; }  // zacisk ogranicznika 5380
            case fitting_kind::spacer: {
                // uchwyt odległościowy: płaskownik w poprzek nad przewodami i zaciski na obu
                vec3 const side { fitting.along.z, 0.0, -fitting.along.x };
                auto const half { 0.5 * fitting.spread };
                add_box( Fittings, center + vec3 { 0.0, 0.012, 0.0 }, fitting.along, 0.03, 2.0 * half + 0.03, 0.006 );
                add_box( Fittings, center + side * half, fitting.along, 0.04, 0.022, 0.03 );
                add_box( Fittings, center + side * -half, fitting.along, 0.04, 0.022, 0.03 );
                break;
            }
        }
    }
}


namespace {

// przecięcie dwóch odcinków w planie (x, z): punkt na odcinku A i wysokość B nad nim
bool crossed( span_element const &A, span_element const &B, vec3 &Point, double &Gap ) {
    auto const ax { A.to.x - A.from.x };
    auto const az { A.to.z - A.from.z };
    auto const bx { B.to.x - B.from.x };
    auto const bz { B.to.z - B.from.z };
    auto const denominator { ax * bz - az * bx };
    if( std::abs( denominator ) < 1e-9 ) { return false; } // równoległe: to nie skrzyżowanie
    auto const cx { B.from.x - A.from.x };
    auto const cz { B.from.z - A.from.z };
    auto const t { ( cx * bz - cz * bx ) / denominator };
    auto const u { ( cx * az - cz * ax ) / denominator };
    if( t < 0.0 || t > 1.0 || u < 0.0 || u > 1.0 ) { return false; }
    Point = A.from + ( A.to - A.from ) * t;
    auto const other { B.from + ( B.to - B.from ) * u };
    Gap = other.y - Point.y;
    return true;
}

// kierunek przewodu jezdnego w planie; false, gdy to nie przewód jezdny albo odcinek jest za krótki
bool contact_direction( span_element const &Element, vec3 &Along ) {
    if( Element.kind != element_kind::contact ) { return false; }
    auto const x { Element.to.x - Element.from.x };
    auto const z { Element.to.z - Element.from.z };
    auto const length { std::sqrt( x * x + z * z ) };
    if( length < 1e-6 ) { return false; }
    Along = { x / length, 0.0, z / length };
    return true;
}

// każdy dolny przewód jezdny ma swój ogranicznik (Jan 2026-11-07: „osobny na każdym przewodzie chyba”). Dwa górne przewody
// przecinają ten sam dolny w odstępie ok. 0,7 m (skos 1:9, rozstaw 8 cm) - jeden ogranicznik na nim, odcinek 2 m obejmuje oba.
// Ten sam dolny przewód: punkty do 2 m od siebie wzdłuż i do 2 cm w bok od jego kierunku (przewody sieci są 8 cm od siebie)
void merge_near( std::vector<crossing_point> const &found, std::vector<crossing_point> &Output ) {
    std::vector<bool> taken( found.size(), false );
    for( std::size_t i = 0; i < found.size(); ++i ) {
        if( taken[ i ] ) { continue; }
        vec3 sum { found[ i ].position };
        auto along { found[ i ].along };
        auto gap { found[ i ].gap };
        int count { 1 };
        for( std::size_t j = i + 1; j < found.size(); ++j ) {
            auto const offset { found[ j ].position - found[ i ].position };
            if( taken[ j ] || norm( offset ) > 2.0 ) { continue; }
            if( std::abs( along.x * offset.z - along.z * offset.x ) > 0.02 ) { continue; }
            taken[ j ] = true;
            sum = sum + found[ j ].position;
            gap = std::max( gap, found[ j ].gap );
            ++count;
        }
        Output.emplace_back( sum * ( 1.0 / count ), along, gap );
    }
}

} // namespace

void find_crossings( span_geometry const &Mine, span_geometry const &Other, std::vector<crossing_point> &Output ) {

    std::vector<crossing_point> found;
    for( auto const &a : Mine.elements ) {
        vec3 along;
        if( false == contact_direction( a, along ) ) { continue; }
        for( auto const &b : Other.elements ) {
            vec3 mine;
            double gap;
            if( b.kind != element_kind::contact || false == crossed( a, b, mine, gap ) ) { continue; }
            // drugi przewód wyżej o więcej niż 0 (z dokładnością do 0,1 mm), ale mniej niż kCrossingLimiterGap
            if( gap <= 1e-4 || gap >= kCrossingLimiterGap ) { continue; }
            found.emplace_back( mine, along, gap );
        }
    }
    merge_near( found, Output );
}

void crossing_points( span_geometry const &Mine, span_geometry const &Other, double const Limit, std::vector<crossing_raw> &Output ) {

    for( auto const &a : Mine.elements ) {
        vec3 along;
        if( false == contact_direction( a, along ) ) { continue; }
        for( auto const &b : Other.elements ) {
            vec3 mine;
            double gap;
            if( b.kind != element_kind::contact || false == crossed( a, b, mine, gap ) ) { continue; }
            if( std::abs( gap ) >= Limit ) { continue; }
            // ten sam punkt na styku dwóch odcinków przewodu (t = 1 i t = 0) - raz
            if( std::ranges::any_of( Output, [ &mine, gap ]( crossing_raw const &P ) { return norm( P.position - mine ) < 1e-3 && std::abs( P.gap - gap ) < 1e-4; } ) ) { continue; }
            Output.emplace_back( mine, along, gap );
        }
    }
}

namespace {

// punkty przejść na jednym dolnym przewodzie
struct crossing_group { std::vector<std::size_t> members; vec3 along; };

// na tym samym przewodzie: blisko w bok od kierunku przewodu względem któregokolwiek punktu grupy, nie dalej niż 25 m
bool on_wire_of( crossing_group const &Group, std::vector<crossing_raw> const &Points, crossing_raw const &Point ) {
    return std::ranges::any_of( Group.members, [ & ]( std::size_t const Member ) {
        auto const offset { Point.position - Points[ Member ].position };
        auto const &along { Points[ Member ].along };
        auto const aside { std::abs( along.x * offset.z - along.z * offset.x ) };
        return aside <= 0.03 && std::hypot( offset.x, offset.z ) <= 25.0;
    } );
}

// ogranicznik na przejściach jednej grupy
crossing_point limiter_of( crossing_group const &item, std::vector<crossing_raw> const &Points ) {
    // skrajne punkty wzdłuż przewodu
    auto const &along { item.along };
    auto const &origin { Points[ item.members.front() ].position };
    auto low { item.members.front() };
    auto high { item.members.front() };
    double lowest { 0.0 };
    double highest { 0.0 };
    auto gap { 0.0 };
    for( auto const member : item.members ) {
        auto const offset { Points[ member ].position - origin };
        auto const at { along.x * offset.x + along.z * offset.z };
        if( at < lowest ) { lowest = at; low = member; }
        if( at > highest ) { highest = at; high = member; }
        gap = std::max( gap, std::abs( Points[ member ].gap ) );
    }
    crossing_point crossing;
    crossing.along = along;
    crossing.gap = gap;
    // przejścia bliżej niż 2 m (dwa przewody górne nad jednym dolnym, skos 1:9) - jak dotąd jeden 2-metrowy ogranicznik w środku
    if( highest - lowest <= 2.0 ) {
        vec3 sum { 0.0, 0.0, 0.0 };
        for( auto const member : item.members ) { sum = sum + Points[ member ].position; }
        crossing.position = sum * ( 1.0 / static_cast<double>( item.members.size() ) );
    }
    else {
        crossing.position = Points[ low ].position;
        crossing.last = Points[ high ].position;
        crossing.spread = true;
        auto direction { crossing.last - crossing.position };
        direction.y = 0.0;
        crossing.along = direction * ( 1.0 / norm( direction ) );
    }
    return crossing;
}

} // namespace

void group_crossings( std::vector<crossing_raw> const &Points, std::vector<crossing_point> &Output ) {

    std::vector<crossing_group> groups;
    for( std::size_t i = 0; i < Points.size(); ++i ) {
        auto const &point { Points[ i ] };
        auto const group { std::ranges::find_if( groups, [ & ]( crossing_group const &Group ) { return on_wire_of( Group, Points, point ); } ) };
        if( group != groups.end() ) { group->members.push_back( i ); }
        else { groups.push_back( { { i }, point.along } ); }
    }
    for( auto const &item : groups ) { Output.push_back( limiter_of( item, Points ) ); }
}

void build_crossing_limiter( crossing_point const &Crossing, double const Radius, std::vector<solid_vertex> &Wires, std::vector<solid_vertex> &Fittings,
    std::vector<span_fitting> *Clamps, double const Lift, contact_profile const *Profile ) {

    // ZAŁOŻENIE do czasu modelu 5380-1: oś odcinka nad osią dolnego przewodu o kCrossingLimiterGap + 2 promienie, tak że spód odcinka
    // jest nad wierzchem górnego przewodu przy największej dopuszczalnej różnicy wysokości; z modelem - wg niego (Lift)
    auto const lift { Lift > 0.0 ? Lift : kCrossingLimiterGap + 2.0 * Radius };
    auto const &along { Crossing.along };
    // odcinek przewodu nad dolnym: przy przewodzie profilowanym ten sam profil odwrócony do góry nogami (rowki w dół, bez wytarcia)
    std::vector<profile_edge> flipped;
    if( Profile != nullptr && Profile->profiled ) {
        for( auto const &edge : contact_profile_edges( 2.0 * Radius, 0.0 ) ) {
            // lustro w poziomie odwraca obieg - końce zamienione, żeby został przeciwny do ruchu wskazówek zegara
            flipped.emplace_back( edge.u1, -edge.v1, edge.u0, -edge.v0, edge.round );
        }
    }
    auto const segment = [ &Wires, &flipped, Radius ]( vec3 const &From, vec3 const &To ) {
        if( flipped.empty() ) { add_prism( Wires, From, To, Radius, 6, true, true ); }
        else { add_profile( Wires, From, To, flipped, Radius, true, true ); }
    };
    // zacisk: model (miejsce w osi dolnego przewodu) albo prostopadłościan od dolnego przewodu do odcinka
    auto const clamp = [ Clamps, &Fittings, &along, lift, Radius ]( vec3 const &At ) {
        if( Clamps != nullptr ) {
            Clamps->push_back( { At, along, fitting_kind::limiter_clamp } );
            return;
        }
        auto center { At };
        center.y += 0.5 * lift;
        add_box( Fittings, center, along, 0.08, 0.04, lift + 2.0 * Radius );
    };
    if( Crossing.spread ) {
        // od przed pierwszym do za ostatnim przejściem: odcinek przewodu 1,0 m poza skrajne przejścia, zaciski 0,9 m poza nie
        auto first { Crossing.position - along * 1.0 };
        auto second { Crossing.last + along * 1.0 };
        first.y += lift; second.y += lift;
        segment( first, second );
        clamp( Crossing.position - along * 0.9 );
        clamp( Crossing.last + along * 0.9 );
        return;
    }
    auto top { Crossing.position };
    top.y += lift;
    // odcinek 2,0 m przewodu jezdnego (poz. 2/3 karty), wzdłuż dolnego przewodu
    segment( top - along * 1.0, top + along * 1.0 );
    // zaciski 5380-1 (poz. 1) w odstępie ~1,80 m: od dolnego przewodu do odcinka
    for( double const side : { -0.9, 0.9 } ) { clamp( Crossing.position + along * side ); }
}
} // namespace catenary
