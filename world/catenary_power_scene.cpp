/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// Sieć trakcyjna: przęsła nowej sieci i zasilacze scenerii jako obwód prądu stałego. Opis w world/catenary_power_scene.h

#include "stdafx.h"

#include "world/catenary_power_scene.h"

#include "simulation/simulation.h"
#include "utilities/Logs.h"
#include "world/Traction.h"
#include "world/TractionPower.h"
#include "world/catenary_network.h"
#include "world/catenary_power.h"
#include "world/catenary_scene.h"
#include "world/catenary_span.h"

#include <cstdint>
#include <format>
#include <functional>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <numeric>
#include <iterator>
#include <string_view>
#include <unordered_map>
#include <unordered_set>

namespace {

// transparent hasher, so the names can be looked up with any string type without a temporary std::string
struct name_hash {
    using is_transparent = void;
    std::size_t operator()( std::string_view const Text ) const noexcept { return std::hash<std::string_view>{}( Text ); }
};
template <typename Type> using name_map = std::unordered_map<std::string, Type, name_hash, std::equal_to<>>;

struct power_state {
    catenary_power::mapping map;
    std::unordered_map<TTraction const *, std::size_t> spans;  // przęsło w obwodzie -> numer przęsła w map
    // tryb uproszczony (użytkownik 2026-11-30): przęsła łańcuchów bez prawdziwego zasilacza (żadna podstacja / kabina nowej sieci ani
    // zasilacz wpisany w scenerię), niepołączone z takimi; mają napięcie nominalne łańcucha (0 - tor bez prądu), odłączniki nic nie robią
    std::unordered_set<TTraction const *> basic;
    // spans of the chains which do have a substation, a section cabin or a power source of the scenery, or a connection to such ones, but
    // are cut off from it (an open disconnector, a feeder with none): no voltage, rather than the nominal one of the chain
    std::unordered_set<TTraction const *> cut;
    name_map<int> sources;              // nazwa zasilacza -> źródło obwodu
    std::vector<double> pending;                               // pobór zgłoszony od ostatniego kroku, wg gałęzi
    std::vector<double> pending_b;                             // jego część przypadająca na koniec b gałęzi
    bool dirty { true };
    std::size_t disconnectors { 0 };                           // licznik zmian odłączników (catenary_disconnector_generation)
    std::size_t spancount { 0 };
    std::size_t tractioncount { 0 };                           // przęsła scenerii razem ze starymi drutami
    std::size_t sourcecount { 0 };
};

power_state &
State() {
    static power_state instance;
    return instance;
}

// opór przęsła na metr: przewody jezdne i liny nośne równolegle (z typu sieci), bez typu - z wpisu przęsła
double span_resistivity( TTraction const &Span ) {
    auto const &config { catenary_power::current_settings() };
    if( auto const symbol { catenary_span_symbol( Span ) }; false == symbol.empty() ) {
        if( auto const *definition { catenary::types().find( symbol ) }; definition != nullptr ) {
            auto const aluminium { Span.Material == 2 };
            // przekroje w mm², opór właściwy w Ω·mm²/m
            auto const contact { definition->type.contact_count * definition->contact_wire.area * 1.0e6 / ( aluminium ? config.aluminium : config.copper_contact ) };
            auto const messenger { definition->type.messenger_count * definition->messenger_wire.area * 1.0e6 / ( aluminium ? config.aluminium : config.copper_rope ) };
            if( contact + messenger > 0.0 ) { return 1.0 / ( contact + messenger ); }
        }
    }
    return Span.fResistivity > 0.f ? Span.fResistivity : 0.075e-3;
}

void copy_point( glm::dvec3 const &Point, std::array<double, 3> &Target ) {
    Target[ 0 ] = Point.x;
    Target[ 1 ] = Point.y;
    Target[ 2 ] = Point.z;
}

// podstacja albo kabina nowej sieci o tej nazwie (pierwsza z plików sieci)
bool substation_named( std::string_view const Name, catenary::substation const *&Station ) {
    for( std::size_t index = 0; index < catenary_substation_size(); ++index ) {
        if( auto const *item { catenary_substation_get( index ) }; item != nullptr && item->name == Name ) {
            Station = item;
            return true;
        }
    }
    return false;
}

bool same_name( std::string_view const A, std::string_view const B ) {
    return std::ranges::equal( A, B, []( unsigned char const Left, unsigned char const Right ) { return std::tolower( Left ) == std::tolower( Right ); } );
}

// the power source of a span under the name its substation is written with: the spans are read in lower case, the substations as they are
std::string source_name( std::string const &Name ) {
    if( catenary::substation const *station { nullptr }; substation_named( Name, station ) ) { return Name; }
    for( std::size_t index = 0; index < catenary_substation_size(); ++index ) {
        if( auto const *item { catenary_substation_get( index ) }; item != nullptr && same_name( item->name, Name ) ) { return item->name; }
    }
    return Name;
}

// zasilacz obwodu z podstacji nowej sieci: prostownik bez własnego wyłącznika (chronią odpływy), kabina - szyna bez źródła
bool substation_input( std::string const &Name, catenary_power::source_input &Item ) {
    catenary::substation const *station { nullptr };
    if( false == substation_named( Name, station ) ) { return false; }
    Item.parameters.name = Name;
    Item.parameters.voltage = station->voltage;
    Item.parameters.internal = station->internal;
    Item.parameters.trip_current = 0.0;
    Item.parameters.recuperation = station->recuperation;
    Item.section = station->cabin;
    std::ranges::copy( station->at, std::begin( Item.location ) );
    for( auto const &outlet : station->outlets ) {
        catenary_power::breaker breaker;
        breaker.name = Name + "." + outlet.name;
        breaker.trip_current = catenary::outlet_trip( *station, outlet );
        breaker.fast_timeout = outlet.reclose;
        breaker.repetition = outlet.repeat;
        breaker.slow_timeout = outlet.lockout;
        Item.outlets.push_back( breaker );
        Item.partners.push_back( outlet.partner );
    }
    return true;
}

// zasilacz, który naprawdę jest: podstacja albo kabina nowej sieci, albo zasilacz wpisany w scenerię (nie dorobiony przez symulator)
bool real_source( std::string const &Name ) {
    if( catenary::substation const *station { nullptr }; substation_named( Name, station ) ) { return true; }
    auto const *source { simulation::Powergrid.find( Name ) };
    return source != nullptr && false == source->IsAutogenerated;
}

// łańcuchy połączone ze sobą i grupy, które mają zasilacz. Numer spoza łańcuchów jest pomijany
class chain_groups {
public:
    explicit chain_groups( int const Count ) : count { Count }, root( static_cast<std::size_t>( Count ) ), live( static_cast<std::size_t>( Count ), 0 ) {
        std::iota( root.begin(), root.end(), 0 ); }
    bool contains( int const Chain ) const { return Chain >= 0 && Chain < count; }
    void join( int const A, int const B ) {
        if( contains( A ) && contains( B ) ) { root[ top( A ) ] = top( B ); }
    }
    void light( int const Chain ) {
        if( contains( Chain ) ) { live[ top( Chain ) ] = 1; }
    }
    bool lit( int const Chain ) { return live[ top( Chain ) ] != 0; }
private:
    int top( int Chain ) {
        while( root[ Chain ] != Chain ) {
            root[ Chain ] = root[ root[ Chain ] ];
            Chain = root[ Chain ];
        }
        return Chain;
    }
    int count;
    std::vector<int> root;
    std::vector<char> live;
};

// przęsła trybu uproszczonego: łańcuchy połączone ze sobą (odłącznikiem w dowolnym stanie, łącznikiem, zwartym przęsłem naprężenia)
// są razem; grupa bez prawdziwego zasilacza (także przez odłącznik z kablem odpływu) - uproszczona. Przęsło spoza łańcucha - wg nazwy
void mark_basic( std::vector<TTraction *> const &Spans, std::vector<catenary_power::span_input> const &Inputs,
                 std::vector<catenary_power::link_input> const &Links, name_map<std::vector<catenary_power::feed_input>> const &Feeds ) {
    State().basic.clear();
    chain_groups groups { static_cast<int>( catenary_chain_size() ) };
    for( auto const &link : Links ) { groups.join( Inputs[ link.a ].chain, Inputs[ link.b ].chain ); }
    for( auto const &input : Inputs ) {
        for( auto const other : input.parallel ) { groups.join( input.chain, Inputs[ other ].chain ); }
    }
    for( auto const &input : Inputs ) {
        if( real_source( input.power ) ) { groups.light( input.chain ); }
    }
    for( auto const &[ owner, list ] : Feeds ) {
        if( false == real_source( owner ) ) { continue; }
        for( auto const &feed : list ) { groups.light( Inputs[ feed.span ].chain ); }
    }
    for( std::size_t item = 0; item < Spans.size(); ++item ) {
        auto const chain { Inputs[ item ].chain };
        auto const fed { groups.contains( chain ) ? groups.lit( chain ) : real_source( Inputs[ item ].power ) };
        if( false == fed ) { State().basic.insert( Spans[ item ] ); }
    }
}

// numery przęseł albo ich łańcuchów
using span_numbers = std::unordered_map<TTraction const *, int>;
using feed_map = name_map<std::vector<catenary_power::feed_input>>;
using outlet_map = name_map<std::pair<std::string, int>>;    // odłącznik -> (podstacja, odpływ)

// numer przęsła; -1, gdy go nie ma
int number_of( span_numbers const &Numbers, TTraction const *Span ) {
    auto const found { Numbers.find( Span ) };
    return found != Numbers.end() ? found->second : -1;
}

// przęsła sieci w scenerii i liczby, po których poznaje się zmianę
std::vector<TTraction *> collect_spans() {
    std::vector<TTraction *> spans;
    for( auto *span : simulation::Traction.sequence() ) {
        if( span != nullptr && span->m_catenary ) { spans.push_back( span ); }
    }
    State().spancount = spans.size();
    State().tractioncount = simulation::Traction.sequence().size();
    State().sourcecount = simulation::Powergrid.sequence().size();
    return spans;
}

// przęsło jako gałąź obwodu
catenary_power::span_input span_branch( TTraction const &span, span_numbers const &index, span_numbers const &owners ) {
    catenary_power::span_input input;
    input.power = source_name( span.asPowerSupplyName );
    input.chain = number_of( owners, &span );
    copy_point( span.SceneryPoint( 0 ), input.ends[ 0 ] );
    copy_point( span.SceneryPoint( 1 ), input.ends[ 1 ] );
    for( int end = 0; end < 2; ++end ) {
        if( auto const found { index.find( span.hvNext[ end ] ) }; span.hvNext[ end ] != nullptr && found != index.end() ) {
            input.next[ end ] = found->second;
            input.nextend[ end ] = span.iNext[ end ];
        }
    }
    // bieżnia wspólna: lista zapętlona; licznik na wypadek listy, która nie wraca do tego przęsła
    auto const *other { span.hvParallel };
    for( int step = 0; other != nullptr && other != &span && step < 16; ++step, other = other->hvParallel ) {
        // przęsło naprężenia łańcuchów: tylko zwarte (łącznik 0640), izolowane - bez połączenia
        if( auto const otherchain { number_of( owners, other ) }; input.chain >= 0 && otherchain >= 0 && false == catenary_spans_shorted( input.chain, &span, otherchain, other ) ) { continue; }
        if( auto const found { index.find( other ) }; found != index.end() ) { input.parallel.push_back( found->second ); }
    }
    input.resistivity = span_resistivity( span );
    // izolator sekcyjny w środku przęsła: przerwa w przewodach jezdnych jako część długości (w planie)
    double from;
    double to;
    if( auto const plan { std::hypot( span.SceneryPoint( 1 ).x - span.SceneryPoint( 0 ).x, span.SceneryPoint( 1 ).z - span.SceneryPoint( 0 ).z ) }; plan > 1e-3 && catenary_span_contact_gap( span, from, to ) ) {
        input.gap[ 0 ] = std::clamp( from / plan, 0.0, 1.0 );
        input.gap[ 1 ] = std::clamp( to / plan, 0.0, 1.0 );
    }
    return input;
}

// odpływy podstacji z odłącznikami; zasilacze, których używają, dopisane do Used
outlet_map collect_outlets( name_map<bool> &used ) {
    outlet_map outletof;
    for( std::size_t index = 0; index < catenary_substation_size(); ++index ) {
        auto const *station { catenary_substation_get( index ) };
        if( station == nullptr ) { continue; }
        for( std::size_t outlet = 0; outlet < station->outlets.size(); ++outlet ) {
            if( false == station->outlets[ outlet ].disconnector.empty() ) {
                outletof.try_emplace( station->outlets[ outlet ].disconnector, station->name, static_cast<int>( outlet ) );
                used.try_emplace( station->name, true );
            }
        }
    }
    return outletof;
}

// the disconnector Name a feeder of a substation in the file File goes through: the one of that file, otherwise the first of another
// one, as with the cables between them; catenary_disconnector_size() - none
std::size_t disconnector_of_feeder( std::string const &Name, std::string const &File ) {
    auto found { catenary_disconnector_size() };
    for( std::size_t index = 0; index < catenary_disconnector_size(); ++index ) {
        if( auto const *item { catenary_disconnector_get( index ) }; item == nullptr || item->name != Name ) { continue; }
        if( catenary_disconnector_file( index ) == File ) { return index; }
        found = std::min( found, index );
    }
    return found;
}

// the disconnectors the feeders go through. A feeder with a disconnector which isn't there gives no current, so the log says it
std::unordered_set<std::size_t> feeder_disconnectors() {
    std::unordered_set<std::size_t> taken;
    for( std::size_t index = 0; index < catenary_substation_size(); ++index ) {
        auto const *station { catenary_substation_get( index ) };
        if( station == nullptr ) { continue; }
        for( auto const &outlet : station->outlets ) {
            if( outlet.disconnector.empty() ) { continue; }
            if( auto const found { disconnector_of_feeder( outlet.disconnector, catenary_substation_file( index ) ) }; found < catenary_disconnector_size() ) {
                taken.insert( found );
                continue;
            }
            ErrorLog( "Bad catenary: feeder \"" + station->name + "." + outlet.name + "\" goes through disconnector \"" + outlet.disconnector + "\", which isn't there" );
        }
    }
    return taken;
}

// zasilacz wpisany w scenerię
bool scenery_input( std::string const &name, catenary_power::source_input &item ) {
    // dorobiony przez symulator dla nazwy bez zasilacza: łańcuchy z nią są w trybie uproszczonym, nie zasila obwodu
    auto const *source { simulation::Powergrid.find( name ) };
    if( source == nullptr || source->IsAutogenerated ) { return false; }
    item.parameters.name = name;
    item.parameters.voltage = source->nominal_voltage();
    item.parameters.internal = source->internal_resistance();
    item.parameters.trip_current = source->max_output_current();
    item.parameters.fast_timeout = source->fast_fuse_timeout();
    item.parameters.repetition = source->fast_fuse_repetition();
    item.parameters.slow_timeout = source->slow_fuse_timeout();
    item.parameters.recuperation = source->recuperation();
    item.section = source->bSection;
    item.each_part = true;
    copy_point( source->location(), item.location );
    return true;
}

// zasilacze, do których odwołują się przęsła nowej sieci: podstacje i kabiny nowej sieci (wpis "substation"), a bez nich - stare
// wpisy "tractionpowersource" (stare scenerie)
std::vector<catenary_power::source_input> collect_sources( name_map<bool> const &Used ) {
    std::vector<catenary_power::source_input> sources;
    for( auto const &[ name, flag ] : Used ) {
        if( catenary_power::source_input station; substation_input( name, station ) ) {
            sources.push_back( station );
            continue;
        }
        if( catenary_power::source_input item; scenery_input( name, item ) ) { sources.push_back( item ); }
    }
    return sources;
}

// odłącznik z kablem zasilacza - przyłącze zasilacza przęsła po stronie "od"
void add_feed( std::size_t const item, catenary::disconnector const &data, span_numbers const &index, outlet_map const &outletof, feed_map &feeds ) {
    TTraction *from { nullptr };
    int fromend { 0 };
    if( false == catenary_disconnector_feed( item, from, fromend ) ) {
        ErrorLog( "Bad catenary: disconnector \"" + data.name + "\" points at a chain or a suspension which isn't there" );
        return;
    }
    auto const found { index.find( from ) };
    if( found == index.end() ) { return; }
    // odpływ podstacji, który go wskazuje; bez niego - zasilacz przęsła, wprost z szyny
    auto const outlet { outletof.find( data.name ) };
    auto const owner { outlet != outletof.end() ? outlet->second.first : source_name( from->asPowerSupplyName ) };
    feeds[ owner ].push_back( catenary_power::feed_input { found->second, fromend, data.state, outlet != outletof.end() ? outlet->second.second : -1 } );
}

// odłącznik między dwoma punktami łańcuchów jako końcami przęseł
void add_disconnector( std::size_t const item, catenary::disconnector const &data, span_numbers const &index, std::vector<catenary_power::link_input> &links ) {
    TTraction *from { nullptr };
    TTraction *to { nullptr };
    int fromend { 0 };
    int toend { 0 };
    if( false == catenary_disconnector_ends( item, from, fromend, to, toend ) ) {
        if( data.from_chain == data.to_chain && data.from_point == data.to_point ) {
            ErrorLog( "Bad catenary: disconnector \"" + data.name + "\" goes from \"" + data.from_point + "\" to itself with no section insulator there, it does nothing" );
        }
        else {
            ErrorLog( "Bad catenary: disconnector \"" + data.name + "\" points at a chain or a suspension which isn't there" );
        }
        return;
    }
    auto const a { index.find( from ) };
    auto const b { index.find( to ) };
    if( a == index.end() || b == index.end() ) { return; }
    catenary_power::link_input link;
    link.name = data.name;
    link.a = a->second;
    link.a_end = fromend;
    link.b = b->second;
    link.b_end = toend;
    link.state = data.state;
    links.push_back( link );
}

// the end of a span a disconnector with a cable stands at, and the wire there
struct cable_end {
    int span { -1 };
    int end { 0 };
    std::array<double, 3> place {};
};

bool cable_end_of( std::size_t const Item, catenary::disconnector const &Data, span_numbers const &Index, cable_end &End ) {
    TTraction *span { nullptr };
    if( false == catenary_disconnector_feed( Item, span, End.end ) || false == catenary_disconnector_point( Item, End.place.data() ) ) {
        ErrorLog( "Bad catenary: disconnector \"" + Data.name + "\" points at a chain or a suspension which isn't there" );
        return false;
    }
    End.span = number_of( Index, span );
    return End.span >= 0;
}

// a feeder cable: two aluminium cables of 500 mm² side by side (the technical design of the Przymłynie substation, 2023)
double constexpr kFeederCableSection { 1000.0 };

// a cable between two disconnectors: the catenary at one of them feeds that at the other while both are closed; an earthed one is
// a break and shorts its own side to the rails, as one with the cable of a feeder
void add_cable( std::size_t const A, std::size_t const B, span_numbers const &index, std::vector<catenary_power::link_input> &links ) {
    auto const &first { *catenary_disconnector_get( A ) };
    auto const &second { *catenary_disconnector_get( B ) };
    cable_end a;
    cable_end b;
    if( false == cable_end_of( A, first, index, a ) || false == cable_end_of( B, second, index, b ) ) { return; }
    auto const length { std::hypot( b.place[ 0 ] - a.place[ 0 ], b.place[ 2 ] - a.place[ 2 ] ) };
    auto const resistance { length * catenary_power::current_settings().aluminium / kFeederCableSection };
    links.push_back( { first.name + "-" + second.name, a.span, a.end, b.span, b.end, ( first.state == 0 && second.state == 0 ) ? 0 : 1, resistance } );
    if( first.state == 2 ) { links.push_back( { first.name, b.span, b.end, a.span, a.end, 2 } ); }
    if( second.state == 2 ) { links.push_back( { second.name, a.span, a.end, b.span, b.end, 2 } ); }
}

// a disconnector with a cable: of the feeder which points at it, to another disconnector, or of the power source of its span
void add_cable_or_feed( std::size_t const item, span_numbers const &index, outlet_map const &outletof, std::unordered_set<std::size_t> const &taken, feed_map &feeds, std::vector<catenary_power::link_input> &links ) {
    auto const &data { *catenary_disconnector_get( item ) };
    if( data.to_point == "-" && catenary_disconnector_cable_end( item ) >= catenary_disconnector_size() ) {
        add_feed( item, data, index, outletof, feeds );
        return;
    }
    if( taken.contains( item ) ) {
        ErrorLog( "Bad catenary: a feeder goes through disconnector \"" + data.name + "\", its cable can't go to another disconnector as well" );
        add_feed( item, data, index, outletof, feeds );
        return;
    }
    auto const other { catenary_disconnector_cable_end( item ) };
    if( other >= catenary_disconnector_size() ) {
        ErrorLog( "Bad catenary: the cable of disconnector \"" + data.name + "\" goes to \"" + data.to_point + "\", which isn't a disconnector with a free end of a cable" );
        return;
    }
    // once for the two of them; one of a feeder has been reported above
    if( item < other && false == taken.contains( other ) ) { add_cable( item, other, index, links ); }
}

// łączniki 0642 / 0648 (z innym łańcuchem) i 0650 / 0652 (przez linię 3 kV): zawsze zamknięte
void add_connections( span_numbers const &index, std::vector<catenary_power::link_input> &links ) {
    for( auto const &connection : catenary_connection_links() ) {
        auto const a { index.find( connection.a ) };
        auto const b { index.find( connection.b ) };
        if( a == index.end() || b == index.end() ) { continue; }
        catenary_power::link_input link;
        link.name = "connection";
        link.a = a->second;
        link.a_end = connection.a_end;
        link.b = b->second;
        link.b_end = connection.b_end;
        links.push_back( link );
    }
}

// obwód policzony: numery przęseł i zasilaczy, zerowy pobór. Zwraca liczbę przęseł w obwodzie
std::size_t keep_numbers( std::vector<TTraction *> const &spans ) {
    std::size_t kept { 0 };
    for( std::size_t item = 0; item < spans.size(); ++item ) {
        if( State().map.branch[ item ] < 0 && State().map.branch_after[ item ] < 0 ) {
            if( false == State().basic.contains( spans[ item ] ) ) { State().cut.insert( spans[ item ] ); }
            continue;
        }
        State().spans.emplace( spans[ item ], item );
        ++kept;
    }
    for( std::size_t item = 0; item < State().map.sources.size(); ++item ) { State().sources.try_emplace( State().map.sources[ item ], static_cast<int>( item ) ); }
    State().pending.assign( State().map.network.branches().size(), 0.0 );
    State().pending_b.assign( State().map.network.branches().size(), 0.0 );
    return kept;
}

void rebuild() {
    State().spans.clear();
    State().cut.clear();
    State().sources.clear();
    State().dirty = false;
    auto const spans { collect_spans() };
    span_numbers index;
    for( std::size_t item = 0; item < spans.size(); ++item ) { index.emplace( spans[ item ], static_cast<int>( item ) ); }
    // łańcuchy przęseł: końce łączą się w obrębie łańcucha, z innymi - łącznikami, odłącznikami i zwartym przęsłem naprężenia
    span_numbers owners;
    catenary_span_chains( owners );
    std::vector<catenary_power::span_input> inputs;
    inputs.reserve( spans.size() );
    for( auto const *span : spans ) { inputs.push_back( span_branch( *span, index, owners ) ); }
    // Odpływ podstacji wchodzi w sieć przez odłącznik z kablem zasilacza, który wskazuje
    name_map<bool> used;
    for( auto const &input : inputs ) { used.try_emplace( input.power, true ); }
    auto const outletof { collect_outlets( used ) };
    auto const taken { feeder_disconnectors() };
    auto sources { collect_sources( used ) };
    // odłączniki: punkty łańcuchów jako końce przęseł; z kablem zasilacza - przyłącze zasilacza przęsła po stronie "od"
    std::vector<catenary_power::link_input> links;
    feed_map feeds;
    State().disconnectors = catenary_disconnector_generation();
    for( std::size_t item = 0; item < catenary_disconnector_size(); ++item ) {
        auto const *data { catenary_disconnector_get( item ) };
        if( data == nullptr ) { continue; }
        if( data->to_chain == "cable" ) { add_cable_or_feed( item, index, outletof, taken, feeds, links ); }
        else { add_disconnector( item, *data, index, links ); }
    }
    add_connections( index, links );
    for( auto &source : sources ) {
        if( auto const found { feeds.find( source.parameters.name ) }; found != feeds.end() ) { source.feeds = found->second; }
    }
    mark_basic( spans, inputs, links, feeds );
    auto const previous { State().map.network.sources() };
    auto const breakers { State().map.network.breakers() };
    catenary_power::build( inputs, sources, State().map, previous, links, breakers );
    auto const kept { keep_numbers( spans ) };
    if( false == spans.empty() ) {
        WriteLog( std::format( "Catenary power: {} of {} spans in the circuit, {} nodes, {} feeders, {} spans without a substation (nominal voltage of the chain), {} cut off from theirs (no voltage)",
            kept, spans.size(), State().map.network.nodes(), State().map.network.sources().size(), State().basic.size(), State().cut.size() ) );
    }
}

// zmiana parametrów zasilacza (edytor): przebudowa, bo zmienia się rozkład obwodu
bool sources_changed() {
    for( auto const &item : State().map.network.sources() ) {
        if( item.earth ) { continue; }
        // podstacje nowej sieci: zmiana podbija licznik odłączników (przebudowa i tak)
        if( catenary::substation const *station { nullptr }; substation_named( item.name, station ) ) { continue; }
        auto const *source { simulation::Powergrid.find( item.name ) };
        if( source == nullptr
         || source->nominal_voltage() != item.voltage
         || std::max( 1.0e-4, source->internal_resistance() ) != item.internal
         || source->max_output_current() != item.trip_current
         || source->recuperation() != item.recuperation ) {
            return true;
        }
    }
    return false;
}

} // namespace

void catenary_power_changed() {
    State().dirty = true;
    // przęsła mogły zniknąć: żadnych wskaźników do nich do przebudowy
    State().spans.clear();
    State().cut.clear();
    State().basic.clear();
}

namespace {

// obwód przebudowany, gdy coś się zmieniło (zgłoszone albo widoczne po liczbie przęseł, zasilaczy, stanie odłączników)
void refresh() {
    if( State().dirty
     || State().disconnectors != catenary_disconnector_generation()
     || State().sourcecount != simulation::Powergrid.sequence().size()
     || sources_changed() ) {
        rebuild();
    }
    else {
        // sceneria bez nowej sieci i bez nowych przęseł od ostatniego razu: nie ma czego liczyć
        if( State().spancount == 0 && State().tractioncount == simulation::Traction.sequence().size() ) { return; }
        // przęsła dodane albo usunięte bez zgłoszenia: liczba się nie zgadza
        std::size_t count { 0 };
        for( auto const *span : simulation::Traction.sequence() ) {
            if( span != nullptr && span->m_catenary ) { ++count; }
        }
        if( count != State().spancount ) { rebuild(); }
        State().tractioncount = simulation::Traction.sequence().size();
    }
}

} // namespace

void catenary_power_update( double const Dt ) {
    if( Dt <= 0.0 ) { return; }
    refresh();
    if( State().spans.empty() ) { return; }
    auto &circuit { State().map.network };
    circuit.clear_loads();
    for( std::size_t item = 0; item < State().pending.size(); ++item ) {
        if( State().pending[ item ] == 0.0 ) { continue; }
        // pobór w miejscu wynikającym z części na koniec b (kilka pojazdów na gałęzi - średnie miejsce)
        circuit.add_load( static_cast<int>( item ), State().pending[ item ], State().pending_b[ item ] / State().pending[ item ] );
    }
    std::ranges::fill( State().pending, 0.0 );
    std::ranges::fill( State().pending_b, 0.0 );
    circuit.solve( Dt );
}

bool catenary_power_voltage( TTraction const &Span, double const Current, double const Along, double &Voltage ) {
    if( State().dirty ) { return false; }
    if( State().basic.contains( &Span ) ) {
        Voltage = Span.NominalVoltage;
        return true;
    }
    if( State().cut.contains( &Span ) ) {
        Voltage = 0.0;
        return true;
    }
    auto const found { State().spans.find( &Span ) };
    if( found == State().spans.end() ) { return false; }
    int branch { -1 };
    double position { 0.5 };
    if( false == State().map.locate( found->second, Along < 0.0 ? 0.5 : Along, branch, position ) ) {
        // część przęsła za izolatorem bez zasilacza (np. sekcja bez zasilania)
        Voltage = 0.0;
        return true;
    }
    State().pending[ branch ] += Current;
    State().pending_b[ branch ] += Current * position;
    Voltage = State().map.network.branch_voltage_at( branch, position, Current );
    return true;
}

bool catenary_power_feeder_state( std::string const &Name, catenary_power_feeder &Feeder ) {
    auto const found { State().sources.find( source_name( Name ) ) };
    if( found == State().sources.end() ) { return false; }
    auto const &item { State().map.network.sources()[ found->second ] };
    Feeder.current = item.current;
    Feeder.voltage = item.output;
    Feeder.tripped = item.tripped;
    Feeder.locked = item.locked;
    Feeder.conducting = item.conducting;
    Feeder.timer = item.tripped ? item.timer : 0.0;
    Feeder.trips = item.trips;
    return true;
}

bool catenary_power_basic( TTraction const &Span ) {
    refresh();
    return State().basic.contains( &Span );
}

int catenary_power_island_near( TTraction const &Span, glm::dvec3 const &Point, bool &Earthed ) {
    Earthed = false;
    refresh();
    auto const found { State().spans.find( &Span ) };
    if( found == State().spans.end() ) { return -1; }
    auto &circuit { State().map.network };
    circuit.prepare();
    // miejsce na przęśle: rzut punktu na odcinek od końca 0 do końca 1
    auto const chord { Span.pPoint2 - Span.pPoint1 };
    auto const length { glm::dot( chord, chord ) };
    auto const along { length > 1e-6 ? std::clamp( glm::dot( Point - Span.pPoint1, chord ) / length, 0.0, 1.0 ) : 0.5 };
    int branch { -1 };
    if( double position { 0.5 }; false == State().map.locate( found->second, along, branch, position ) || branch < 0
     || branch >= static_cast<int>( circuit.branches().size() ) ) { return -1; }
    auto const node { circuit.branches()[ branch ].a };
    Earthed = circuit.island_earthed( node );
    // numer od odpływu sekcji, nie od kolejności wysp (użytkownik 2026-12-13: odpięty odłącznikiem tor przestawiał kolory połowy
    // scenerii): FNV-1a nazwy podstacji i numer odpływu
    if( circuit.island_feed( node ).empty() || State().map.section[ node ] < 0 ) { return -1; }
    auto const &feed { State().map.feeds[ State().map.section[ node ] ] };
    std::uint32_t hash { 2166136261u };
    for( auto const letter : feed.source ) {
        hash ^= static_cast<unsigned char>( letter );
        hash *= 16777619u;
    }
    // the outlets of a substation: consecutive numbers, which the editor paints in hues far from each other
    return static_cast<int>( ( hash & 0x3fffffffu ) + static_cast<std::uint32_t>( feed.outlet + 1 ) );
}

bool catenary_power_outlet_state( std::string_view const Name, catenary_power_outlet &Outlet ) {
    for( auto const &item : State().map.network.breakers() ) {
        if( item.name != Name ) { continue; }
        Outlet.current = item.current;
        Outlet.tripped = item.tripped;
        Outlet.locked = item.locked;
        Outlet.shorted = item.shorted;
        Outlet.timer = item.tripped ? item.timer : 0.0;
        Outlet.trips = item.trips;
        return true;
    }
    return false;
}
