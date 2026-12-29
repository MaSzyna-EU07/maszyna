/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// Catenary: the spans of the new catenary and the power supplies of the scenery as a direct current circuit. Described in world/catenary_power_scene.h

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
    std::unordered_map<TTraction const *, std::size_t> spans;  // span in the circuit -> number of the span in map
    // simple mode (user 2026-11-30): spans of chains without a real power supply (no substation / cabin of the new catenary nor
    // a power supply written in the scenery), not connected with such ones; they have the nominal voltage of the chain (0 - a track without current), disconnectors do nothing
    std::unordered_set<TTraction const *> basic;
    // spans of the chains which do have a substation, a section cabin or a power source of the scenery, or a connection to such ones, but
    // are cut off from it (an open disconnector, a feeder with none): no voltage, rather than the nominal one of the chain
    std::unordered_set<TTraction const *> cut;
    name_map<int> sources;              // name of a power supply -> source of the circuit
    std::vector<double> pending;                               // load reported since the last step, by branches
    std::vector<double> pending_b;                             // its part which falls to the end b of the branch
    bool dirty { true };
    std::size_t disconnectors { 0 };                           // counter of the changes of the disconnectors (catenary_disconnector_generation)
    std::size_t spancount { 0 };
    std::size_t tractioncount { 0 };                           // spans of the scenery along with the old wires
    int countdue { 0 };                                         // steps to the next count of the spans, while their number in the scenery stays
    std::size_t sourcecount { 0 };
};

power_state &
State() {
    static power_state instance;
    return instance;
}

// resistance of a span per metre: contact and messenger wires in parallel (of the type of the catenary), without a type - of the entry of the span
double span_resistivity( TTraction const &Span ) {
    auto const &config { catenary_power::current_settings() };
    if( auto const symbol { catenary_span_symbol( Span ) }; false == symbol.empty() ) {
        if( auto const *definition { catenary::types().find( symbol ) }; definition != nullptr ) {
            auto const aluminium { Span.Material == 2 };
            // sections in mm², resistivity in Ω·mm²/m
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

// substation or cabin of the new catenary of this name (the first one of the files of the catenary)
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

// power supply of the circuit from a substation of the new catenary: a rectifier without a breaker of its own (the outlets protect it), a cabin - a busbar without a source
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

// power supply which really exists: a substation or a cabin of the new catenary, or one written in the scenery (not made up by the simulator)
bool real_source( std::string const &Name ) {
    if( catenary::substation const *station { nullptr }; substation_named( Name, station ) ) { return true; }
    auto const *source { simulation::Powergrid.find( Name ) };
    return source != nullptr && false == source->IsAutogenerated;
}

// chains connected with each other and the groups which have a power supply. A number outside the chains is left out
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

// spans of the simple mode: chains connected with each other (with a disconnector in any state, a link, a short-circuited overlap)
// go together; a group without a real power supply (through a disconnector with a cable of an outlet too) - a simple one. A span outside a chain - by its name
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

// numbers of spans or of their chains
using span_numbers = std::unordered_map<TTraction const *, int>;
using feed_map = name_map<std::vector<catenary_power::feed_input>>;
using outlet_map = name_map<std::pair<std::string, int>>;    // disconnector -> (substation, outlet)

// number of a span; -1 when there is none
int number_of( span_numbers const &Numbers, TTraction const *Span ) {
    auto const found { Numbers.find( Span ) };
    return found != Numbers.end() ? found->second : -1;
}

// spans of the catenary in the scenery and the numbers by which a change is recognised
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

// span as a branch of the circuit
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
    // common running: a circular list; the counter is for a list which doesn't come back to this span
    auto const *other { span.hvParallel };
    for( int step = 0; other != nullptr && other != &span && step < 16; ++step, other = other->hvParallel ) {
        // overlap of chains: only a short-circuited one (link 0640), an insulated one - no connection
        if( auto const otherchain { number_of( owners, other ) }; input.chain >= 0 && otherchain >= 0 && false == catenary_spans_shorted( input.chain, &span, otherchain, other ) ) { continue; }
        if( auto const found { index.find( other ) }; found != index.end() ) { input.parallel.push_back( found->second ); }
    }
    input.resistivity = span_resistivity( span );
    // section insulator in the middle of a span: the gap in the contact wires as a part of the length (in the plan)
    double from;
    double to;
    if( auto const plan { std::hypot( span.SceneryPoint( 1 ).x - span.SceneryPoint( 0 ).x, span.SceneryPoint( 1 ).z - span.SceneryPoint( 0 ).z ) }; plan > 1e-3 && catenary_span_contact_gap( span, from, to ) ) {
        input.gap[ 0 ] = std::clamp( from / plan, 0.0, 1.0 );
        input.gap[ 1 ] = std::clamp( to / plan, 0.0, 1.0 );
    }
    return input;
}

// outlets of the substations with disconnectors; the power supplies they use are added to Used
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
std::size_t disconnector_of_feeder( std::string_view const Name, std::string_view const File ) {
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

// power supply written in the scenery
bool scenery_input( std::string const &name, catenary_power::source_input &item ) {
    // made up by the simulator for a name without a power supply: the chains with it are in the simple mode, it doesn't supply the circuit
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

// power supplies which the spans of the new catenary refer to: substations and cabins of the new catenary (entry "substation"), and without them - the old
// entries "tractionpowersource" (old sceneries)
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

// disconnector with a cable of a power supply - connection of the power supply of the span on the side "from"
void add_feed( std::size_t const item, catenary::disconnector const &data, span_numbers const &index, outlet_map const &outletof, feed_map &feeds ) {
    TTraction *from { nullptr };
    int fromend { 0 };
    if( false == catenary_disconnector_feed( item, from, fromend ) ) {
        ErrorLog( "Bad catenary: disconnector \"" + data.name + "\" points at a chain or a suspension which isn't there" );
        return;
    }
    auto const found { index.find( from ) };
    if( found == index.end() ) { return; }
    // outlet of a substation which names it; without one - the power supply of the span, right from the busbar
    auto const outlet { outletof.find( data.name ) };
    auto const owner { outlet != outletof.end() ? outlet->second.first : source_name( from->asPowerSupplyName ) };
    feeds[ owner ].push_back( catenary_power::feed_input { found->second, fromend, data.state, outlet != outletof.end() ? outlet->second.second : -1 } );
}

// disconnector between two points of chains as the ends of spans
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
    links.emplace_back( first.name + "-" + second.name, a.span, a.end, b.span, b.end, ( first.state == 0 && second.state == 0 ) ? 0 : 1, resistance );
    if( first.state == 2 ) { links.emplace_back( first.name, b.span, b.end, a.span, a.end, 2 ); }
    if( second.state == 2 ) { links.emplace_back( second.name, a.span, a.end, b.span, b.end, 2 ); }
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

// links 0642 / 0648 (with another chain) and 0650 / 0652 (through a 3 kV line): always closed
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

// the circuit is computed: numbers of the spans and of the power supplies, zero load. Returns the number of the spans in the circuit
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
    // chains of the spans: ends are joined within a chain, with other ones - by links, disconnectors and a short-circuited overlap
    span_numbers owners;
    catenary_span_chains( owners );
    std::vector<catenary_power::span_input> inputs;
    inputs.reserve( spans.size() );
    for( auto const *span : spans ) { inputs.push_back( span_branch( *span, index, owners ) ); }
    // An outlet of a substation enters the catenary through the disconnector with a cable of a power supply which it names
    name_map<bool> used;
    for( auto const &input : inputs ) { used.try_emplace( input.power, true ); }
    auto const outletof { collect_outlets( used ) };
    auto const taken { feeder_disconnectors() };
    auto sources { collect_sources( used ) };
    // disconnectors: points of the chains as the ends of spans; with a cable of a power supply - connection of the power supply of the span on the side "from"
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

// change of the parameters of a power supply (editor): the circuit is rebuilt, as its solution changes
bool sources_changed() {
    for( auto const &item : State().map.network.sources() ) {
        if( item.earth ) { continue; }
        // substations of the new catenary: a change raises the counter of the disconnectors (rebuilt anyway)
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
    // the spans may have disappeared: no pointers to them until it is rebuilt
    State().spans.clear();
    State().cut.clear();
    State().basic.clear();
}

namespace {

int constexpr kCountEvery { 50 };   // steps

// circuit rebuilt when something changed (reported or seen in the number of the spans, of the power supplies, the state of the disconnectors)
void refresh() {
    if( State().dirty
     || State().disconnectors != catenary_disconnector_generation()
     || State().sourcecount != simulation::Powergrid.sequence().size()
     || sources_changed() ) {
        rebuild();
    }
    else {
        // scenery without the new catenary and without new spans since the last time: there is nothing to compute
        if( State().spancount == 0 && State().tractioncount == simulation::Traction.sequence().size() ) { return; }
        // spans added or removed without a report: the number doesn't agree. going through all the wires of a large scenery takes long
        // for every step, so with as many of them in the scenery as before only once in a while
        if( State().tractioncount == simulation::Traction.sequence().size() ) {
            --State().countdue;
            if( State().countdue > 0 ) { return; }
        }
        State().countdue = kCountEvery;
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
        // load at the place by its part which falls to the end b (several vehicles on a branch - the mean place)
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
        // part of a span behind an insulator without a power supply (e.g. a section without supply)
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
    // place on the span: the point projected onto the section from the end 0 to the end 1
    auto const chord { Span.pPoint2 - Span.pPoint1 };
    auto const length { glm::dot( chord, chord ) };
    auto const along { length > 1e-6 ? std::clamp( glm::dot( Point - Span.pPoint1, chord ) / length, 0.0, 1.0 ) : 0.5 };
    int branch { -1 };
    if( double position { 0.5 }; false == State().map.locate( found->second, along, branch, position ) || branch < 0
     || branch >= static_cast<int>( circuit.branches().size() ) ) { return -1; }
    auto const node { circuit.branches()[ branch ].a };
    Earthed = circuit.island_earthed( node );
    // number from the feeder of the section, not from the order of the islands (user 2026-12-13: a track disconnected with a disconnector changed
    // the colours of half of the scenery): FNV-1a of the name of the substation and the number of the feeder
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
