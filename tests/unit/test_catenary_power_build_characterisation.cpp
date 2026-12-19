#include "stdafx.h"
#include "doctest.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <iterator>
#include <limits>
#include <map>
#include <numeric>
#include <random>
#include <string>
#include <vector>

#include "world/catenary_power.h"

// characterisation of catenary_power::build (world/catenary_power.cpp): the circuit made of the spans, the sources and the
// disconnectors of generated networks, read into a text (the nodes, the branches with their resistances and breakers, the sources,
// the breakers, the islands, the map of the spans). The networks are drawn with a generator of a fixed seed: spans of the same
// name of the source and of a section, of chains, gaps of the insulators, ends close to each other and far, links and feeds of
// every state and some which point nowhere, the states of the sources and the breakers kept from an earlier circuit

namespace legacy {

using namespace catenary_power;

double const kSwitchResistance { 5.0e-4 };

namespace {

std::size_t find_root( std::vector<std::size_t> &Parent, std::size_t Item ) {
    while( Parent[ Item ] != Item ) {
        Parent[ Item ] = Parent[ Parent[ Item ] ];
        Item = Parent[ Item ];
    }
    return Item;
}

double distance( double const *A, double const *B ) {
    return std::sqrt( ( A[ 0 ] - B[ 0 ] ) * ( A[ 0 ] - B[ 0 ] ) + ( A[ 1 ] - B[ 1 ] ) * ( A[ 1 ] - B[ 1 ] ) + ( A[ 2 ] - B[ 2 ] ) * ( A[ 2 ] - B[ 2 ] ) );
}

// bieżnia wspólna zwartych przęseł A i B (numery ItemA, ItemB): końce do 3 m od siebie łączone w jeden węzeł; gdy żadne nie są
// tak blisko (przęsła naprężenia na słupach przesuniętych względem siebie, użytkownik 2026-12-13: łącznik 0640 był, prąd nie szedł) -
// najbliższa para końców, jak łącznik między nimi
template <typename Join_>
void join_parallel( span_input const &A, std::size_t const ItemA, span_input const &B, std::size_t const ItemB, Join_ const &Join ) {
    auto joined { false };
    auto nearest { std::numeric_limits<double>::max() };
    std::pair<int, int> pair { 0, 0 };
    for( int end = 0; end < 2; ++end ) {
        for( int otherend = 0; otherend < 2; ++otherend ) {
            auto const gap { distance( A.ends[ end ].data(), B.ends[ otherend ].data() ) };
            if( gap < 3.0 ) {
                Join( ItemA * 2 + end, ItemB * 2 + otherend );
                joined = true;
            }
            if( gap < nearest ) {
                nearest = gap;
                pair = { end, otherend };
            }
        }
    }
    if( false == joined ) { Join( ItemA * 2 + pair.first, ItemB * 2 + pair.second ); }
}

} // namespace

void build( std::vector<span_input> const &Spans, std::vector<source_input> const &Sources, mapping &Result, std::vector<source> const &Previous, std::vector<link_input> const &Links, std::vector<breaker> const &PreviousBreakers ) {
    auto const &config { current_settings() };
    auto &network { Result.network };
    network.clear();
    Result.branch.assign( Spans.size(), -1 );
    Result.branch_after.assign( Spans.size(), -1 );
    Result.sources.clear();
    Result.spans = Spans;
    if( Spans.empty() ) { return; }
    std::map<std::string, std::size_t, std::less<>> named;
    for( std::size_t index = 0; index < Sources.size(); ++index ) { named.emplace( Sources[ index ].parameters.name, index ); }
    auto const section = [ & ]( std::string const &Name ) {
        auto const found { named.find( Name ) };
        return found != named.end() && Sources[ found->second ].section;
    };
    auto const gapped = []( span_input const &Span ) { return Span.gap[ 0 ] >= 0.0 && Span.gap[ 1 ] > Span.gap[ 0 ]; };
    auto const joined = [ & ]( span_input const &A, span_input const &B ) {
        // przęsła łańcuchów: w obrębie łańcucha zawsze (granica elektryczna to przerwa izolatora), między łańcuchami - nie (tylko
        // łączniki i odłączniki)
        if( A.chain >= 0 || B.chain >= 0 ) { return A.chain == B.chain; }
        // przęsło z izolatorem: granica elektryczna w jego przerwie, z sąsiadami łączy się zawsze
        return A.power == B.power || section( A.power ) || section( B.power ) || gapped( A ) || gapped( B );
    };
    // bieżnia wspólna: przęsła łańcuchów - podane tylko dla zwartych; bez łańcucha - przy tej samej nazwie zasilacza
    auto const shorted = []( span_input const &A, span_input const &B ) {
        return ( A.chain >= 0 && B.chain >= 0 ) || A.power == B.power;
    };
    // końce przęseł (przęsło * 2 + koniec) łączone w węzły
    auto const count { Spans.size() };
    std::vector<std::size_t> parent( count * 2 );
    std::iota( parent.begin(), parent.end(), 0 );
    auto const join = [ &parent ]( std::size_t const A, std::size_t const B ) { parent[ find_root( parent, A ) ] = find_root( parent, B ); };
    for( std::size_t item = 0; item < count; ++item ) {
        auto const &span { Spans[ item ] };
        for( int end = 0; end < 2; ++end ) {
            auto const next { span.next[ end ] };
            if( next < 0 || next >= static_cast<int>( count ) || false == joined( span, Spans[ next ] ) ) { continue; }
            join( item * 2 + end, static_cast<std::size_t>( next ) * 2 + span.nextend[ end ] );
        }
        for( auto const other : span.parallel ) {
            if( other < 0 || other >= static_cast<int>( count ) || other == static_cast<int>( item ) || false == shorted( span, Spans[ other ] ) ) { continue; }
            join_parallel( span, item, Spans[ other ], static_cast<std::size_t>( other ), join );
        }
    }
    std::map<std::size_t, int> nodes;
    auto const node_of = [ & ]( std::size_t const Item ) {
        auto const top { find_root( parent, Item ) };
        auto found { nodes.find( top ) };
        if( found == nodes.end() ) { found = nodes.emplace( top, network.add_node() ).first; }
        return found->second;
    };
    std::vector<int> branches( count );
    std::vector after( count, -1 );
    for( std::size_t item = 0; item < count; ++item ) {
        auto const &span { Spans[ item ] };
        auto const length { distance( span.ends[ 0 ].data(), span.ends[ 1 ].data() ) };
        auto const perm { span.resistivity + config.rail * 1.0e-3 };
        if( span.gap[ 0 ] >= 0.0 && span.gap[ 1 ] > span.gap[ 0 ] ) {
            // izolator sekcyjny: dwie gałęzie, od końców do brzegów przerwy (brzegi to osobne węzły - przerwa w obwodzie)
            auto const g0 { std::clamp( span.gap[ 0 ], 0.0, 1.0 ) };
            auto const g1 { std::clamp( span.gap[ 1 ], 0.0, 1.0 ) };
            branches[ item ] = network.add_branch( node_of( item * 2 ), network.add_node(), length * g0 * perm );
            after[ item ] = network.add_branch( network.add_node(), node_of( item * 2 + 1 ), length * ( 1.0 - g1 ) * perm );
            continue;
        }
        branches[ item ] = network.add_branch( node_of( item * 2 ), node_of( item * 2 + 1 ), length * perm );
    }
    // części sieci (końce połączone przęsłami i odłącznikami): kabina sekcyjna bez przyłączy wchodzi w każdą z nich
    auto whole { parent };
    for( std::size_t item = 0; item < count; ++item ) {
        if( false == gapped( Spans[ item ] ) ) { whole[ find_root( whole, item * 2 ) ] = find_root( whole, item * 2 + 1 ); }
    }
    auto const linked = [ & ]( link_input const &Link ) {
        return Link.a >= 0 && Link.b >= 0 && Link.a < static_cast<int>( count ) && Link.b < static_cast<int>( count );
    };
    for( auto const &link : Links ) {
        if( false == linked( link ) ) { continue; }
        whole[ find_root( whole, static_cast<std::size_t>( link.a ) * 2 + link.a_end ) ] = find_root( whole, static_cast<std::size_t>( link.b ) * 2 + link.b_end );
    }
    // miejsca kabla bez przyłączy: zasilacz - jedno, najbliższe; kabina - najbliższe w każdej części (zasilacz, część) -> (odległość, koniec)
    std::map<std::pair<std::size_t, std::size_t>, std::pair<double, std::size_t>> nearest;
    for( std::size_t item = 0; item < count; ++item ) {
        auto const found { named.find( Spans[ item ].power ) };
        if( found == named.end() || false == Sources[ found->second ].feeds.empty() ) { continue; }
        auto const &input { Sources[ found->second ] };
        // przęsło z izolatorem: jego zasilacz to część przed przerwą (koniec 0); koniec 1 należy już do sekcji za izolatorem
        for( int end = 0; end < ( gapped( Spans[ item ] ) ? 1 : 2 ); ++end ) {
            auto const key { std::make_pair( found->second, input.section ? find_root( whole, item * 2 + end ) : std::size_t { 0 } ) };
            auto const gap { distance( Spans[ item ].ends[ end ].data(), input.location.data() ) };
            auto place { nearest.find( key ) };
            if( place == nearest.end() || gap < place->second.first ) { nearest[ key ] = { gap, item * 2 + end }; }
        }
    }
    std::map<std::size_t, int> buses;    // zasilacz -> węzeł jego szyny
    auto const bus_of = [ & ]( std::size_t const Source ) {
        auto bus { buses.find( Source ) };
        if( bus != buses.end() ) { return bus->second; }
        auto const &input { Sources[ Source ] };
        bus = buses.emplace( Source, network.add_node() ).first;
        if( false == input.section ) {
            auto item { input.parameters };
            item.node = bus->second;
            for( auto const &kept : Previous ) {
                if( kept.name != item.name ) { continue; }
                item.tripped = kept.tripped;
                item.locked = kept.locked;
                item.timer = kept.timer;
                item.trips = kept.trips;
                item.conducting = kept.conducting;
            }
            network.add_source( item );
            Result.sources.push_back( item.name );
        }
        return bus->second;
    };
    // wyłączniki odpływów: wszystkie odpływy zasilaczy, stan ze starego obwodu po nazwie
    std::map<std::pair<std::size_t, std::size_t>, int> outlets;
    for( std::size_t index = 0; index < Sources.size(); ++index ) {
        for( std::size_t outlet = 0; outlet < Sources[ index ].outlets.size(); ++outlet ) {
            auto item { Sources[ index ].outlets[ outlet ] };
            for( auto const &kept : PreviousBreakers ) {
                if( kept.name != item.name ) { continue; }
                item.tripped = kept.tripped;
                item.locked = kept.locked;
                item.timer = kept.timer;
                item.trips = kept.trips;
                item.shorted = kept.shorted;
            }
            outlets[ { index, outlet } ] = network.add_breaker( item );
        }
    }
    for( std::size_t index = 0; index < Sources.size(); ++index ) {
        for( std::size_t outlet = 0; outlet < Sources[ index ].partners.size() && outlet < Sources[ index ].outlets.size(); ++outlet ) {
            auto const &partner { Sources[ index ].partners[ outlet ] };
            if( partner.empty() ) { continue; }
            auto &breakers { network.breakers() };
            for( std::size_t other = 0; other < breakers.size(); ++other ) {
                if( breakers[ other ].name == partner ) { breakers[ outlets[ { index, outlet } ] ].partner = static_cast<int>( other ); }
            }
        }
    }
    auto const outlet_of = [ & ]( std::size_t const Source, int const Outlet ) {
        auto const found { outlets.find( { Source, static_cast<std::size_t>( std::max( Outlet, 0 ) ) } ) };
        return ( Outlet >= 0 && found != outlets.end() ) ? found->second : -1;
    };
    for( auto const &[ key, place ] : nearest ) {
        network.add_branch( bus_of( key.first ), node_of( place.second ), Sources[ key.first ].section ? config.cabin : config.feeder,
            outlet_of( key.first, Sources[ key.first ].outlets.empty() ? -1 : 0 ) );
    }
    // przyłącza: zamknięte - kabel; uszynione - koniec przęsła zwarty z szynami; otwarte - nic
    for( std::size_t index = 0; index < Sources.size(); ++index ) {
        for( auto const &feed : Sources[ index ].feeds ) {
            if( feed.span < 0 || feed.span >= static_cast<int>( count ) ) { continue; }
            auto const node { node_of( static_cast<std::size_t>( feed.span ) * 2 + feed.end ) };
            if( feed.state == 0 ) { network.add_branch( bus_of( index ), node, Sources[ index ].section ? config.cabin : config.feeder, outlet_of( index, feed.outlet ) ); }
            else if( feed.state == 2 ) {
                source earth;
                earth.name = "earth:" + Sources[ index ].parameters.name;
                earth.node = node;
                earth.voltage = 0.0;
                earth.internal = kSwitchResistance;
                earth.recuperation = true;
                earth.earth = true;
                network.add_source( earth );
                Result.sources.push_back( earth.name );
            }
        }
    }
    // odłączniki: zamknięty - gałąź, uszyniony - strona B zwarta z szynami (źródło 0 V przyjmujące prąd w obie strony, bez wyłącznika)
    for( auto const &link : Links ) {
        if( false == linked( link ) ) { continue; }
        auto const a { node_of( static_cast<std::size_t>( link.a ) * 2 + link.a_end ) };
        auto const b { node_of( static_cast<std::size_t>( link.b ) * 2 + link.b_end ) };
        if( link.state == 0 ) { network.add_branch( a, b, kSwitchResistance ); }
        else if( link.state == 2 ) {
            source earth;
            earth.name = "earth:" + link.name;
            earth.node = b;
            earth.voltage = 0.0;
            earth.internal = kSwitchResistance;
            earth.recuperation = true;
            earth.earth = true;
            network.add_source( earth );
            Result.sources.push_back( earth.name );
        }
    }
    // w obwodzie tylko przęsła części z zasilaczem; reszta (np. nazwa zasilacza bez wpisu w scenerii) po staremu. Wyłączniki odpływów
    // liczone jako załączone: część za wybitym odpływem jest w obwodzie (bez napięcia), nie po staremu
    std::vector<char> tripped;
    for( auto &item : network.breakers() ) { tripped.push_back( item.tripped ? 1 : 0 ); item.tripped = false; }
    network.prepare();
    for( std::size_t item = 0; item < count; ++item ) {
        auto const &first { network.branches()[ branches[ item ] ] };
        if( network.island_powered( first.a ) ) { Result.branch[ item ] = branches[ item ]; }
        if( after[ item ] >= 0 && network.island_powered( network.branches()[ after[ item ] ].b ) ) { Result.branch_after[ item ] = after[ item ]; }
    }
    if( std::ranges::any_of( tripped, []( char const Flag ) { return Flag != 0; } ) ) {
        for( std::size_t item = 0; item < tripped.size(); ++item ) { network.breakers()[ item ].tripped = ( tripped[ item ] != 0 ); }
        network.invalidate();
    }
}

} // namespace legacy

namespace {

using namespace catenary_power;

struct scenario {
    std::vector<span_input> spans;
    std::vector<source_input> sources;
    std::vector<link_input> links;
    std::vector<source> previous;
    std::vector<breaker> previous_breakers;
};

struct draw {
    std::mt19937 generator;
    int pick( int const Bound ) { return static_cast<int>( generator() % static_cast<unsigned>( Bound ) ); }
    bool chance( int const Percent ) { return pick( 100 ) < Percent; }
};

std::string const kNames[] { "A", "B", "C", "S", "Z" };

scenario make_scenario( draw &Draw ) {
    scenario result;
    auto const count { Draw.pick( 13 ) };
    auto const chains { Draw.chance( 50 ) };
    double const xs[] { 0.0, 1.0, 2.0, 3.0, 50.0, 100.0, 101.5 };
    for( int index = 0; index < count; ++index ) {
        span_input span;
        span.power = kNames[ Draw.pick( 5 ) ];
        for( auto &end : span.ends ) { end = { xs[ Draw.pick( 7 ) ], static_cast<double>( Draw.pick( 3 ) ), static_cast<double>( Draw.pick( 2 ) ) * 4.0 }; }
        for( int end = 0; end < 2; ++end ) {
            span.next[ end ] = Draw.chance( 70 ) ? Draw.pick( count + 1 ) : -1;
            span.nextend[ end ] = Draw.pick( 2 );
        }
        if( Draw.chance( 35 ) ) {
            for( auto other = Draw.pick( 3 ); other > 0; --other ) { span.parallel.push_back( Draw.pick( count + 2 ) - 1 ); }
        }
        double const resistivity[] { 0.075e-3, 0.1e-3, 0.05e-3 };
        span.resistivity = resistivity[ Draw.pick( 3 ) ];
        if( Draw.chance( 25 ) ) { span.gap = { 0.3, 0.6 }; }
        else if( Draw.chance( 8 ) ) { span.gap = { 0.6, 0.3 }; }
        else if( Draw.chance( 5 ) ) { span.gap = { 0.0, 1.0 }; }
        span.chain = chains ? Draw.pick( 4 ) - 1 : -1;
        result.spans.push_back( span );
    }
    for( auto sources = Draw.pick( 5 ); sources > 0; --sources ) {
        source_input input;
        auto const &name { kNames[ Draw.pick( 4 ) ] };
        input.parameters.name = name;
        input.parameters.voltage = 3000.0 + 100.0 * Draw.pick( 4 );
        input.parameters.internal = 0.1 + 0.1 * Draw.pick( 3 );
        input.section = ( name == "S" ) ? Draw.chance( 80 ) : Draw.chance( 10 );
        input.location = { xs[ Draw.pick( 7 ) ], 0.0, 0.0 };
        for( auto feeds = Draw.chance( 50 ) ? Draw.pick( 3 ) : 0; feeds > 0; --feeds ) {
            feed_input feed;
            feed.span = Draw.pick( count + 2 ) - 1;
            feed.end = Draw.pick( 2 );
            feed.state = Draw.pick( 3 );
            feed.outlet = Draw.pick( 4 ) - 1;
            input.feeds.push_back( feed );
        }
        for( auto outlets = Draw.chance( 50 ) ? Draw.pick( 3 ) : 0; outlets > 0; --outlets ) {
            breaker outlet;
            outlet.name = name + "." + std::to_string( input.outlets.size() + 1 );
            outlet.trip_current = 100.0 * Draw.pick( 3 );
            input.outlets.push_back( outlet );
        }
        for( auto partners = Draw.pick( 4 ); partners > 0; --partners ) {
            std::string const partner[] { "", "A.1", "B.2", "S.1", "nowhere" };
            input.partners.push_back( partner[ Draw.pick( 5 ) ] );
        }
        result.sources.push_back( input );
    }
    for( auto links = Draw.pick( 4 ); links > 0; --links ) {
        link_input link;
        link.name = "L" + std::to_string( links );
        link.a = Draw.pick( count + 2 ) - 1;
        link.b = Draw.pick( count + 2 ) - 1;
        link.a_end = Draw.pick( 2 );
        link.b_end = Draw.pick( 2 );
        link.state = Draw.pick( 3 );
        result.links.push_back( link );
    }
    for( auto kept = Draw.pick( 4 ); kept > 0; --kept ) {
        source old;
        old.name = kNames[ Draw.pick( 4 ) ];
        old.tripped = Draw.chance( 50 );
        old.locked = Draw.chance( 30 );
        old.timer = Draw.pick( 5 );
        old.trips = Draw.pick( 4 );
        old.conducting = Draw.chance( 70 );
        result.previous.push_back( old );
    }
    for( auto kept = Draw.pick( 4 ); kept > 0; --kept ) {
        breaker old;
        std::string const name[] { "A.1", "A.2", "B.1", "B.2", "S.1" };
        old.name = name[ Draw.pick( 5 ) ];
        old.tripped = Draw.chance( 50 );
        old.locked = Draw.chance( 30 );
        old.timer = Draw.pick( 5 );
        old.trips = Draw.pick( 4 );
        old.shorted = Draw.chance( 30 );
        result.previous_breakers.push_back( old );
    }
    return result;
}

std::string number( double const Value ) {
    char buffer[ 64 ];
    std::snprintf( buffer, sizeof buffer, "%.6e", Value );
    return buffer;
}

std::string describe( mapping const &Mapping ) {
    auto const &network { Mapping.network };
    std::string out { "nodes " + std::to_string( network.nodes() ) + "\n" };
    for( auto const &item : network.branches() ) {
        out += "branch " + std::to_string( item.a ) + " " + std::to_string( item.b ) + " " + number( item.resistance ) + " " + std::to_string( item.breaker ) + "\n";
    }
    for( auto const &item : network.sources() ) {
        out += "source " + item.name + " " + std::to_string( item.node ) + " " + number( item.voltage ) + " " + number( item.internal ) + " " + std::to_string( item.tripped ) +
            std::to_string( item.locked ) + std::to_string( item.conducting ) + std::to_string( item.earth ) + std::to_string( item.recuperation ) + " " + number( item.timer ) + " " + std::to_string( item.trips ) + "\n";
    }
    for( auto const &item : network.breakers() ) {
        out += "breaker " + item.name + " " + number( item.trip_current ) + " " + std::to_string( item.partner ) + " " + std::to_string( item.tripped ) + std::to_string( item.locked ) + std::to_string( item.shorted ) + " " +
            number( item.timer ) + " " + std::to_string( item.trips ) + "\n";
    }
    for( std::size_t node = 0; node < network.nodes(); ++node ) {
        out += "island " + std::to_string( network.island( static_cast<int>( node ) ) ) + std::to_string( network.island_powered( static_cast<int>( node ) ) ) + std::to_string( network.island_fed( static_cast<int>( node ) ) ) + std::to_string( network.island_earthed( static_cast<int>( node ) ) ) + "\n";
    }
    for( std::size_t span = 0; span < Mapping.branch.size(); ++span ) {
        out += "span " + std::to_string( Mapping.branch[ span ] ) + " " + std::to_string( Mapping.branch_after[ span ] ) + "\n";
    }
    for( auto const &name : Mapping.sources ) { out += "mapped " + name + "\n"; }
    return out;
}

std::uint64_t fnv( std::string const &Text, std::uint64_t Hash = 14695981039346656037ULL ) {
    for( auto const c : Text ) {
        Hash ^= static_cast<unsigned char>( c );
        Hash *= 1099511628211ULL;
    }
    return Hash;
}

} // namespace

TEST_CASE( "catenary power: build makes the same circuit as it did of generated networks" ) {
    draw drawing { std::mt19937 { 20261219u } };
    std::uint64_t hash { 14695981039346656037ULL };
    std::size_t powered { 0 };
    std::size_t breakers { 0 };
    for( int round = 0; round < 4000; ++round ) {
        auto const input { make_scenario( drawing ) };
        mapping now;
        build( input.spans, input.sources, now, input.previous, input.links, input.previous_breakers );
        mapping before;
        legacy::build( input.spans, input.sources, before, input.previous, input.links, input.previous_breakers );
        auto const text { describe( now ) };
        CHECK( text == describe( before ) );
        hash = fnv( text, hash );
        powered += static_cast<std::size_t>( std::ranges::count_if( now.branch, []( int const Branch ) { return Branch >= 0; } ) );
        breakers += now.network.breakers().size();
    }
    // the generator reaches what the function does: spans in the circuit, outlets with their breakers
    CHECK( powered > 3000 );
    CHECK( breakers > 1000 );
    CHECK( hash == 12103048418858598411ULL );
}
