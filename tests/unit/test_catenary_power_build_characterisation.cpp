#include "stdafx.h"
#include "doctest.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <format>
#include <random>
#include <string>
#include <vector>

#include "world/catenary_power.h"

// characterisation of catenary_power::build (world/catenary_power.cpp): the circuit made of the spans, the sources and the
// disconnectors of generated networks, read into a text (the nodes, the branches with their resistances and breakers, the sources,
// the breakers, the islands, the map of the spans). The networks are drawn with a generator of a fixed seed: spans of the same
// name of the source and of a section, of chains, gaps of the insulators, ends close to each other and far, links and feeds of
// every state and some which point nowhere, the states of the sources and the breakers kept from an earlier circuit. The text of all
// of them is kept as a hash, taken before the function was split into parts, from a copy of it kept in the test for the comparison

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
    std::mt19937 generator; // NOSONAR(cpp:S2245) seeded on purpose, the test draws the same inputs every run; nothing secret is drawn
    int pick( int const Bound ) { return static_cast<int>( generator() % static_cast<unsigned>( Bound ) ); }
    bool chance( int const Percent ) { return pick( 100 ) < Percent; }
};

std::array<std::string, 5> const kNames { "A", "B", "C", "S", "Z" };

constexpr std::array kXs { 0.0, 1.0, 2.0, 3.0, 50.0, 100.0, 101.5 };

// a span drawn for a network of Count spans
span_input make_span( draw &Draw, int const Count, bool const Chains ) {
    span_input span;
    span.power = kNames[ Draw.pick( 5 ) ];
    for( auto &end : span.ends ) { end = { kXs[ Draw.pick( 7 ) ], static_cast<double>( Draw.pick( 3 ) ), static_cast<double>( Draw.pick( 2 ) ) * 4.0 }; }
    for( int end = 0; end < 2; ++end ) {
        span.next[ end ] = Draw.chance( 70 ) ? Draw.pick( Count + 1 ) : -1;
        span.nextend[ end ] = Draw.pick( 2 );
    }
    if( Draw.chance( 35 ) ) {
        for( auto other = Draw.pick( 3 ); other > 0; --other ) { span.parallel.push_back( Draw.pick( Count + 2 ) - 1 ); }
    }
    std::array const resistivity { 0.075e-3, 0.1e-3, 0.05e-3 };
    span.resistivity = resistivity[ Draw.pick( 3 ) ];
    if( Draw.chance( 25 ) ) { span.gap = { 0.3, 0.6 }; }
    else if( Draw.chance( 8 ) ) { span.gap = { 0.6, 0.3 }; }
    else if( Draw.chance( 5 ) ) { span.gap = { 0.0, 1.0 }; }
    span.chain = Chains ? Draw.pick( 4 ) - 1 : -1;
    return span;
}

// a source drawn for a network of Count spans
source_input make_source( draw &Draw, int const Count ) {
    source_input input;
    auto const &name { kNames[ Draw.pick( 4 ) ] };
    input.parameters.name = name;
    input.parameters.voltage = 3000.0 + 100.0 * Draw.pick( 4 );
    input.parameters.internal = 0.1 + 0.1 * Draw.pick( 3 );
    input.section = ( name == "S" ) ? Draw.chance( 80 ) : Draw.chance( 10 );
    input.location = { kXs[ Draw.pick( 7 ) ], 0.0, 0.0 };
    for( auto feeds = Draw.chance( 50 ) ? Draw.pick( 3 ) : 0; feeds > 0; --feeds ) {
        feed_input feed;
        feed.span = Draw.pick( Count + 2 ) - 1;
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
        std::array<std::string, 5> const partner { "", "A.1", "B.2", "S.1", "nowhere" };
        input.partners.push_back( partner[ Draw.pick( 5 ) ] );
    }
    return input;
}

// a link drawn for a network of Count spans, Number counting down
link_input make_link( draw &Draw, int const Count, int const Number ) {
    link_input link;
    link.name = "L" + std::to_string( Number );
    link.a = Draw.pick( Count + 2 ) - 1;
    link.b = Draw.pick( Count + 2 ) - 1;
    link.a_end = Draw.pick( 2 );
    link.b_end = Draw.pick( 2 );
    link.state = Draw.pick( 3 );
    return link;
}

// the state of a source kept from the earlier circuit
source make_kept_source( draw &Draw ) {
    source old;
    old.name = kNames[ Draw.pick( 4 ) ];
    old.tripped = Draw.chance( 50 );
    old.locked = Draw.chance( 30 );
    old.timer = Draw.pick( 5 );
    old.trips = Draw.pick( 4 );
    old.conducting = Draw.chance( 70 );
    return old;
}

// the state of a breaker kept from the earlier circuit
breaker make_kept_breaker( draw &Draw ) {
    breaker old;
    std::array<std::string, 5> const name { "A.1", "A.2", "B.1", "B.2", "S.1" };
    old.name = name[ Draw.pick( 5 ) ];
    old.tripped = Draw.chance( 50 );
    old.locked = Draw.chance( 30 );
    old.timer = Draw.pick( 5 );
    old.trips = Draw.pick( 4 );
    old.shorted = Draw.chance( 30 );
    return old;
}

scenario make_scenario( draw &Draw ) {
    scenario result;
    auto const count { Draw.pick( 13 ) };
    auto const chains { Draw.chance( 50 ) };
    for( int index = 0; index < count; ++index ) { result.spans.push_back( make_span( Draw, count, chains ) ); }
    for( auto sources = Draw.pick( 5 ); sources > 0; --sources ) { result.sources.push_back( make_source( Draw, count ) ); }
    for( auto links = Draw.pick( 4 ); links > 0; --links ) { result.links.push_back( make_link( Draw, count, links ) ); }
    for( auto kept = Draw.pick( 4 ); kept > 0; --kept ) { result.previous.push_back( make_kept_source( Draw ) ); }
    for( auto kept = Draw.pick( 4 ); kept > 0; --kept ) { result.previous_breakers.push_back( make_kept_breaker( Draw ) ); }
    return result;
}

std::string number( double const Value ) {
    return std::format( "{:.6e}", Value );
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
    draw drawing { std::mt19937 { 20261219u } }; // NOSONAR(cpp:S2245) seeded on purpose, the test draws the same inputs every run; nothing secret is drawn
    std::uint64_t hash { 14695981039346656037ULL };
    std::size_t powered { 0 };
    std::size_t breakers { 0 };
    for( int round = 0; round < 4000; ++round ) {
        auto const input { make_scenario( drawing ) };
        mapping now;
        build( input.spans, input.sources, now, input.previous, input.links, input.previous_breakers );
        auto const text { describe( now ) };
        
        hash = fnv( text, hash );
        powered += static_cast<std::size_t>( std::ranges::count_if( now.branch, []( int const Branch ) { return Branch >= 0; } ) );
        breakers += now.network.breakers().size();
    }
    // the generator reaches what the function does: spans in the circuit, outlets with their breakers
    CHECK( powered > 3000 );
    CHECK( breakers > 1000 );
    CHECK( hash == 12103048418858598411ULL );
}
