#include "stdafx.h"
#include "doctest.h"

#include <cmath>
#include <cstdint>
#include <format>
#include <string>

#include "world/catenary_power.h"

// characterisation of circuit::solve_island and circuit::update_breakers (world/catenary_power.cpp), reached through
// circuit::solve(): the voltages of the nodes, the state of the rectifiers and of the breakers after each step, written down
// as text and kept as a hash. The steps go through the islands with no source switched on, the diodes of the rectifiers turning
// off and on again, the recuperation the network can't take, the breakers tripping by the current and with their partners,
// the tests of the line, the long break and the count of the trips set back to zero

namespace {

using catenary_power::breaker;
using catenary_power::circuit;
using catenary_power::source;

std::uint64_t fnv( std::string const &Text ) {
    std::uint64_t hash { 1469598103934665603ULL };
    for( unsigned char const letter : Text ) {
        hash ^= letter;
        hash *= 1099511628211ULL;
    }
    return hash;
}

// rounded to a thousandth, the zero without its sign
std::string number( double const Value ) {
    auto rounded { std::round( Value * 1000.0 ) / 1000.0 };
    if( rounded == 0.0 ) { rounded = 0.0; }
    return std::format( "{:.3f}", rounded );
}

void write_state( circuit const &Circuit, std::string &Trace ) {
    for( std::size_t node = 0; node < Circuit.nodes(); ++node ) {
        Trace += number( Circuit.voltage( static_cast<int>( node ) ) ) + " ";
    }
    for( auto const &item : Circuit.sources() ) {
        Trace += std::format( "[{} {} {} {} {} {}]", item.tripped, item.locked, item.conducting, item.trips, number( item.current ), number( item.output ) );
    }
    for( auto const &item : Circuit.breakers() ) {
        Trace += std::format( "<{} {} {} {} {} {}>", item.tripped, item.locked, item.shorted, item.trips, number( item.timer ), number( item.current ) );
    }
    Trace += "\n";
}

void step( circuit &Circuit, double const Dt, std::string &Trace ) {
    Circuit.solve( Dt );
    write_state( Circuit, Trace );
}

source feed( int const Node, double const Voltage, double const Internal, bool const Recuperation ) {
    source item;
    item.name = "S" + std::to_string( Node );
    item.node = Node;
    item.voltage = Voltage;
    item.internal = Internal;
    item.recuperation = Recuperation;
    return item;
}

breaker switch_of( double const Trip, double const Fast, int const Repetition, double const Slow, int const Partner ) {
    breaker item;
    item.trip_current = Trip;
    item.fast_timeout = Fast;
    item.repetition = Repetition;
    item.slow_timeout = Slow;
    item.partner = Partner;
    return item;
}

} // namespace

TEST_CASE( "catenary power: an island with no source switched on, or none at all, has no voltage" ) {
    circuit circuit;
    for( int node = 0; node < 5; ++node ) { circuit.add_node(); }
    circuit.add_branch( 0, 1, 0.1 );
    circuit.add_branch( 3, 4, 0.1 );
    circuit.add_source( feed( 0, 3300.0, 0.05, false ) );
    circuit.add_source( feed( 3, 3300.0, 0.05, false ) );
    circuit.add_load( 0, 200.0 );
    circuit.add_load( 1, 300.0 );
    std::string trace;
    step( circuit, 0.1, trace );
    CHECK( circuit.voltage( 1 ) > 3000.0 );
    CHECK( circuit.voltage( 2 ) == 0.0 );
    // the first source switched off for good: its island goes dead, the other one stays as it was
    circuit.sources()[ 0 ].tripped = true;
    circuit.sources()[ 0 ].fast_timeout = 1.0e9;
    step( circuit, 0.1, trace );
    CHECK( circuit.voltage( 0 ) == 0.0 );
    CHECK( circuit.voltage( 1 ) == 0.0 );
    CHECK( circuit.voltage( 4 ) > 3000.0 );
    CHECK( std::format( "{:016x}", fnv( trace ) ) == "11641ac9df311b5b" );
}

TEST_CASE( "catenary power: the diodes of the rectifiers and a source taking the recuperation" ) {
    circuit circuit;
    for( int node = 0; node < 4; ++node ) { circuit.add_node(); }
    circuit.add_branch( 0, 1, 0.1 );
    circuit.add_branch( 1, 2, 0.1 );
    circuit.add_branch( 2, 3, 0.1 );
    // a branch to itself: its load goes whole to its node
    circuit.add_branch( 1, 1, 0.5 );
    circuit.add_source( feed( 0, 3300.0, 0.05, false ) );
    circuit.add_source( feed( 3, 3600.0, 0.05, false ) );
    // switched off at the start, the recuperation it takes switches it on
    auto taking { feed( 2, 3000.0, 0.05, true ) };
    taking.conducting = false;
    circuit.add_source( taking );
    std::string trace;
    // a light load: the source taking the recuperation switches on and takes the current of the higher ones
    circuit.add_load( 3, 50.0 );
    step( circuit, 0.1, trace );
    CHECK( circuit.sources()[ 2 ].conducting );
    // a heavy load
    circuit.add_load( 2, 8000.0, 0.3 );
    step( circuit, 0.1, trace );
    // the vehicles give the energy back, the source taking the recuperation keeps the voltage under the limit
    circuit.clear_loads();
    circuit.add_load( 0, -500.0, 0.25 );
    circuit.add_load( 1, 120.0, 0.0 );
    step( circuit, 0.1, trace );
    step( circuit, 0.1, trace );
    CHECK( std::format( "{:016x}", fnv( trace ) ) == "265131789a333b10" );
}

TEST_CASE( "catenary power: the recuperation the network can't take is cut down to the limit" ) {
    circuit circuit;
    circuit.add_node();
    circuit.add_node();
    circuit.add_branch( 0, 1, 0.2 );
    circuit.add_source( feed( 0, 3300.0, 0.2, false ) );
    circuit.add_load( 0, -2000.0, 0.5 );
    std::string trace;
    step( circuit, 0.1, trace );
    CHECK_FALSE( circuit.sources()[ 0 ].conducting );
    CHECK( circuit.voltage( 1 ) <= catenary_power::current_settings().regen_limit + 1.0 );
    step( circuit, 0.1, trace );
    // a load again: the voltage under the source, its diode lets it on
    circuit.clear_loads();
    circuit.add_load( 0, 500.0 );
    step( circuit, 0.1, trace );
    CHECK( circuit.sources()[ 0 ].conducting );
    CHECK( std::format( "{:016x}", fnv( trace ) ) == "8ad70305a34256cf" );
}

TEST_CASE( "catenary power: a source above the limit with recuperation too small to change the voltage" ) {
    circuit circuit;
    circuit.add_node();
    circuit.add_node();
    circuit.add_branch( 0, 1, 0.2 );
    circuit.add_source( feed( 0, 4000.0, 0.2, true ) );
    circuit.add_load( 0, -1.0e-30 );
    std::string trace;
    step( circuit, 0.1, trace );
    CHECK( circuit.voltage( 1 ) == doctest::Approx( 4000.0 ) );
    CHECK( std::format( "{:016x}", fnv( trace ) ) == "63cbce16a947a6bb" );
}

TEST_CASE( "catenary power: the breakers of the feeders, their partners and the tests of the line" ) {
    circuit circuit;
    for( int node = 0; node < 4; ++node ) { circuit.add_node(); }
    // two feeders of one network (partners), a third one of its own with no partner there is
    circuit.add_breaker( switch_of( 1500.0, 1.0, 1, 3.0, 1 ) );
    circuit.add_breaker( switch_of( 0.0, 2.0, 3, 60.0, 0 ) );
    circuit.add_breaker( switch_of( 100.0, 1.0, 0, 2.0, 9 ) );
    circuit.add_branch( 0, 1, 0.1, 0 );
    // a branch of the second feeder to a node there isn't: no island behind it
    circuit.add_branch( 2, 99, 1.0e6, 1 );
    circuit.add_branch( 0, 2, 0.1, 1 );
    circuit.add_branch( 1, 2, 0.2 );
    // a breaker there isn't
    circuit.add_branch( 0, 0, 1.0, 5 );
    circuit.add_branch( 0, 3, 0.1, 2 );
    circuit.add_source( feed( 0, 3300.0, 0.05, false ) );
    // the network earthed: the tests of the line find it shorted. Switched off itself, so it carries no current
    auto earth { feed( 1, 0.0, 0.01, false ) };
    earth.earth = true;
    earth.tripped = true;
    earth.fast_timeout = 1.0e9;
    earth.slow_timeout = 1.0e9;
    circuit.add_source( earth );
    std::string trace;
    circuit.add_load( 3, 4000.0 );
    circuit.add_load( 5, 50.0 );
    step( circuit, 1.0, trace );
    CHECK( circuit.breakers()[ 0 ].tripped );
    CHECK( circuit.breakers()[ 1 ].tripped );
    CHECK_FALSE( circuit.breakers()[ 2 ].tripped );
    circuit.add_load( 5, 250.0 );
    for( int index = 0; index < 4; ++index ) { step( circuit, 1.0, trace ); }
    CHECK( circuit.breakers()[ 0 ].locked );
    CHECK( circuit.breakers()[ 2 ].trips == 1 );
    // the earth taken off: the breakers switch on again, the long break over
    circuit.sources()[ 1 ].earth = false;
    circuit.clear_loads();
    circuit.add_load( 3, 100.0 );
    for( int index = 0; index < 64; ++index ) { step( circuit, 1.0, trace ); }
    CHECK_FALSE( circuit.breakers()[ 0 ].tripped );
    CHECK( circuit.breakers()[ 1 ].trips == 0 );
    CHECK_FALSE( circuit.breakers()[ 2 ].tripped );
    CHECK_FALSE( circuit.breakers()[ 2 ].locked );
    // the partner already off when the first one trips
    circuit.breakers()[ 1 ].tripped = true;
    circuit.invalidate();
    circuit.add_load( 3, 4000.0 );
    for( int index = 0; index < 4; ++index ) { step( circuit, 1.0, trace ); }
    CHECK( std::format( "{:016x}", fnv( trace ) ) == "6e1c228779c4f8ac" );
}
