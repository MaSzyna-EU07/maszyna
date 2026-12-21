#include "stdafx.h"
#include "doctest.h"

#include <cmath>
#include <cstdint>
#include <format>
#include <random>
#include <vector>

#include "world/catenary_power.h"

// characterisation of circuit::factor_island (world/catenary_power.cpp), reached through circuit::solve(): the voltages of the nodes
// are compared with a dense Gauss elimination of the same conductance matrix, written here and independent of the profile and
// the numbering the circuit uses. The matrix is read from the state of the circuit after the solve (the sources which conduct, the
// loads), so the diodes of the rectifiers may settle as they like

namespace {

using catenary_power::branch;
using catenary_power::circuit;
using catenary_power::source;

struct plan {
    int nodes { 0 };
    std::vector<branch> branches;
    std::vector<source> sources;
    std::vector<std::pair<int, double>> loads;          // branch, current (placed at the middle of the branch)
};

branch link_of( int const A, int const B, double const Resistance ) {
    branch item;
    item.a = A;
    item.b = B;
    item.resistance = Resistance;
    return item;
}

source feed_of( int const Node, double const Voltage, double const Internal, bool const Recuperation = true ) {
    source item;
    item.name = std::format( "S{}", Node );
    item.node = Node;
    item.voltage = Voltage;
    item.internal = Internal;
    item.recuperation = Recuperation;
    return item;
}

void build( circuit &Circuit, plan const &Plan ) {
    for( int node = 0; node < Plan.nodes; ++node ) { Circuit.add_node(); }
    for( auto const &item : Plan.branches ) { Circuit.add_branch( item.a, item.b, item.resistance ); }
    for( auto const &item : Plan.sources ) { Circuit.add_source( item ); }
    for( auto const &[ index, current ] : Plan.loads ) { Circuit.add_load( index, current ); }
}

// the voltages of the nodes from G * v = I, as the circuit has it after its solve
std::vector<double> reference( circuit const &Circuit ) {
    auto const count { Circuit.nodes() };
    auto const leakage { catenary_power::current_settings().leakage };
    std::vector<std::vector<double>> matrix( count, std::vector<double>( count + 1, 0.0 ) );
    for( std::size_t node = 0; node < count; ++node ) { matrix[ node ][ node ] = leakage; }
    for( auto const &item : Circuit.branches() ) {
        auto const a { static_cast<std::size_t>( item.a ) };
        auto const b { static_cast<std::size_t>( item.b ) };
        if( a != b ) {
            auto const conductance { 1.0 / item.resistance };
            matrix[ a ][ a ] += conductance;
            matrix[ b ][ b ] += conductance;
            matrix[ a ][ b ] -= conductance;
            matrix[ b ][ a ] -= conductance;
            matrix[ a ][ count ] -= item.load - item.load_b;
            matrix[ b ][ count ] -= item.load_b;
        }
        else {
            matrix[ a ][ count ] -= item.load;
        }
    }
    for( auto const &item : Circuit.sources() ) {
        if( item.tripped || false == item.conducting ) { continue; }
        auto const node { static_cast<std::size_t>( item.node ) };
        matrix[ node ][ node ] += 1.0 / item.internal;
        matrix[ node ][ count ] += item.voltage / item.internal;
    }
    for( std::size_t column = 0; column < count; ++column ) {
        auto pivot { column };
        for( auto row = column + 1; row < count; ++row ) {
            if( std::abs( matrix[ row ][ column ] ) > std::abs( matrix[ pivot ][ column ] ) ) { pivot = row; }
        }
        std::swap( matrix[ column ], matrix[ pivot ] );
        for( auto row = column + 1; row < count; ++row ) {
            auto const factor { matrix[ row ][ column ] / matrix[ column ][ column ] };
            for( auto k = column; k <= count; ++k ) { matrix[ row ][ k ] -= factor * matrix[ column ][ k ]; }
        }
    }
    std::vector<double> result( count, 0.0 );
    for( auto row = count; row-- > 0; ) {
        auto sum { matrix[ row ][ count ] };
        for( auto k = row + 1; k < count; ++k ) { sum -= matrix[ row ][ k ] * result[ k ]; }
        result[ row ] = sum / matrix[ row ][ row ];
    }
    return result;
}

void check_against_reference( circuit const &Circuit ) {
    auto const expected { reference( Circuit ) };
    for( std::size_t node = 0; node < expected.size(); ++node ) {
        auto const value { Circuit.voltage( static_cast<int>( node ) ) };
        CHECK( value == doctest::Approx( expected[ node ] ).epsilon( 1.0e-7 ).scale( 1.0 ) );
    }
}

void solve_and_check( plan const &Plan ) {
    circuit circuit;
    build( circuit, Plan );
    circuit.solve( 0.1 );
    check_against_reference( circuit );
}

} // namespace

TEST_CASE( "catenary power: factoring a chain fed at one end with a load at the other" ) {
    plan chain;
    chain.nodes = 6;
    for( int node = 0; node < 5; ++node ) { chain.branches.push_back( link_of( node, node + 1, 0.05 + 0.01 * node ) ); }
    chain.sources.push_back( feed_of( 0, 3300.0, 0.2 ) );
    chain.loads.emplace_back( 4, 400.0 );
    solve_and_check( chain );
    // fed in the middle, nodes numbered the other way round
    plan middle;
    middle.nodes = 6;
    for( int node = 0; node < 5; ++node ) { middle.branches.push_back( link_of( 5 - node, 4 - node, 0.04 ) ); }
    middle.sources.push_back( feed_of( 2, 3000.0, 0.15 ) );
    middle.loads.emplace_back( 0, 250.0 );
    middle.loads.emplace_back( 4, 150.0 );
    solve_and_check( middle );
}

TEST_CASE( "catenary power: factoring a mesh of loops, parallel branches and a branch to itself" ) {
    plan mesh;
    mesh.nodes = 9;
    // a grid of 3 x 3 nodes with the branches of different resistances
    for( int row = 0; row < 3; ++row ) {
        for( int column = 0; column < 3; ++column ) {
            auto const node { row * 3 + column };
            if( column < 2 ) { mesh.branches.push_back( link_of( node, node + 1, 0.02 + 0.003 * node ) ); }
            if( row < 2 ) { mesh.branches.push_back( link_of( node, node + 3, 0.03 + 0.002 * node ) ); }
        }
    }
    // the second branch between the same two nodes (met again from the other end), a branch of a node to itself
    mesh.branches.push_back( link_of( 4, 5, 0.07 ) );
    mesh.branches.push_back( link_of( 7, 7, 0.01 ) );
    mesh.branches.push_back( link_of( 8, 0, 0.5 ) );
    mesh.sources.push_back( feed_of( 0, 3300.0, 0.2 ) );
    mesh.sources.push_back( feed_of( 8, 3400.0, 0.3 ) );
    mesh.loads.emplace_back( 3, 300.0 );
    mesh.loads.emplace_back( 7, 120.0 );
    mesh.loads.emplace_back( static_cast<int>( mesh.branches.size() ) - 2, 50.0 );
    solve_and_check( mesh );
}

TEST_CASE( "catenary power: factoring a star and a tree of nodes of different degrees" ) {
    plan tree;
    tree.nodes = 10;
    // node 0 has a branch to each of 1, 2, 3; 3 has 4 and 5; 5 has 6..9
    for( int node = 1; node <= 3; ++node ) { tree.branches.push_back( link_of( 0, node, 0.05 * node ) ); }
    tree.branches.push_back( link_of( 3, 4, 0.04 ) );
    tree.branches.push_back( link_of( 3, 5, 0.06 ) );
    for( int node = 6; node <= 9; ++node ) { tree.branches.push_back( link_of( 5, node, 0.01 * node ) ); }
    tree.sources.push_back( feed_of( 4, 3300.0, 0.25 ) );
    tree.loads.emplace_back( 0, 100.0 );
    tree.loads.emplace_back( 5, 80.0 );
    tree.loads.emplace_back( 8, 60.0 );
    solve_and_check( tree );
}

TEST_CASE( "catenary power: factoring skips the sources which are tripped or do not conduct" ) {
    plan sources;
    sources.nodes = 4;
    sources.branches = { link_of( 0, 1, 0.05 ), link_of( 1, 2, 0.05 ), link_of( 2, 3, 0.05 ) };
    auto tripped { feed_of( 0, 3300.0, 0.2 ) };
    tripped.tripped = true;
    auto silent { feed_of( 1, 3300.0, 0.2, false ) };
    silent.conducting = false;
    sources.sources = { tripped, silent, feed_of( 3, 3200.0, 0.3 ) };
    sources.loads.emplace_back( 1, 200.0 );
    circuit circuit;
    build( circuit, sources );
    circuit.solve( 0.1 );
    check_against_reference( circuit );
    // the rectifier that did not conduct starts to, as the network is lower than its voltage
    CHECK( circuit.sources()[ 1 ].conducting );
    // one more step with the changed state of the sources: the factors are made again
    circuit.solve( 0.1 );
    check_against_reference( circuit );
}

TEST_CASE( "catenary power: the factors are kept for the next step and the loads change the voltages only" ) {
    plan chain;
    chain.nodes = 5;
    for( int node = 0; node < 4; ++node ) { chain.branches.push_back( link_of( node, node + 1, 0.05 ) ); }
    chain.sources.push_back( feed_of( 0, 3300.0, 0.2 ) );
    circuit circuit;
    build( circuit, chain );
    circuit.solve( 0.1 );
    check_against_reference( circuit );
    for( auto const current : { 100.0, 600.0, 0.0 } ) {
        circuit.clear_loads();
        circuit.add_load( 3, current, 0.25 );
        circuit.solve( 0.1 );
        check_against_reference( circuit );
    }
    // a changed layout (a node without any branch of its own, an island of one node with a source) is factored from scratch
    circuit.add_node();
    circuit.add_source( feed_of( 5, 3100.0, 0.1 ) );
    circuit.invalidate();
    circuit.solve( 0.1 );
    check_against_reference( circuit );
    CHECK( circuit.voltage( 5 ) == doctest::Approx( 3100.0 ).epsilon( 1.0e-6 ) );
}

TEST_CASE( "catenary power: factoring a random network of fixed seed" ) {
    std::mt19937 generator { 20261219u }; // NOSONAR(cpp:S2245) seeded on purpose, the test draws the same inputs every run; nothing secret is drawn
    auto const pick = [ & ]( int const Bound ) { return static_cast<int>( generator() % static_cast<unsigned>( Bound ) ); };
    for( int round = 0; round < 8; ++round ) {
        plan random;
        random.nodes = 6 + pick( 20 );
        // a spanning tree, then a few more branches
        for( int node = 1; node < random.nodes; ++node ) { random.branches.push_back( link_of( pick( node ), node, 0.01 + 0.01 * pick( 20 ) ) ); }
        for( int extra = pick( 8 ); extra > 0; --extra ) { random.branches.push_back( link_of( pick( random.nodes ), pick( random.nodes ), 0.01 + 0.01 * pick( 20 ) ) ); }
        random.sources.push_back( feed_of( pick( random.nodes ), 3000.0 + 10.0 * pick( 50 ), 0.1 + 0.05 * pick( 6 ) ) );
        if( round % 2 == 1 ) { random.sources.push_back( feed_of( pick( random.nodes ), 3000.0 + 10.0 * pick( 50 ), 0.1 + 0.05 * pick( 6 ) ) ); }
        for( int load = pick( 6 ); load > 0; --load ) { random.loads.emplace_back( pick( static_cast<int>( random.branches.size() ) ), 20.0 * pick( 15 ) ); }
        solve_and_check( random );
    }
}
