/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// Overhead line: the direct current circuit of the new catenary. Described in world/catenary_power.h

#include "world/catenary_power.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <locale>
#include <map>
#include <mutex>
#include <numeric>
#include <sstream>
#include <tuple>

namespace catenary_power {

namespace {

struct settings_store {
    settings values;
    bool loaded { false };
    std::mutex mutex;
};
settings_store &
Store() {
    static settings_store instance;
    return instance;
}

// smallest resistance of a branch: jumpers "without a resistance" must not give an infinite conductance (the matrix gets ill-conditioned)
double const kMinResistance { 1.0e-4 };
// a closed disconnector (contacts, connecting ropes) and the short of an earthing one
double const kSwitchResistance { 5.0e-4 };

} // namespace

void load_settings( std::string const &Path ) {
    std::scoped_lock lock { Store().mutex };
    Store().loaded = true;
    Store().values = settings();
    std::ifstream file { Path.empty() ? std::string( "data/traction_power.txt" ) : Path };
    if( false == file.is_open() ) { return; }
    std::map<std::string, double *, std::less<>> numbers {
        { "rail", &Store().values.rail }, { "feeder", &Store().values.feeder }, { "cabin", &Store().values.cabin }, { "leakage", &Store().values.leakage },
        { "regen_limit", &Store().values.regen_limit },
        { "copper_contact", &Store().values.copper_contact }, { "copper_rope", &Store().values.copper_rope },
        { "aluminium", &Store().values.aluminium }, { "bronze", &Store().values.bronze } };
    std::string text;
    while( std::getline( file, text ) ) {
        if( auto const comment { text.find( "//" ) }; comment != std::string::npos ) { text.erase( comment ); }
        std::istringstream line { text };
        line.imbue( std::locale::classic() );
        std::string key;
        if( false == static_cast<bool>( line >> key ) ) { continue; }
        if( auto const found { numbers.find( key ) }; found != numbers.end() ) {
            double value;
            if( line >> value ) { *found->second = value; }
        }
    }
}

settings const &current_settings() {
    if( false == Store().loaded ) { load_settings(); }
    return Store().values;
}

int circuit::add_node() {
    m_voltage.push_back( 0.0 );
    m_islandsvalid = false;
    return static_cast<int>( m_voltage.size() ) - 1;
}

int circuit::add_branch( int const A, int const B, double const Resistance, int const Breaker ) {
    branch item;
    item.a = A;
    item.b = B;
    item.resistance = std::max( kMinResistance, Resistance );
    item.breaker = Breaker;
    m_branches.push_back( item );
    m_islandsvalid = false;
    return static_cast<int>( m_branches.size() ) - 1;
}

int circuit::add_source( source const &Source ) {
    m_sources.push_back( Source );
    m_sources.back().internal = std::max( kMinResistance, Source.internal );
    m_islandsvalid = false;
    return static_cast<int>( m_sources.size() ) - 1;
}

int circuit::add_breaker( breaker const &Breaker ) {
    m_breakers.push_back( Breaker );
    m_islandsvalid = false;
    return static_cast<int>( m_breakers.size() ) - 1;
}

void circuit::invalidate() { m_islandsvalid = false; }

bool circuit::open( std::size_t const Branch ) const {
    auto const which { m_branches[ Branch ].breaker };
    return which >= 0 && which < static_cast<int>( m_breakers.size() ) && m_breakers[ which ].tripped;
}

void circuit::clear() {
    m_branches.clear();
    m_sources.clear();
    m_breakers.clear();
    m_voltage.clear();
    m_islandsvalid = false;
}

void circuit::add_load( int const Branch, double const Current, double const Position ) {
    if( Branch < 0 || Branch >= static_cast<int>( m_branches.size() ) ) { return; }
    m_branches[ Branch ].load += Current;
    m_branches[ Branch ].load_b += Current * std::clamp( Position, 0.0, 1.0 );
}

void circuit::clear_loads() {
    for( auto &item : m_branches ) { item.load = 0.0; item.load_b = 0.0; }
}

double circuit::voltage( int const Node ) const {
    return ( Node >= 0 && Node < static_cast<int>( m_voltage.size() ) ) ? m_voltage[ Node ] : 0.0;
}

double circuit::branch_voltage_at( int const Branch, double Position, double const Current ) const {
    if( Branch < 0 || Branch >= static_cast<int>( m_branches.size() ) ) { return 0.0; }
    auto const &item { m_branches[ Branch ] };
    Position = std::clamp( Position, 0.0, 1.0 );
    // consumption at the point f: it comes from the end a through f of the resistance and from b through 1 - f; a drop of I·R·f·(1 - f) below the straight line between the ends
    return std::max( 0.0, voltage( item.a ) * ( 1.0 - Position ) + voltage( item.b ) * Position - Current * item.resistance * Position * ( 1.0 - Position ) );
}

double circuit::branch_current( int const Branch ) const {
    if( Branch < 0 || Branch >= static_cast<int>( m_branches.size() ) ) { return 0.0; }
    if( open( static_cast<std::size_t>( Branch ) ) ) { return 0.0; }
    auto const &item { m_branches[ Branch ] };
    return ( voltage( item.a ) - voltage( item.b ) ) / item.resistance;
}

int circuit::island( int const Node ) const {
    return ( m_islandsvalid && Node >= 0 && Node < static_cast<int>( m_island.size() ) ) ? m_island[ Node ] : -1;
}

void circuit::prepare() {
    if( false == m_islandsvalid ) { build_islands(); }
}

bool circuit::island_powered( int const Node ) const {
    auto const which { island( Node ) };
    return ( which >= 0 && which < static_cast<int>( m_islandsources.size() ) ) && false == m_islandsources[ which ].empty();
}

bool circuit::island_fed( int const Node ) const {
    auto const which { island( Node ) };
    if( which < 0 || which >= static_cast<int>( m_islandsources.size() ) ) { return false; }
    return std::ranges::any_of( m_islandsources[ which ], [ this ]( int const Source ) { return false == m_sources[ Source ].earth; } );
}

std::string circuit::island_feed( int const Node ) const {
    auto const which { island( Node ) };
    if( which < 0 || which >= static_cast<int>( m_islandsources.size() ) ) { return {}; }
    std::string feed;
    for( auto const index : m_islandsources[ which ] ) {
        auto const &item { m_sources[ index ] };
        if( item.earth ) { continue; }
        if( feed.empty() || item.name < feed ) { feed = item.name; }
    }
    return feed;
}

bool circuit::island_earthed( int const Node ) const {
    auto const which { island( Node ) };
    if( which < 0 || which >= static_cast<int>( m_islandsources.size() ) ) { return false; }
    return std::ranges::any_of( m_islandsources[ which ], [ this ]( int const Source ) { return m_sources[ Source ].earth; } );
}

void circuit::build_islands() {
    auto const count { m_voltage.size() };
    std::vector<int> parent( count );
    std::iota( parent.begin(), parent.end(), 0 );
    auto const root = [ & ]( int Node ) {
        while( parent[ Node ] != Node ) {
            parent[ Node ] = parent[ parent[ Node ] ];
            Node = parent[ Node ];
        }
        return Node;
    };
    m_nodebranches.assign( count, {} );
    for( std::size_t index = 0; index < m_branches.size(); ++index ) {
        auto const &item { m_branches[ index ] };
        if( item.a < 0 || item.b < 0 || item.a >= static_cast<int>( count ) || item.b >= static_cast<int>( count ) ) { continue; }
        // an open breaker of an outlet: the branch isn't there (the line behind it is an island of its own)
        if( open( index ) ) { continue; }
        m_nodebranches[ item.a ].push_back( static_cast<int>( index ) );
        if( item.b != item.a ) { m_nodebranches[ item.b ].push_back( static_cast<int>( index ) ); }
        parent[ root( item.a ) ] = root( item.b );
    }
    m_island.assign( count, -1 );
    m_islandnodes.clear();
    m_islandsources.clear();
    std::map<int, int> numbers;
    for( std::size_t node = 0; node < count; ++node ) {
        auto const top { root( static_cast<int>( node ) ) };
        auto found { numbers.find( top ) };
        if( found == numbers.end() ) {
            found = numbers.emplace( top, static_cast<int>( m_islandnodes.size() ) ).first;
            m_islandnodes.emplace_back();
            m_islandsources.emplace_back();
        }
        m_island[ node ] = found->second;
        m_islandnodes[ found->second ].push_back( static_cast<int>( node ) );
    }
    m_local.assign( count, 0 );
    for( auto const &members : m_islandnodes ) {
        for( std::size_t index = 0; index < members.size(); ++index ) { m_local[ members[ index ] ] = index; }
    }
    m_cache.assign( m_islandnodes.size(), island_cache() );
    m_regenscale.assign( m_islandnodes.size(), 1.0 );
    for( std::size_t index = 0; index < m_sources.size(); ++index ) {
        auto const node { m_sources[ index ].node };
        if( node < 0 || node >= static_cast<int>( count ) ) { continue; }
        m_islandsources[ m_island[ node ] ].push_back( static_cast<int>( index ) );
    }
    m_islandsvalid = true;
}

namespace {

using adjacency_list = std::vector<std::vector<std::pair<std::size_t, double>>>;

// neighbours of each node of the island (local numbers) with the conductances of the branches; a branch seen from both ends counts once, a branch from a node to itself doesn't count
adjacency_list island_adjacency( std::vector<int> const &Nodes, std::vector<std::vector<int>> const &NodeBranches, std::vector<branch> const &Branches ) {
    auto const count { Nodes.size() };
    std::map<int, std::size_t> local;
    for( std::size_t index = 0; index < count; ++index ) { local.emplace( Nodes[ index ], index ); }
    adjacency_list adjacency( count );
    std::vector<char> seen( Branches.size(), 0 );
    for( auto const node : Nodes ) {
        for( auto const index : NodeBranches[ node ] ) {
            if( seen[ index ] ) { continue; }
            seen[ index ] = 1;
            auto const &item { Branches[ index ] };
            auto const a { local[ item.a ] };
            auto const b { local[ item.b ] };
            if( a == b ) { continue; }
            adjacency[ a ].push_back( { b, 1.0 / item.resistance } );
            adjacency[ b ].push_back( { a, 1.0 / item.resistance } );
        }
    }
    return adjacency;
}

// the node of the smallest degree not placed yet (the first of them); Adjacency.size(): there are no more
std::size_t unplaced_of_lowest_degree( adjacency_list const &Adjacency, std::vector<char> const &Placed ) {
    auto const count { Adjacency.size() };
    std::size_t start { count };
    for( std::size_t index = 0; index < count; ++index ) {
        if( Placed[ index ] ) { continue; }
        if( start == count || Adjacency[ index ].size() < Adjacency[ start ].size() ) { start = index; }
    }
    return start;
}

// neighbours of a node not placed yet go to the end of the order, by growing degree
void place_neighbours( adjacency_list const &Adjacency, std::size_t const Node, std::vector<char> &Placed, std::vector<std::size_t> &Order ) {
    std::vector<std::size_t> next;
    for( auto const &[ neighbour, conductance ] : Adjacency[ Node ] ) {
        if( false == Placed[ neighbour ] ) {
            Placed[ neighbour ] = 1;
            next.push_back( neighbour );
        }
    }
    std::ranges::sort( next, [ & ]( std::size_t const A, std::size_t const B ) { return Adjacency[ A ].size() < Adjacency[ B ].size(); } );
    Order.insert( Order.end(), next.begin(), next.end() );
}

// numbering: a breadth-first search from the node of the smallest degree, neighbours by growing degree, reversed at the end
std::vector<std::size_t> reverse_cuthill_mckee( adjacency_list const &Adjacency ) {
    auto const count { Adjacency.size() };
    std::vector<std::size_t> order;
    order.reserve( count );
    std::vector<char> placed( count, 0 );
    while( order.size() < count ) {
        auto const start { unplaced_of_lowest_degree( Adjacency, placed ) };
        placed[ start ] = 1;
        auto head { order.size() };
        order.push_back( start );
        while( head < order.size() ) { place_neighbours( Adjacency, order[ head++ ], placed, order ); }
    }
    std::ranges::reverse(order );
    return order;
}

// numbering of the factorization and its envelope: the first nonzero column of each row, the starts of the rows, the branches below the diagonal
template <typename Cache_>
void make_profile( Cache_ &Cache, std::vector<int> const &Nodes, adjacency_list const &Adjacency, std::vector<std::size_t> const &Order ) {
    auto const count { Nodes.size() };
    Cache.node.resize( count );
    Cache.position.resize( count );
    for( std::size_t index = 0; index < count; ++index ) {
        Cache.node[ index ] = Nodes[ Order[ index ] ];
        Cache.position[ Order[ index ] ] = index;
    }
    Cache.first.resize( count );
    for( std::size_t row = 0; row < count; ++row ) { Cache.first[ row ] = row; }
    Cache.links.clear();
    for( std::size_t a = 0; a < count; ++a ) {
        for( auto const &[ neighbour, conductance ] : Adjacency[ a ] ) {
            auto const pa { Cache.position[ a ] };
            auto const pb { Cache.position[ neighbour ] };
            if( pa > pb ) {
                Cache.first[ pa ] = std::min( Cache.first[ pa ], pb );
                Cache.links.emplace_back( pa, pb, conductance );
            }
        }
    }
    Cache.start.resize( count + 1 );
    Cache.start[ 0 ] = 0;
    for( std::size_t row = 0; row < count; ++row ) { Cache.start[ row + 1 ] = Cache.start[ row ] + ( row - Cache.first[ row ] + 1 ); }
    Cache.factored = false;
}

// LDLᵀ in place: L below the diagonal, D on the diagonal
void ldl_in_place( std::vector<double> &Value, std::vector<std::size_t> const &Start, std::vector<std::size_t> const &First, std::size_t const Count ) {
    auto const at = [ & ]( std::size_t const Row, std::size_t const Column ) -> double & { return Value[ Start[ Row ] + ( Column - First[ Row ] ) ]; };
    for( std::size_t i = 0; i < Count; ++i ) {
        auto const fi { First[ i ] };
        for( std::size_t j = fi; j < i; ++j ) {
            auto const fj { First[ j ] };
            auto sum { at( i, j ) };
            for( std::size_t k = std::max( fi, fj ); k < j; ++k ) { sum -= at( i, k ) * at( j, k ) * at( k, k ); }
            at( i, j ) = sum / at( j, j );
        }
        auto diagonal { at( i, i ) };
        for( std::size_t k = fi; k < i; ++k ) { diagonal -= at( i, k ) * at( i, k ) * at( k, k ); }
        at( i, i ) = diagonal;
    }
}

} // namespace

// LDLᵀ factorization of the conductance matrix of an island in an envelope (profile) after the reverse Cuthill–McKee numbering: an overhead
// line is mostly chains with few cross connections, so the envelope is narrow and the factorization costs almost as little as a pass over
// the nodes. It is done anew only when the layout (the islands) or the state of the feeders (diode, breaker) changes; each step is only the
// substitution with the new currents of the loads
void circuit::factor_island( std::size_t const Island ) {
    auto const &config { current_settings() };
    auto &cache { m_cache[ Island ] };
    auto const &nodes { m_islandnodes[ Island ] };
    auto const count { nodes.size() };
    if( cache.position.empty() ) {
        auto const adjacency { island_adjacency( nodes, m_nodebranches, m_branches ) };
        make_profile( cache, nodes, adjacency, reverse_cuthill_mckee( adjacency ) );
    }
    // the matrix: conductances of the branches, the leakage, internal conductances of the feeders which conduct
    auto &value { cache.value };
    value.assign( cache.start[ count ], 0.0 );
    auto const at = [ & ]( std::size_t const Row, std::size_t const Column ) -> double & { return value[ cache.start[ Row ] + ( Column - cache.first[ Row ] ) ]; };
    for( std::size_t row = 0; row < count; ++row ) { at( row, row ) = config.leakage; }
    for( auto const &link : cache.links ) {
        at( link.row, link.row ) += link.conductance;
        at( link.column, link.column ) += link.conductance;
        at( link.row, link.column ) -= link.conductance;
    }
    for( auto const index : m_islandsources[ Island ] ) {
        auto const &item { m_sources[ index ] };
        if( item.tripped || false == item.conducting ) { continue; }
        auto const row { cache.position[ m_local[ item.node ] ] };
        at( row, row ) += 1.0 / item.internal;
    }
    ldl_in_place( value, cache.start, cache.first, count );
    cache.factored = true;
}

// substitution: x = (LDLᵀ)⁻¹ · b, all in the numbering of the factorization
void circuit::substitute( std::size_t const Island, std::vector<double> &Values ) const {
    auto const &cache { m_cache[ Island ] };
    auto const count { cache.first.size() };
    auto const at = [ & ]( std::size_t const Row, std::size_t const Column ) { return cache.value[ cache.start[ Row ] + ( Column - cache.first[ Row ] ) ]; };
    for( std::size_t i = 0; i < count; ++i ) {
        for( std::size_t k = cache.first[ i ]; k < i; ++k ) { Values[ i ] -= at( i, k ) * Values[ k ]; }
    }
    for( std::size_t i = 0; i < count; ++i ) { Values[ i ] /= at( i, i ); }
    for( std::size_t i = count; i-- > 0; ) {
        for( std::size_t k = cache.first[ i ]; k < i; ++k ) { Values[ k ] -= at( i, k ) * Values[ i ]; }
    }
}

namespace {

// a branch counted at each of its ends separately: the part 1 - f of the consumption to the end a, the part f to the end b
double shareAt( branch const &Item, int const Node ) {
    if( Item.a == Item.b ) { return Item.load; }
    return Node == Item.b ? Item.load_b : Item.load - Item.load_b;
}

double highestOf( std::vector<double> const &Values ) {
    double result { 0.0 };
    for( auto const value : Values ) { result = std::max( result, value ); }
    return result;
}

// state of the feeders of an island (Sources: their numbers in All) the factorization was made with
std::vector<char> islandPattern( std::vector<int> const &Sources, std::vector<source> const &All ) {
    std::vector<char> result;
    for( auto const index : Sources ) { result.push_back( static_cast<char>( ( All[ index ].tripped ? 2 : 0 ) | ( All[ index ].conducting ? 1 : 0 ) ) ); }
    return result;
}

// diodes: a rectifier without regeneration takes no reverse current; it conducts again when the line voltage falls below the source voltage.
// Sources: numbers of the feeders of the island in All, X: voltages of the nodes in the numbering of the factorization (Position) of the local numbers (Local)
bool islandDiodes( std::vector<int> const &Sources, std::vector<source> &All, std::vector<std::size_t> const &Position, std::vector<std::size_t> const &Local, std::vector<double> const &X ) {
    auto changed { false };
    for( auto const index : Sources ) {
        auto &item { All[ index ] };
        if( item.tripped ) { continue; }
        auto const v { X[ Position[ Local[ item.node ] ] ] };
        if( item.conducting && false == item.recuperation && v > item.voltage + 1.0e-6 ) {
            item.conducting = false;
            changed = true;
        }
        else if( false == item.conducting && ( item.recuperation || v < item.voltage - 1.0e-6 ) ) {
            item.conducting = true;
            changed = true;
        }
    }
    return changed;
}

} // namespace

void circuit::islandLoads( std::size_t const Island, std::vector<double> &Load, std::vector<double> &Regen ) const {
    auto const &cache { m_cache[ Island ] };
    for( auto const node : m_islandnodes[ Island ] ) {
        for( auto const index : m_nodebranches[ node ] ) {
            auto const &item { m_branches[ index ] };
            if( item.load == 0.0 ) { continue; }
            auto &target { item.load > 0.0 ? Load : Regen };
            target[ cache.position[ m_local[ node ] ] ] += shareAt( item, node );
        }
    }
}

void circuit::islandLinear( std::size_t const Island, std::vector<double> const &Load, std::vector<double> const &Regen, double const Scale, std::vector<double> &X ) {
    auto &cache { m_cache[ Island ] };
    if( false == cache.factored || cache.pattern != islandPattern( m_islandsources[ Island ], m_sources ) ) {
        factor_island( Island );
        cache.pattern = islandPattern( m_islandsources[ Island ], m_sources );
        cache.input.clear();
    }
    std::ranges::fill( X, 0.0 );
    for( auto const index : m_islandsources[ Island ] ) {
        auto const &item { m_sources[ index ] };
        if( item.tripped || false == item.conducting ) { continue; }
        X[ cache.position[ m_local[ item.node ] ] ] += item.voltage / item.internal;
    }
    for( std::size_t index = 0; index < X.size(); ++index ) { X[ index ] -= Load[ index ] + Scale * Regen[ index ]; }
    // the same currents as the last time (an island with no train on it): the same voltages
    if( X == cache.input ) {
        X = cache.output;
        return;
    }
    cache.input = X;
    substitute( Island, X );
    cache.output = X;
}

// one island: G·v = I (currents of the sources minus the loads); the diodes of the rectifiers and the limit of the regeneration are solved by iterating
void circuit::solve_island( std::size_t const Island ) {
    auto const &config { current_settings() };
    auto const &nodes { m_islandnodes[ Island ] };
    auto const &sources { m_islandsources[ Island ] };
    auto const count { nodes.size() };
    if( count == 0 ) { return; }
    // without any feeder switched on the island has no voltage (the consumption has nowhere to come from, the regeneration has no one to take it)
    if( std::ranges::none_of( sources, [ this ]( int const Index ) { return false == m_sources[ Index ].tripped; } ) ) {
        for( auto const node : nodes ) { m_voltage[ node ] = 0.0; }
        return;
    }
    auto &cache { m_cache[ Island ] };
    // consumption and regeneration in the nodes (numbering of the factorization); the line voltage limits the regeneration
    if( cache.position.empty() ) { factor_island( Island ); cache.pattern = islandPattern( sources, m_sources ); }
    std::vector load( count, 0.0 );
    std::vector regen( count, 0.0 );
    islandLoads( Island, load, regen );
    std::vector<double> x( count );
    auto const hasregen { std::ranges::any_of(regen, []( double const Value ) { return Value != 0.0; } ) };
    double scale { 1.0 };
    for( int attempt = 0; attempt < 8; ++attempt ) {
        islandLinear( Island, load, regen, scale, x );
        if( islandDiodes( sources, m_sources, cache.position, m_local, x ) ) { continue; }
        // the line doesn't take all of the regeneration (no loads and no feeder accepting it): the vehicles give back only as much as keeps the
        // voltage below the threshold. The voltage depends linearly on the part given back, so two solutions (without regeneration and with the present one) determine it
        if( hasregen && highestOf( x ) > config.regen_limit + 0.5 ) {
            auto const top { highestOf( x ) };
            islandLinear( Island, load, regen, 0.0, x );
            auto const bottom { highestOf( x ) };
            scale = ( top > bottom ) ? std::max( 0.0, scale * ( config.regen_limit - bottom ) / ( top - bottom ) ) : 0.0;
            islandLinear( Island, load, regen, scale, x );
            islandDiodes( sources, m_sources, cache.position, m_local, x );
        }
        break;
    }
    for( std::size_t index = 0; index < count; ++index ) { m_voltage[ cache.node[ index ] ] = x[ index ]; }
    // regeneration taken by the line: written to the branches (a vehicle reads how much it could give back)
    m_regenscale[ Island ] = scale;
}

namespace {

// current and output of a feeder and its high-speed breaker (the trip, the pause before reclosing)
void update_source( source &Item, double const V, double const Dt ) {
    Item.current = ( Item.tripped || false == Item.conducting ) ? 0.0 : ( Item.voltage - V ) / Item.internal;
    Item.output = Item.tripped ? 0.0 : V;
    if( Item.tripped ) {
        Item.timer += Dt;
        if( Item.locked ? Item.timer >= Item.slow_timeout : Item.timer >= Item.fast_timeout ) {
            Item.tripped = false;
            Item.conducting = true;
            if( Item.locked ) {
                Item.locked = false;
                Item.trips = 0;
            }
            Item.timer = 0.0;
        }
        return;
    }
    Item.timer += Dt;
    // calm for longer than the long pause: the counter of the reclosings starts from zero
    if( Item.trips > 0 && Item.timer > Item.slow_timeout ) { Item.trips = 0; }
    if( Item.trip_current > 0.0 && std::abs( Item.current ) > Item.trip_current ) {
        Item.tripped = true;
        Item.timer = 0.0;
        ++Item.trips;
        Item.locked = ( Item.trips > Item.repetition );
    }
}

} // namespace

void circuit::solve( double const Dt ) {
    if( false == m_islandsvalid ) { build_islands(); }
    for( std::size_t island = 0; island < m_islandnodes.size(); ++island ) { solve_island( island ); }
    // currents of the feeders and the high-speed breakers
    for( auto &item : m_sources ) {
        update_source( item, voltage( item.node ), Dt );
    }
    if( update_breakers( Dt ) ) { m_islandsvalid = false; }
}

namespace {

// a breaker after a trip (by current or by the paired one): the pause before reclosing
void trip_breaker( breaker &Item, bool const Counted ) {
    Item.tripped = true;
    Item.timer = 0.0;
    Item.current = 0.0;
    if( Counted ) {
        ++Item.trips;
        Item.locked = ( Item.trips > Item.repetition );
    }
}

// the breaker Breaker, closed, after a step: the trip by current and the interlocking; true: the layout has changed
bool updateClosedBreaker( std::vector<breaker> &Breakers, std::size_t const Breaker ) {
    auto &item { Breakers[ Breaker ] };
    // calm for longer than the lockout: the counter of the reclosings starts from zero
    if( item.trips > 0 && item.timer > item.slow_timeout ) { item.trips = 0; }
    if( item.trip_current <= 0.0 || std::abs( item.current ) <= item.trip_current ) { return false; }
    trip_breaker( item, true );
    // interlocking: the paired breaker opens along with it (a short far from it, its current didn't exceed the setting)
    if( item.partner >= 0 && item.partner < static_cast<int>( Breakers.size() ) && false == Breakers[ item.partner ].tripped ) {
        trip_breaker( Breakers[ item.partner ], false );
    }
    return true;
}

} // namespace

bool circuit::update_breakers( double const Dt ) {
    if( m_breakers.empty() ) { return false; }
    // currents of the outlets: the sum of the branches of a breaker (from the busbar to the line)
    for( auto &item : m_breakers ) { item.current = 0.0; }
    for( std::size_t index = 0; index < m_branches.size(); ++index ) {
        auto const which { m_branches[ index ].breaker };
        if( which < 0 || which >= static_cast<int>( m_breakers.size() ) || m_breakers[ which ].tripped ) { continue; }
        m_breakers[ which ].current += branch_current( static_cast<int>( index ) );
    }
    auto changed { false };
    for( std::size_t index = 0; index < m_breakers.size(); ++index ) {
        m_breakers[ index ].timer += Dt;
        auto const switched { m_breakers[ index ].tripped ? updateOpenBreaker( index ) : updateClosedBreaker( m_breakers, index ) };
        if( switched ) { changed = true; }
    }
    return changed;
}

// line test: the line behind an open breaker (the island of the end of the branch on the line side) is shorted to the rails: an earthed disconnector
bool circuit::lineShorted( std::size_t const Breaker ) const {
    for( auto const &item : m_branches ) {
        if( item.breaker != static_cast<int>( Breaker ) ) { continue; }
        auto const which { island( item.b ) };
        if( which < 0 || which >= static_cast<int>( m_islandsources.size() ) ) { continue; }
        if( std::ranges::any_of( m_islandsources[ which ], [ this ]( int const Source ) { return m_sources[ Source ].earth; } ) ) { return true; }
    }
    return false;
}

bool circuit::updateOpenBreaker( std::size_t const Breaker ) {
    auto &item { m_breakers[ Breaker ] };
    if( item.timer < ( item.locked ? item.slow_timeout : item.fast_timeout ) ) { return false; }
    // reclosing with a line test: while the short lasts it stays open and that is another attempt
    item.shorted = lineShorted( Breaker );
    if( item.shorted ) {
        item.timer = 0.0;
        if( item.locked ) { return false; }
        ++item.trips;
        item.locked = ( item.trips > item.repetition );
        return false;
    }
    item.tripped = false;
    item.timer = 0.0;
    if( item.locked ) {
        item.locked = false;
        item.trips = 0;
    }
    return true;
}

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

// common run of the bridged spans A and B (numbers ItemA, ItemB): the ends within 3 m of each other are joined into one node; when none are
// that near (overlap spans on masts shifted against each other, 2026-12-13: the jumper 0640 was there, the current didn't flow), the
// nearest pair of ends is, like a jumper between them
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

namespace {

// makes the circuit of the spans, feeders and disconnectors (the rules are at build() in the header); the order of the steps and expressions is as in a single function
class circuit_builder {
public:
    circuit_builder( std::vector<span_input> const &Spans, std::vector<source_input> const &Sources, std::vector<link_input> const &Links,
        std::vector<source> const &Previous, std::vector<breaker> const &PreviousBreakers, mapping &Result ) :
        m_spans { Spans }, m_sources { Sources }, m_links { Links }, m_previous { Previous }, m_previousbreakers { PreviousBreakers },
        m_result { Result }, m_network { Result.network }, m_count { Spans.size() } {}
    void run();

private:
    static bool gapped( span_input const &Span ) { return Span.gap[ 0 ] >= 0.0 && Span.gap[ 1 ] > Span.gap[ 0 ]; }
    // common run: the spans of chains are given only for the bridged ones; without a chain, when the name of the feeder is the same
    static bool shorted( span_input const &A, span_input const &B ) { return ( A.chain >= 0 && B.chain >= 0 ) || A.power == B.power; }
    bool section( std::string const &Name ) const;
    bool joined( span_input const &A, span_input const &B ) const;
    bool linked( link_input const &Link ) const;
    void join( std::size_t const A, std::size_t const B ) { m_parent[ find_root( m_parent, A ) ] = find_root( m_parent, B ); }
    int node_of( std::size_t Item );
    int bus_of( std::size_t Source );
    int outlet_of( std::size_t Source, int Outlet ) const;
    void keep_state( source &Item ) const;
    void keep_state( breaker &Item ) const;
    void add_earth( std::string_view Name, int Node );
    void join_ends();
    void make_branches();
    void join_parts();
    void note_nearest( std::size_t Item );
    void make_outlets();
    void pair_partners();
    void set_partner( std::size_t Source, std::size_t Outlet, std::string_view Partner );
    void attach_nearest();
    void attach_feed( std::size_t Source, feed_input const &Feed );
    void attach_feeds();
    void attach_link( link_input const &Link );
    void map_powered();
    void map_sections();

    std::vector<span_input> const &m_spans;
    std::vector<source_input> const &m_sources;
    std::vector<link_input> const &m_links;
    std::vector<source> const &m_previous;
    std::vector<breaker> const &m_previousbreakers;
    mapping &m_result;
    circuit &m_network;
    settings const &m_config { current_settings() };
    std::size_t m_count;
    std::map<std::string, std::size_t, std::less<>> m_named;
    // ends of the spans (span * 2 + end) joined into nodes
    std::vector<std::size_t> m_parent;
    std::map<std::size_t, int> m_nodes;
    std::vector<int> m_branches;
    std::vector<int> m_after;
    // parts of the line (ends connected by spans and disconnectors): a sectioning cabin without connections enters each of them
    std::vector<std::size_t> m_whole;
    // places of a cable without connections: a feeder has one, the nearest; a cabin has the nearest in each part (feeder, part) -> (distance, end)
    std::map<std::pair<std::size_t, std::size_t>, std::pair<double, std::size_t>> m_nearest;
    std::map<std::size_t, int> m_buses;    // feeder -> node of its busbar
    std::map<std::pair<std::size_t, std::size_t>, int> m_outlets;
    std::vector<std::pair<int, mapping::section_feed>> m_feeds;    // the feeders which enter the line: the node and the feeder
};

bool circuit_builder::section( std::string const &Name ) const {
    auto const found { m_named.find( Name ) };
    return found != m_named.end() && m_sources[ found->second ].section;
}

bool circuit_builder::joined( span_input const &A, span_input const &B ) const {
    // spans of chains: always connected within a chain (the electrical boundary is the gap of an insulator), not between chains (only jumpers
    // and disconnectors do that)
    if( A.chain >= 0 || B.chain >= 0 ) { return A.chain == B.chain; }
    // a span with an insulator: the electrical boundary is in its gap, it is always connected to its neighbours
    return A.power == B.power || section( A.power ) || section( B.power ) || gapped( A ) || gapped( B );
}

bool circuit_builder::linked( link_input const &Link ) const {
    return Link.a >= 0 && Link.b >= 0 && Link.a < static_cast<int>( m_count ) && Link.b < static_cast<int>( m_count );
}

int circuit_builder::node_of( std::size_t const Item ) {
    auto const top { find_root( m_parent, Item ) };
    auto found { m_nodes.find( top ) };
    if( found == m_nodes.end() ) { found = m_nodes.emplace( top, m_network.add_node() ).first; }
    return found->second;
}

void circuit_builder::keep_state( source &Item ) const {
    for( auto const &kept : m_previous ) {
        if( kept.name != Item.name ) { continue; }
        Item.tripped = kept.tripped;
        Item.locked = kept.locked;
        Item.timer = kept.timer;
        Item.trips = kept.trips;
        Item.conducting = kept.conducting;
    }
}

void circuit_builder::keep_state( breaker &Item ) const {
    for( auto const &kept : m_previousbreakers ) {
        if( kept.name != Item.name ) { continue; }
        Item.tripped = kept.tripped;
        Item.locked = kept.locked;
        Item.timer = kept.timer;
        Item.trips = kept.trips;
        Item.shorted = kept.shorted;
    }
}

int circuit_builder::bus_of( std::size_t const Source ) {
    auto bus { m_buses.find( Source ) };
    if( bus != m_buses.end() ) { return bus->second; }
    auto const &input { m_sources[ Source ] };
    bus = m_buses.emplace( Source, m_network.add_node() ).first;
    if( false == input.section ) {
        auto item { input.parameters };
        item.node = bus->second;
        keep_state( item );
        m_network.add_source( item );
        m_result.sources.push_back( item.name );
    }
    return bus->second;
}

int circuit_builder::outlet_of( std::size_t const Source, int const Outlet ) const {
    auto const found { m_outlets.find( { Source, static_cast<std::size_t>( std::max( Outlet, 0 ) ) } ) };
    return ( Outlet >= 0 && found != m_outlets.end() ) ? found->second : -1;
}

// an end of a span shorted to the rails: a source of 0 V which takes a current both ways, without a breaker
void circuit_builder::add_earth( std::string_view const Name, int const Node ) {
    source earth;
    earth.name = Name;
    earth.node = Node;
    earth.voltage = 0.0;
    earth.internal = kSwitchResistance;
    earth.recuperation = true;
    earth.earth = true;
    m_network.add_source( earth );
    m_result.sources.push_back( earth.name );
}

void circuit_builder::join_ends() {
    std::iota( m_parent.begin(), m_parent.end(), 0 );
    for( std::size_t item = 0; item < m_count; ++item ) {
        auto const &span { m_spans[ item ] };
        for( int end = 0; end < 2; ++end ) {
            auto const next { span.next[ end ] };
            if( next < 0 || next >= static_cast<int>( m_count ) || false == joined( span, m_spans[ next ] ) ) { continue; }
            join( item * 2 + end, static_cast<std::size_t>( next ) * 2 + span.nextend[ end ] );
        }
        for( auto const other : span.parallel ) {
            if( other < 0 || other >= static_cast<int>( m_count ) || other == static_cast<int>( item ) || false == shorted( span, m_spans[ other ] ) ) { continue; }
            join_parallel( span, item, m_spans[ other ], static_cast<std::size_t>( other ), [ this ]( std::size_t const A, std::size_t const B ) { join( A, B ); } );
        }
    }
}

void circuit_builder::make_branches() {
    m_branches.assign( m_count, 0 );
    m_after.assign( m_count, -1 );
    for( std::size_t item = 0; item < m_count; ++item ) {
        auto const &span { m_spans[ item ] };
        auto const length { distance( span.ends[ 0 ].data(), span.ends[ 1 ].data() ) };
        auto const perm { span.resistivity + m_config.rail * 1.0e-3 };
        if( span.gap[ 0 ] >= 0.0 && span.gap[ 1 ] > span.gap[ 0 ] ) {
            // a section insulator: two branches, from the ends to the edges of the gap (the edges are separate nodes: a gap in the circuit)
            auto const g0 { std::clamp( span.gap[ 0 ], 0.0, 1.0 ) };
            auto const g1 { std::clamp( span.gap[ 1 ], 0.0, 1.0 ) };
            // the nodes are made in the order they always had on Windows, where the arguments were evaluated right to left; the
            // order the compiler picks would number them differently on each platform
            auto const gapStart { m_network.add_node() };
            auto const start { node_of( item * 2 ) };
            m_branches[ item ] = m_network.add_branch( start, gapStart, length * g0 * perm );
            auto const end { node_of( item * 2 + 1 ) };
            auto const gapEnd { m_network.add_node() };
            m_after[ item ] = m_network.add_branch( gapEnd, end, length * ( 1.0 - g1 ) * perm );
            continue;
        }
        auto const end { node_of( item * 2 + 1 ) };
        auto const start { node_of( item * 2 ) };
        m_branches[ item ] = m_network.add_branch( start, end, length * perm );
    }
}

void circuit_builder::join_parts() {
    m_whole = m_parent;
    for( std::size_t item = 0; item < m_count; ++item ) {
        if( false == gapped( m_spans[ item ] ) ) { m_whole[ find_root( m_whole, item * 2 ) ] = find_root( m_whole, item * 2 + 1 ); }
    }
    for( auto const &link : m_links ) {
        if( false == linked( link ) ) { continue; }
        m_whole[ find_root( m_whole, static_cast<std::size_t>( link.a ) * 2 + link.a_end ) ] = find_root( m_whole, static_cast<std::size_t>( link.b ) * 2 + link.b_end );
    }
}

void circuit_builder::note_nearest( std::size_t const Item ) {
    auto const found { m_named.find( m_spans[ Item ].power ) };
    if( found == m_named.end() || false == m_sources[ found->second ].feeds.empty() ) { return; }
    auto const &input { m_sources[ found->second ] };
    // a span with an insulator: its feeder is of the part before the gap (the end 0); the end 1 belongs to the section behind the insulator
    for( int end = 0; end < ( gapped( m_spans[ Item ] ) ? 1 : 2 ); ++end ) {
        auto const key { std::make_pair( found->second, ( input.section || input.each_part ) ? find_root( m_whole, Item * 2 + end ) : std::size_t { 0 } ) };
        auto const gap { distance( m_spans[ Item ].ends[ end ].data(), input.location.data() ) };
        auto place { m_nearest.find( key ) };
        if( place == m_nearest.end() || gap < place->second.first ) { m_nearest[ key ] = { gap, Item * 2 + end }; }
    }
}

// breakers of the outlets: all outlets of the feeders, their state from the old circuit by name
void circuit_builder::make_outlets() {
    for( std::size_t index = 0; index < m_sources.size(); ++index ) {
        for( std::size_t outlet = 0; outlet < m_sources[ index ].outlets.size(); ++outlet ) {
            auto item { m_sources[ index ].outlets[ outlet ] };
            keep_state( item );
            m_outlets[ { index, outlet } ] = m_network.add_breaker( item );
        }
    }
}

void circuit_builder::set_partner( std::size_t const Source, std::size_t const Outlet, std::string_view const Partner ) {
    auto &breakers { m_network.breakers() };
    for( std::size_t other = 0; other < breakers.size(); ++other ) {
        if( breakers[ other ].name == Partner ) { breakers[ m_outlets[ { Source, Outlet } ] ].partner = static_cast<int>( other ); }
    }
}

void circuit_builder::pair_partners() {
    for( std::size_t index = 0; index < m_sources.size(); ++index ) {
        for( std::size_t outlet = 0; outlet < m_sources[ index ].partners.size() && outlet < m_sources[ index ].outlets.size(); ++outlet ) {
            auto const &partner { m_sources[ index ].partners[ outlet ] };
            if( partner.empty() ) { continue; }
            set_partner( index, outlet, partner );
        }
    }
}

void circuit_builder::attach_nearest() {
    for( auto const &[ key, place ] : m_nearest ) {
        // the node of the span before the bus, as on Windows (see make_branches())
        auto const node { node_of( place.second ) };
        auto const bus { bus_of( key.first ) };
        auto const outlet { m_sources[ key.first ].outlets.empty() ? -1 : 0 };
        m_network.add_branch( bus, node, m_sources[ key.first ].section ? m_config.cabin : m_config.feeder, outlet_of( key.first, outlet ) );
        m_feeds.push_back( { node, { m_sources[ key.first ].parameters.name, outlet, m_sources[ key.first ].section } } );
    }
}

// a connection: closed, a cable; earthed, the end of the span shorted to the rails; open, nothing
void circuit_builder::attach_feed( std::size_t const Source, feed_input const &Feed ) {
    if( Feed.span < 0 || Feed.span >= static_cast<int>( m_count ) ) { return; }
    auto const node { node_of( static_cast<std::size_t>( Feed.span ) * 2 + Feed.end ) };
    if( Feed.state == 0 ) {
        m_network.add_branch( bus_of( Source ), node, m_sources[ Source ].section ? m_config.cabin : m_config.feeder, outlet_of( Source, Feed.outlet ) );
        m_feeds.push_back( { node, { m_sources[ Source ].parameters.name, Feed.outlet, m_sources[ Source ].section } } );
    }
    else if( Feed.state == 2 ) { add_earth( "earth:" + m_sources[ Source ].parameters.name, node ); }
}

void circuit_builder::attach_feeds() {
    for( std::size_t index = 0; index < m_sources.size(); ++index ) {
        for( auto const &feed : m_sources[ index ].feeds ) { attach_feed( index, feed ); }
    }
}

// a disconnector: closed, a branch; earthed, the side B shorted to the rails
void circuit_builder::attach_link( link_input const &Link ) {
    if( false == linked( Link ) ) { return; }
    auto const a { node_of( static_cast<std::size_t>( Link.a ) * 2 + Link.a_end ) };
    auto const b { node_of( static_cast<std::size_t>( Link.b ) * 2 + Link.b_end ) };
    if( Link.state == 0 ) { m_network.add_branch( a, b, kSwitchResistance + Link.resistance ); }
    else if( Link.state == 2 ) { add_earth( "earth:" + Link.name, b ); }
}

// only the spans of a part with a feeder are in the circuit; the rest have the nominal voltage of their chain or none, as the scene tells
// them apart (world/catenary_power_scene.cpp). The breakers of the outlets count as closed: a part behind a tripped outlet is in the
// circuit (without a voltage)
void circuit_builder::map_powered() {
    std::vector<char> tripped;
    for( auto &item : m_network.breakers() ) { tripped.push_back( item.tripped ? 1 : 0 ); item.tripped = false; }
    m_network.prepare();
    for( std::size_t item = 0; item < m_count; ++item ) {
        if( auto const &first { m_network.branches()[ m_branches[ item ] ] }; m_network.island_powered( first.a ) ) { m_result.branch[ item ] = m_branches[ item ]; }
        if( m_after[ item ] >= 0 && m_network.island_powered( m_network.branches()[ m_after[ item ] ].b ) ) { m_result.branch_after[ item ] = m_after[ item ]; }
    }
    if( std::ranges::any_of( tripped, []( char const Flag ) { return Flag != 0; } ) ) {
        for( std::size_t item = 0; item < tripped.size(); ++item ) { m_network.breakers()[ item ].tripped = ( tripped[ item ] != 0 ); }
        m_network.invalidate();
    }
}

// the sections (mapping::section): the nodes joined by the branches which don't lead to a busbar, and the feeder of each
void circuit_builder::map_sections() {
    m_result.section.assign( m_network.nodes(), -1 );
    std::vector<std::size_t> parts( m_network.nodes() );
    std::iota( parts.begin(), parts.end(), std::size_t { 0 } );
    std::vector<char> bus( m_network.nodes(), 0 );
    for( auto const &[ feeder, node ] : m_buses ) { bus[ node ] = 1; }
    for( auto const &branch : m_network.branches() ) {
        if( bus[ branch.a ] == 0 && bus[ branch.b ] == 0 ) { parts[ find_root( parts, branch.a ) ] = find_root( parts, branch.b ); }
    }
    std::map<std::size_t, mapping::section_feed> found;
    for( auto const &[ node, feed ] : m_feeds ) {
        auto const [ place, added ] { found.try_emplace( find_root( parts, node ), feed ) };
        if( false == added && std::tie( feed.cabin, feed.source, feed.outlet ) < std::tie( place->second.cabin, place->second.source, place->second.outlet ) ) { place->second = feed; }
    }
    std::map<std::size_t, int> numbers;
    for( auto const &[ part, feed ] : found ) {
        numbers.emplace( part, static_cast<int>( m_result.feeds.size() ) );
        m_result.feeds.push_back( feed );
    }
    for( std::size_t node = 0; node < parts.size(); ++node ) {
        if( auto const number { numbers.find( find_root( parts, node ) ) }; number != numbers.end() ) { m_result.section[ node ] = number->second; }
    }
}

void circuit_builder::run() {
    m_network.clear();
    m_result.branch.assign( m_count, -1 );
    m_result.branch_after.assign( m_count, -1 );
    m_result.sources.clear();
    m_result.spans = m_spans;
    m_result.feeds.clear();
    m_result.section.clear();
    if( m_spans.empty() ) { return; }
    for( std::size_t index = 0; index < m_sources.size(); ++index ) { m_named.try_emplace( m_sources[ index ].parameters.name, index ); }
    m_parent.resize( m_count * 2 );
    join_ends();
    make_branches();
    join_parts();
    for( std::size_t item = 0; item < m_count; ++item ) { note_nearest( item ); }
    make_outlets();
    pair_partners();
    attach_nearest();
    attach_feeds();
    for( auto const &link : m_links ) { attach_link( link ); }
    map_powered();
    map_sections();
}

} // namespace

void build( std::vector<span_input> const &Spans, std::vector<source_input> const &Sources, mapping &Result, std::vector<source> const &Previous, std::vector<link_input> const &Links, std::vector<breaker> const &PreviousBreakers ) {
    circuit_builder { Spans, Sources, Links, Previous, PreviousBreakers, Result }.run();
}

bool mapping::locate( std::size_t const Span, double Along, int &Branch, double &Position ) const {
    if( Span >= branch.size() ) { return false; }
    Along = std::clamp( Along, 0.0, 1.0 );
    if( auto const gapped { Span < spans.size() && spans[ Span ].gap[ 0 ] >= 0.0 && spans[ Span ].gap[ 1 ] > spans[ Span ].gap[ 0 ] }; false == gapped ) {
        Branch = branch[ Span ];
        Position = Along;
        return Branch >= 0;
    }
    auto const g0 { std::clamp( spans[ Span ].gap[ 0 ], 0.0, 1.0 ) };
    if( auto const g1 { std::clamp( spans[ Span ].gap[ 1 ], 0.0, 1.0 ) }; Along < 0.5 * ( g0 + g1 ) ) {
        Branch = branch[ Span ];
        Position = g0 > 1.0e-6 ? std::min( 1.0, Along / g0 ) : 1.0;
    }
    else {
        Branch = branch_after[ Span ];
        Position = g1 < 1.0 - 1.0e-6 ? std::max( 0.0, ( Along - g1 ) / ( 1.0 - g1 ) ) : 0.0;
    }
    return Branch >= 0;
}

} // namespace catenary_power
