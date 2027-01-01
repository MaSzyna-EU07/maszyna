#include "world/catenary_solver.h"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <numeric>
#include <ranges>
#include <stdexcept>

namespace catenary {

double network_type::y_length( double const Span ) const {
    for( auto const &[ minSpan, yLength ] : y_length_by_span ) {
        if( Span >= minSpan ) { return yLength; }
    }
    return 0.0;
}

double network_type::y_length( double const Span, double const Height ) const {
    auto const full { y_length( Span ) };
    if( Height >= kLowHeight || y_length_by_span.empty() ) { return full; }
    auto const shortest { std::ranges::min( y_length_by_span | std::views::values ) };
    return std::min( full, shortest );
}

namespace {

struct point_load { double x; double force; };

// rope with a horizontal tension constant by sections, loaded with a continuous load (constant by sections) and concentrated forces.
// the heights of both ends are given; the reaction at the start comes from the condition on the difference of the heights.
class cable {
public:
    cable( double Length, double Ystart, double Yend ) : m_length( Length ), m_ystart( Ystart ), m_yend( Yend ) {}
    // the zones have to cover the whole length without gaps, with x rising
    void add_zone( double X0, double X1, double Tension, double Weight ) { m_zones.emplace_back( X0, X1, Tension, Weight ); }
    void add_load( double X, double Force ) { m_loads.push_back( { X, Force } ); }
    void solve() {
        std::ranges::sort( m_loads, []( point_load const &L, point_load const &R ) { return L.x < R.x; } );
        // points of division: limits of the zones and concentrated forces
        m_nodes.clear();
        m_nodes.push_back( 0.0 );
        for( auto const &zone : m_zones ) { m_nodes.push_back( zone.x1 ); }
        for( auto const &load : m_loads ) { m_nodes.push_back( load.x ); }
        std::ranges::sort( m_nodes );
        m_nodes.erase( std::ranges::unique( m_nodes, []( double L, double R ) { return std::abs( L - R ) < 1e-9; } ).begin(), m_nodes.end() );
        // y(L) - y(0) = sum over the sections of the integral of (R - W(x)) / H ; W(x) = the load to the left of x
        // on a section without concentrated forces: W(x) = W0 + w (x - x0)  ->  integral = [ (R - W0) d - w d^2 / 2 ] / H
        double sumcoefficient { 0.0 };
        double sumconstant { 0.0 };
        double loadleft { 0.0 };
        m_segments.clear();
        for( std::size_t index = 0; index + 1 < m_nodes.size(); ++index ) {
            auto const x0 { m_nodes[ index ] };
            auto const x1 { m_nodes[ index + 1 ] };
            for( auto const &load : m_loads ) {
                if( std::abs( load.x - x0 ) < 1e-9 ) { loadleft += load.force; }
            }
            auto const &zone { zone_at( 0.5 * ( x0 + x1 ) ) };
            auto const d { x1 - x0 };
            sumcoefficient += d / zone.tension;
            sumconstant += ( -loadleft * d - 0.5 * zone.weight * d * d ) / zone.tension;
            m_segments.emplace_back( x0, x1, zone.tension, zone.weight, loadleft );
            loadleft += zone.weight * d;
        }
        // positive y is up, the rope falls when R - W > 0, hence the minus sign
        m_reaction = ( ( m_ystart - m_yend ) - sumconstant ) / sumcoefficient;
        double y { m_ystart };
        for( auto &segment : m_segments ) {
            segment.y0 = y;
            auto const d { segment.x1 - segment.x0 };
            y -= ( ( m_reaction - segment.loadleft ) * d - 0.5 * segment.weight * d * d ) / segment.tension;
        }
    }
    double height( double X ) const {
        X = std::clamp( X, 0.0, m_length );
        for( auto const &segment : m_segments ) {
            if( X <= segment.x1 + 1e-9 ) {
                auto const d { X - segment.x0 };
                return segment.y0 - ( ( m_reaction - segment.loadleft ) * d - 0.5 * segment.weight * d * d ) / segment.tension;
            }
        }
        return m_yend;
    }
    std::vector<double> const &nodes() const { return m_nodes; }

private:
    struct zone {
        double x0;
        double x1;
        double tension;
        double weight;
    };
    struct segment {
        double x0;
        double x1;
        double tension;
        double weight;
        double loadleft;
        double y0 { 0.0 };
    };
    zone const &zone_at( double X ) const {
        for( auto const &zone : m_zones ) {
            if( X <= zone.x1 + 1e-9 ) { return zone; }
        }
        return m_zones.back();
    }
    double m_length;
    double m_ystart;
    double m_yend;
    std::vector<zone> m_zones;
    std::vector<point_load> m_loads;
    std::vector<double> m_nodes;
    std::vector<segment> m_segments;
    double m_reaction { 0.0 };
};

// distance of two numbers less than Limit
auto closer_than( double const Limit ) { return [ Limit ]( double L, double R ) { return std::abs( L - R ) < Limit; }; }

// computes a span with droppers; the data checked by solve_span
class span_solver {
public:
    span_solver( network_type const &Type, span_input const &Input )
        : type( Type ), input( Input ), length( Input.length ),
          heightstart( Input.height_start >= 0.0 ? Input.height_start : Type.structure_height ),
          heightend( Input.height_end >= 0.0 ? Input.height_end : Type.structure_height ), messenger( length, heightstart, heightend ) {}

    span_result solve( double const Samplestep ) {
        place_hangers();
        find_y_reach();
        result.y_length = 2.0 * std::max( reachstart, reachend );
        load_messenger();
        messenger.solve();
        result.y_start = solve_y( false );
        result.y_end = solve_y( true );
        keep_y_halves();
        cut_hangers();
        sample_messenger( Samplestep );
        return result;
    }

private:
    bool on_y_start( double X ) const { return reachstart > 0.0 && X < reachstart - 1e-9; }
    bool on_y_end( double X ) const { return reachend > 0.0 && X > length - reachend + 1e-9; }

    void place_hangers() {
        // positions of the droppers
        double x { 0.0 };
        for( std::size_t index = 0; index + 1 < input.hanger_gaps.size(); ++index ) {
            x += input.hanger_gaps[ index ];
            positions.push_back( x );
        }
        auto const count { positions.size() };
        // load of each dropper: the contact wire by halves of the neighbouring sections plus the mass of the dropper
        auto const contactweight { type.contact_mass * type.contact_count * gravity };
        loads.resize( count );
        for( std::size_t index = 0; index < count; ++index ) {
            auto const left { index == 0 ? 0.0 : 0.5 * ( positions[ index - 1 ] + positions[ index ] ) };
            auto const right { index + 1 == count ? length : 0.5 * ( positions[ index ] + positions[ index + 1 ] ) };
            loads[ index ] = contactweight * ( right - left ) + type.hanger_mass * gravity;
        }
    }
    // zone of the Y suspension on both sides of the span
    void find_y_reach() {
        auto const typical { type.y_length( length ) };
        reachstart = 0.5 * y_length_at( input.y_at_start, input.y_length_start, typical );
        reachend = 0.5 * y_length_at( input.y_at_end, input.y_length_end, typical );
    }
    // Ly at a suspension: the one given for it or of the type by the length of the span; 0 when there is no Y
    double y_length_at( bool const Yat, double const Own, double const Typical ) const {
        auto const ylength { Own >= 0.0 ? Own : Typical };
        return ( Yat && ylength < length && type.y_tension > 0.0 ) ? ylength : 0.0;
    }
    // upper messenger wire
    void load_messenger() {
        auto const fullweight { type.messenger_mass * gravity * type.messenger_count };
        if( reachstart > 0.0 || reachend > 0.0 ) { load_y_zones( fullweight ); }
        else { messenger.add_zone( 0.0, length, type.messenger_tension, fullweight ); }
        for( std::size_t index = 0; index < positions.size(); ++index ) {
            if( on_y_start( positions[ index ] ) || on_y_end( positions[ index ] ) ) { continue; }
            messenger.add_load( positions[ index ], loads[ index ] );
        }
    }
    // in the zone of Y the upper messenger wire carries its tension less the tension of the Y rope, and with two messenger wires only its own weight
    void load_y_zones( double const fullweight ) {
        // vertical force which the end of the Y rope passes to the messenger wire (half of the rope on one side of the suspension)
        double ystartforce { 0.0 };
        double yendforce { 0.0 };
        for( std::size_t index = 0; index < positions.size(); ++index ) {
            if( on_y_start( positions[ index ] ) ) { ystartforce += loads[ index ]; }
            if( on_y_end( positions[ index ] ) ) { yendforce += loads[ index ]; }
        }
        ystartforce += yweight * reachstart;
        yendforce += yweight * reachend;
        auto const hasystart { reachstart > 0.0 };
        auto const hasyend { reachend > 0.0 };
        auto const zonetension { type.messenger_tension - type.y_tension };
        if( zonetension <= 0.0 ) { throw std::invalid_argument( "Y tension must be lower than messenger tension" ); }
        auto const zoneweight { type.messenger_count > 1 ? type.messenger_mass * gravity : fullweight };
        if( hasystart ) { messenger.add_zone( 0.0, reachstart, zonetension, zoneweight ); }
        messenger.add_zone( reachstart, length - reachend, type.messenger_tension, fullweight );
        if( hasyend ) { messenger.add_zone( length - reachend, length, zonetension, zoneweight ); }
        if( hasystart ) { messenger.add_load( reachstart, ystartforce ); }
        if( hasyend ) { messenger.add_load( length - reachend, yendforce ); }
    }
    // Y rope: computed from the axis of the suspension (a horizontal tangent there – the assumption of symmetry with the neighbouring span) to the clamp
    std::vector<point2> solve_y( bool const Atend ) const {
        std::vector<point2> points;
        auto const reach { Atend ? reachend : reachstart };
        if( reach <= 0.0 ) { return points; }
        auto const yloads { y_loads( Atend ) };
        // the clamp may lie below the upper messenger wire, e.g. when the lower one is fastened to it from below
        auto const junction { messenger.height( Atend ? length - reach : reach ) - type.y_junction_drop };
        // slope at the point s: ( weight of the rope on the section 0..s + droppers on 0..s ) / tension ; the height computed back from the clamp
        std::vector stations { 0.0, reach };
        for( auto const &load : yloads ) { stations.push_back( load.x ); }
        std::ranges::sort(stations );
        stations.erase(std::ranges::unique(stations, closer_than( 1e-9 )).begin(), stations.end());
        std::vector<double> heights( stations.size() );
        heights.back() = junction;
        for( auto index = stations.size() - 1; index > 0; --index ) {
            auto const s0 { stations[ index - 1 ] };
            auto const s1 { stations[ index ] };
            auto const carried { carried_at( yloads, s0 ) };
            // integral from s0 to s1 of ( yweight * s + carried ) / T
            auto const rise { ( 0.5 * yweight * ( s1 * s1 - s0 * s0 ) + carried * ( s1 - s0 ) ) / type.y_tension };
            heights[ index - 1 ] = heights[ index ] - rise;
        }
        for( std::size_t index = 0; index < stations.size(); ++index ) {
            points.push_back( { Atend ? length - stations[ index ] : stations[ index ], heights[ index ] } );
        }
        if( Atend ) { std::ranges::reverse( points ); }
        return points;
    }
    // droppers on the Y rope; the coordinate s: distance from the axis of the suspension into the span
    std::vector<point_load> y_loads( bool const Atend ) const {
        std::vector<point_load> yloads;
        for( std::size_t index = 0; index < positions.size(); ++index ) {
            auto const x { positions[ index ] };
            if( Atend ? on_y_end( x ) : on_y_start( x ) ) { yloads.push_back( { Atend ? length - x : x, loads[ index ] } ); }
        }
        std::ranges::sort( yloads, []( point_load const &L, point_load const &R ) { return L.x < R.x; } );
        return yloads;
    }
    // weight of the droppers from the axis of the suspension to s
    static double carried_at( std::vector<point_load> const &Loads, double const S ) {
        double carried { 0.0 };
        for( auto const &load : Loads ) {
            if( load.x <= S + 1e-9 ) { carried += load.force; }
        }
        return carried;
    }
    // halves of the Y rope to be computed along with the neighbouring spans if needed
    void keep_y_halves() {
        result.y_half_start.reach = reachstart;
        result.y_half_end.reach = reachend;
        if( reachstart > 0.0 ) { result.y_half_start.junction = messenger.height( reachstart ) - type.y_junction_drop; }
        if( reachend > 0.0 ) { result.y_half_end.junction = messenger.height( length - reachend ) - type.y_junction_drop; }
        for( std::size_t index = 0; index < positions.size(); ++index ) {
            auto const x { positions[ index ] };
            if( on_y_start( x ) ) { result.y_half_start.loads.emplace_back( x, loads[ index ] ); }
            if( on_y_end( x ) ) { result.y_half_end.loads.emplace_back( length - x, loads[ index ] ); }
        }
    }
    static double y_height( std::vector<point2> const &Points, double const X ) {
        for( auto const &point : Points ) {
            if( std::abs( point.x - X ) < 1e-6 ) { return point.y; }
        }
        return 0.0;
    }
    // droppers
    void cut_hangers() {
        for( auto const x : positions ) {
            hanger item;
            item.x = x;
            if( on_y_start( x ) ) { item.on_y = true; item.length = y_height( result.y_start, x ) - type.y_hanger_drop; }
            else if( on_y_end( x ) ) { item.on_y = true; item.length = y_height( result.y_end, x ) - type.y_hanger_drop; }
            else { item.length = messenger.height( x ) - type.messenger_stack; }
            result.hangers.push_back( item );
        }
    }
    // course of the messenger wire for drawing: the nodes of the loads and points between them every Samplestep
    void sample_messenger( double const Samplestep ) {
        auto nodes { messenger.nodes() };
        auto const step { std::max( 0.1, Samplestep ) };
        double x { step };
        while( x < length ) { nodes.push_back( x ); x += step; }
        std::ranges::sort( nodes );
        nodes.erase( std::ranges::unique( nodes, closer_than( 1e-6 ) ).begin(), nodes.end() );
        for( auto const at : nodes ) {
            auto const y { messenger.height( at ) };
            result.messenger.push_back( { at, y } );
            auto const chord { heightstart + ( heightend - heightstart ) * at / length };
            result.sag = std::max( result.sag, chord - y );
        }
    }

    network_type const &type;
    span_input const &input;
    double const length;
    double const heightstart;
    double const heightend;
    double const yweight { type.y_mass * gravity };
    std::vector<double> positions;      // positions of the droppers
    std::vector<double> loads;          // and their loads
    double reachstart { 0.0 };          // half of Ly at the start of the span; 0 when there is no Y
    double reachend { 0.0 };
    cable messenger;
    span_result result;
};

} // namespace

span_result solve_span( network_type const &Type, span_input const &Input, double const Samplestep ) {

    auto const length { Input.length };
    if( length <= 0.0 ) { throw std::invalid_argument( "span length must be positive" ); }
    if( Input.hanger_gaps.size() < 2 ) { throw std::invalid_argument( "at least one hanger is required" ); }
    if( auto const gapsum { std::accumulate( Input.hanger_gaps.begin(), Input.hanger_gaps.end(), 0.0 ) }; std::abs( gapsum - length ) > 0.01 ) { throw std::invalid_argument( "hanger gaps do not add up to span length" ); }
    if( Type.messenger_tension <= 0.0 ) { throw std::invalid_argument( "messenger tension must be positive" ); }
    return span_solver( Type, Input ).solve( Samplestep );
}

namespace {

double shortest_hanger( span_result const &Span ) { return std::ranges::min( Span.hangers, {}, &hanger::length ).length; }

} // namespace

span_result SolveSpanAbove( network_type const &Type, span_input const &Input, double const Samplestep ) {

    auto result { solve_span( Type, Input, Samplestep ) };
    auto const start { Input.height_start >= 0.0 ? Input.height_start : Type.structure_height };
    auto const end { Input.height_end >= 0.0 ? Input.height_end : Type.structure_height };
    auto const needed { std::min( kShortestHanger, 0.5 * ( std::min( start, end ) - Type.messenger_stack ) ) };
    if( needed <= 0.0 || shortest_hanger( result ) >= needed ) { return result; }
    // the smallest factor of the pull with which the droppers fit in
    auto type { Type };
    auto low { 1.0 };
    auto high { 32.0 };
    for( int step = 0; step < 16; ++step ) {
        auto const middle { 0.5 * ( low + high ) };
        type.messenger_tension = Type.messenger_tension * middle;
        type.y_tension = Type.y_tension * middle;
        ( shortest_hanger( solve_span( type, Input, Samplestep ) ) >= needed ? high : low ) = middle;
    }
    type.messenger_tension = Type.messenger_tension * high;
    type.y_tension = Type.y_tension * high;
    return solve_span( type, Input, Samplestep );
}

span_result solve_free_span( network_type const &Type, double const Length, double const Heightstart, double const Heightend, double const Samplestep ) {

    if( Length <= 0.0 ) { throw std::invalid_argument( "span length must be positive" ); }
    if( Type.messenger_tension <= 0.0 ) { throw std::invalid_argument( "messenger tension must be positive" ); }
    span_result result;
    cable messenger { Length, Heightstart, Heightend };
    messenger.add_zone( 0.0, Length, Type.messenger_tension, Type.messenger_mass * gravity * Type.messenger_count );
    messenger.solve();
    auto const pieces { std::max( 1, static_cast<int>( std::ceil( Length / std::max( 0.5, Samplestep ) ) ) ) };
    for( int piece = 0; piece <= pieces; ++piece ) {
        auto const x { Length * piece / pieces };
        auto const y { messenger.height( x ) };
        result.messenger.push_back( { x, y } );
        result.sag = std::max( result.sag, Heightstart + ( Heightend - Heightstart ) * x / Length - y );
    }
    // without droppers the contact wire hangs under its own weight too
    if( Type.contact_tension > 0.0 ) {
        cable contact { Length, 0.0, 0.0 };
        contact.add_zone( 0.0, Length, Type.contact_tension, Type.contact_mass * gravity * Type.contact_count );
        contact.solve();
        for( int piece = 0; piece <= pieces; ++piece ) {
            auto const x { Length * piece / pieces };
            result.contact.push_back( { x, contact.height( x ) } );
        }
    }
    return result;
}

std::vector<double> anchor_dropper_places( double const Length, bool const Atstart ) {

    std::vector<double> places;
    if( Length < kAnchorDropperFree ) { return places; }
    auto const count { std::max( 1, static_cast<int>( std::floor( ( Length - kAnchorDropperFree ) / kAnchorDropperGap ) ) ) };
    for( int index = 1; index <= count; ++index ) {
        auto const from { index * kAnchorDropperGap };
        places.push_back( Atstart ? Length - from : from );
    }
    return places;
}

void join_y( network_type const &Type, span_result &Span, double const Length, bool const Atend, y_half const &Neighbour ) {

    auto const &mine { Atend ? Span.y_half_end : Span.y_half_start };
    if( mine.reach <= 0.0 || Neighbour.reach <= 0.0 || Type.y_tension <= 0.0 ) { return; }
    // coordinate u: from the clamp in this span (0), through the axis of the suspension (mine.reach), to the clamp in the neighbouring one
    auto const total { mine.reach + Neighbour.reach };
    cable rope { total, mine.junction, Neighbour.junction };
    rope.add_zone( 0.0, total, Type.y_tension, Type.y_mass * gravity );
    for( auto const &[ loadOffset, loadForce ] : mine.loads ) { rope.add_load( mine.reach - loadOffset, loadForce ); }
    for( auto const &[ loadOffset, loadForce ] : Neighbour.loads ) { rope.add_load( mine.reach + loadOffset, loadForce ); }
    rope.solve();
    // points of the rope in this span: the axis of the suspension, the droppers, the clamp
    std::vector stations { 0.0, mine.reach };
    for( auto const &[ loadOffset, loadForce ] : mine.loads ) { stations.push_back( loadOffset ); }
    std::ranges::sort( stations );
    stations.erase( std::ranges::unique( stations, []( double L, double R ) { return std::abs( L - R ) < 1e-9; } ).begin(), stations.end() );
    std::vector<point2> points;
    for( auto const s : stations ) {
        points.push_back( { Atend ? Length - s : s, rope.height( mine.reach - s ) } );
    }
    if( Atend ) { std::ranges::reverse( points ); }
    for( auto &item : Span.hangers ) {
        if( false == item.on_y ) { continue; }
        for( auto const &point : points ) {
            if( std::abs( point.x - item.x ) < 1e-6 ) { item.length = point.y - Type.y_hanger_drop; }
        }
    }
    ( Atend ? Span.y_end : Span.y_start ) = points;
}

namespace {

double constexpr kVeeStep { 0.05 };

double
vee_clearance( std::vector<double> const &Hangers, double const Center, double const Arm ) {
    auto nearest { std::numeric_limits<double>::infinity() };
    for( auto const hanger : Hangers ) {
        for( auto const clamp : { Center - Arm, Center, Center + Arm } ) { nearest = std::min( nearest, std::abs( hanger - clamp ) ); }
    }
    return nearest;
}

} // namespace

double
vee_center( std::vector<double> const &Hangers, double const Length, double const Arm, double const Near ) {
    auto best { 0.5 * Length };
    auto bestclearance { -1.0 };
    auto const steps { static_cast<int>( 0.5 * Length / kVeeStep ) };
    for( int k = 0; k <= steps; ++k ) {
        for( auto const sign : { 1.0, -1.0 } ) {
            auto const center { 0.5 * Length + sign * k * kVeeStep };
            if( center - Arm < Near || center + Arm > Length - 0.5 ) { continue; }
            auto const clearance { vee_clearance( Hangers, center, Arm ) };
            if( clearance >= kVeeHangerGap ) { return center; }
            if( clearance > bestclearance ) {
                best = center;
                bestclearance = clearance;
            }
        }
    }
    return best;
}


} // namespace catenary
