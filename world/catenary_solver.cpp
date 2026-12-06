#include "world/catenary_solver.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>

namespace catenary {

double network_type::y_length( double const Span ) const {
    for( auto const &entry : y_length_by_span ) {
        if( Span >= entry.first ) { return entry.second; }
    }
    return 0.0;
}

namespace {

struct point_load { double x; double force; };

// cięgno o odcinkowo stałym naciągu poziomym, obciążone ciężarem ciągłym (odcinkowo stałym) i siłami skupionymi.
// wysokości obu końców są dane; reakcja na początku wynika z warunku na różnicę wysokości.
class cable {
public:
    cable( double Length, double Ystart, double Yend ) : m_length( Length ), m_ystart( Ystart ), m_yend( Yend ) {}
    // strefy muszą pokrywać całą długość bez przerw, w kolejności rosnącego x
    void add_zone( double X0, double X1, double Tension, double Weight ) { m_zones.push_back( { X0, X1, Tension, Weight } ); }
    void add_load( double X, double Force ) { m_loads.push_back( { X, Force } ); }
    void solve() {
        std::sort( m_loads.begin(), m_loads.end(), []( point_load const &L, point_load const &R ) { return L.x < R.x; } );
        // punkty podziału: granice stref i siły skupione
        m_nodes.clear();
        m_nodes.push_back( 0.0 );
        for( auto const &zone : m_zones ) { m_nodes.push_back( zone.x1 ); }
        for( auto const &load : m_loads ) { m_nodes.push_back( load.x ); }
        std::sort( m_nodes.begin(), m_nodes.end() );
        m_nodes.erase( std::unique( m_nodes.begin(), m_nodes.end(), []( double L, double R ) { return std::abs( L - R ) < 1e-9; } ), m_nodes.end() );
        // y(L) - y(0) = suma po odcinkach całki (R - W(x)) / H ; W(x) = obciążenie na lewo od x
        // na odcinku bez sił skupionych: W(x) = W0 + w (x - x0)  ->  całka = [ (R - W0) d - w d^2 / 2 ] / H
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
            m_segments.push_back( { x0, x1, zone.tension, zone.weight, loadleft } );
            loadleft += zone.weight * d;
        }
        // dodatnie y w górę, lina opada gdy R - W > 0, stąd znak minus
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

// dane, z których przęsła nie da się policzyć
void checkSpan( network_type const &Type, span_input const &Input ) {
    auto const length { Input.length };
    if( length <= 0.0 ) { throw std::invalid_argument( "span length must be positive" ); }
    if( Input.hanger_gaps.size() < 2 ) { throw std::invalid_argument( "at least one hanger is required" ); }
    if( auto const gapsum { std::accumulate( Input.hanger_gaps.begin(), Input.hanger_gaps.end(), 0.0 ) }; std::abs( gapsum - length ) > 0.01 ) { throw std::invalid_argument( "hanger gaps do not add up to span length" ); }
    if( Type.messenger_tension <= 0.0 ) { throw std::invalid_argument( "messenger tension must be positive" ); }
}

// położenia wieszaków
std::vector<double> hangerPositions( span_input const &Input ) {
    std::vector<double> positions;
    double x { 0.0 };
    for( std::size_t index = 0; index + 1 < Input.hanger_gaps.size(); ++index ) {
        x += Input.hanger_gaps[ index ];
        positions.push_back( x );
    }
    return positions;
}

// obciążenie każdego wieszaka: przewód jezdny po połowie sąsiednich odcinków plus masa wieszaka
std::vector<double> hangerLoads( network_type const &Type, std::vector<double> const &positions, double const length ) {
    auto const count { positions.size() };
    auto const contactweight { Type.contact_mass * Type.contact_count * gravity };
    std::vector<double> loads( count );
    for( std::size_t index = 0; index < count; ++index ) {
        auto const left { index == 0 ? 0.0 : 0.5 * ( positions[ index - 1 ] + positions[ index ] ) };
        auto const right { index + 1 == count ? length : 0.5 * ( positions[ index ] + positions[ index + 1 ] ) };
        loads[ index ] = contactweight * ( right - left ) + Type.hanger_mass * gravity;
    }
    return loads;
}

// strefa podwieszenia Y po obu stronach przęsła
struct YZones {
    double span;
    double ylength;
    double reachStart;
    double reachEnd;
    bool hasStart;
    bool hasEnd;

    bool any() const { return hasStart || hasEnd; }
    bool onStart( double const X ) const { return hasStart && X < reachStart - 1e-9; }
    bool onEnd( double const X ) const { return hasEnd && X > span - reachEnd + 1e-9; }
};

YZones yZones( network_type const &Type, span_input const &Input ) {
    auto const length { Input.length };
    auto ylength { Type.y_length( length ) };
    if( ylength >= length ) { ylength = 0.0; }
    if( Type.y_tension <= 0.0 ) { ylength = 0.0; }
    auto const reachstart { Input.y_at_start ? 0.5 * ylength : 0.0 };
    auto const reachend { Input.y_at_end ? 0.5 * ylength : 0.0 };
    return { length, ylength, reachstart, reachend, reachstart > 0.0, reachend > 0.0 };
}

// siła pionowa przekazywana przez koniec linki Y na linę nośną (połowa linki po jednej stronie podwieszenia)
struct YForces {
    double start { 0.0 };
    double end { 0.0 };
};

double heightAt( std::vector<point2> const &Points, double const X ) {
    for( auto const &point : Points ) {
        if( std::abs( point.x - X ) < 1e-6 ) { return point.y; }
    }
    return 0.0;
}

// przęsło z wieszakami: obciążenia wieszaków, strefy podwieszenia Y i górna lina nośna
class HangerSpan {
public:
    HangerSpan( network_type const &Type, span_input const &Input )
        : type( Type ), length( Input.length ), positions( hangerPositions( Input ) ), loads( hangerLoads( Type, positions, length ) ), zones( yZones( Type, Input ) ),
          yweight( Type.y_mass * gravity ),
          heightstart( Input.height_start >= 0.0 ? Input.height_start : Type.structure_height ),
          heightend( Input.height_end >= 0.0 ? Input.height_end : Type.structure_height ),
          messenger( length, heightstart, heightend ) {}

    span_result solve( double const Samplestep ) {
        span_result result;
        result.y_length = zones.any() ? zones.ylength : 0.0;
        hangMessenger();
        result.y_start = yRope( false );
        result.y_end = yRope( true );
        putYHalves( result );
        putHangers( result );
        putMessenger( result, Samplestep );
        return result;
    }

private:
    YForces yForces() const {
        YForces forces;
        for( std::size_t index = 0; index < positions.size(); ++index ) {
            if( zones.onStart( positions[ index ] ) ) { forces.start += loads[ index ]; }
            if( zones.onEnd( positions[ index ] ) ) { forces.end += loads[ index ]; }
        }
        forces.start += yweight * zones.reachStart;
        forces.end += yweight * zones.reachEnd;
        return forces;
    }

    // górna lina nośna
    void hangMessenger() {
        auto const ropeweight { type.messenger_mass * gravity };
        auto const fullweight { ropeweight * type.messenger_count };
        if( zones.any() ) { addYZones( ropeweight, fullweight ); }
        else {
            messenger.add_zone( 0.0, length, type.messenger_tension, fullweight );
        }
        for( std::size_t index = 0; index < positions.size(); ++index ) {
            if( zones.onStart( positions[ index ] ) || zones.onEnd( positions[ index ] ) ) { continue; }
            messenger.add_load( positions[ index ], loads[ index ] );
        }
        messenger.solve();
    }

    void addYZones( double const ropeweight, double const fullweight ) {
        auto const forces { yForces() };
        auto const reachstart { zones.reachStart };
        auto const reachend { zones.reachEnd };
        // w strefie Y górna lina niesie naciąg pomniejszony o naciąg linki Y, a przy dwóch linach tylko własny ciężar
        auto const zonetension { type.messenger_tension - type.y_tension };
        if( zonetension <= 0.0 ) { throw std::invalid_argument( "Y tension must be lower than messenger tension" ); }
        auto const zoneweight { type.messenger_count > 1 ? ropeweight : fullweight };
        if( zones.hasStart ) { messenger.add_zone( 0.0, reachstart, zonetension, zoneweight ); }
        messenger.add_zone( reachstart, length - reachend, type.messenger_tension, fullweight );
        if( zones.hasEnd ) { messenger.add_zone( length - reachend, length, zonetension, zoneweight ); }
        if( zones.hasStart ) { messenger.add_load( reachstart, forces.start ); }
        if( zones.hasEnd ) { messenger.add_load( length - reachend, forces.end ); }
    }

    // linka Y: liczona od osi podwieszenia (tam styczna pozioma – założenie symetrii z sąsiednim przęsłem) do zacisku
    std::vector<point2> yRope( bool const Atend ) const {
        std::vector<point2> points;
        auto const reach { Atend ? zones.reachEnd : zones.reachStart };
        if( reach <= 0.0 ) { return points; }
        auto const yloads { yLoads( Atend ) };
        // zacisk może leżeć poniżej górnej liny, np. gdy dolna lina jest do niej przypięta od spodu
        auto const junction { messenger.height( Atend ? length - reach : reach ) - type.y_junction_drop };
        // nachylenie w punkcie s: ( ciężar linki na odcinku 0..s + wieszaki na 0..s ) / naciąg ; wysokość liczona wstecz od zacisku
        std::vector stations { 0.0, reach };
        for( auto const &load : yloads ) { stations.push_back( load.x ); }
        std::sort( stations.begin(), stations.end() );
        stations.erase( std::unique( stations.begin(), stations.end(), []( double L, double R ) { return std::abs( L - R ) < 1e-9; } ), stations.end() );
        auto const heights { yHeights( stations, yloads, junction ) };
        for( std::size_t index = 0; index < stations.size(); ++index ) {
            points.push_back( { Atend ? length - stations[ index ] : stations[ index ], heights[ index ] } );
        }
        if( Atend ) { std::reverse( points.begin(), points.end() ); }
        return points;
    }

    // wieszaki linki Y; współrzędna s: odległość od osi podwieszenia w głąb przęsła
    std::vector<point_load> yLoads( bool const Atend ) const {
        std::vector<point_load> yloads;
        for( std::size_t index = 0; index < positions.size(); ++index ) {
            auto const x { positions[ index ] };
            if( Atend ? zones.onEnd( x ) : zones.onStart( x ) ) { yloads.push_back( { Atend ? length - x : x, loads[ index ] } ); }
        }
        std::sort( yloads.begin(), yloads.end(), []( point_load const &L, point_load const &R ) { return L.x < R.x; } );
        return yloads;
    }

    // wysokości linki Y w punktach Stations, liczone wstecz od zacisku
    std::vector<double> yHeights( std::vector<double> const &stations, std::vector<point_load> const &yloads, double const junction ) const {
        std::vector<double> heights( stations.size() );
        heights.back() = junction;
        for( auto index = stations.size() - 1; index > 0; --index ) {
            auto const s0 { stations[ index - 1 ] };
            auto const s1 { stations[ index ] };
            double carried { 0.0 };
            for( auto const &load : yloads ) {
                if( load.x <= s0 + 1e-9 ) { carried += load.force; }
            }
            // całka od s0 do s1 z ( yweight * s + carried ) / T
            auto const rise { ( 0.5 * yweight * ( s1 * s1 - s0 * s0 ) + carried * ( s1 - s0 ) ) / type.y_tension };
            heights[ index - 1 ] = heights[ index ] - rise;
        }
        return heights;
    }

    // połowy linki Y do ewentualnego przeliczenia razem z sąsiednimi przęsłami
    void putYHalves( span_result &result ) const {
        auto const lowerdrop { type.y_junction_drop };
        result.y_half_start.reach = zones.reachStart;
        result.y_half_end.reach = zones.reachEnd;
        if( zones.hasStart ) { result.y_half_start.junction = messenger.height( zones.reachStart ) - lowerdrop; }
        if( zones.hasEnd ) { result.y_half_end.junction = messenger.height( length - zones.reachEnd ) - lowerdrop; }
        for( std::size_t index = 0; index < positions.size(); ++index ) {
            auto const x { positions[ index ] };
            if( zones.onStart( x ) ) { result.y_half_start.loads.emplace_back( x, loads[ index ] ); }
            if( zones.onEnd( x ) ) { result.y_half_end.loads.emplace_back( length - x, loads[ index ] ); }
        }
    }

    // wieszaki
    void putHangers( span_result &result ) const {
        for( auto const x : positions ) {
            hanger item;
            item.x = x;
            if( zones.onStart( x ) ) { item.on_y = true; item.length = heightAt( result.y_start, x ) - type.y_hanger_drop; }
            else if( zones.onEnd( x ) ) { item.on_y = true; item.length = heightAt( result.y_end, x ) - type.y_hanger_drop; }
            else { item.length = messenger.height( x ) - type.messenger_stack; }
            result.hangers.push_back( item );
        }
    }

    // przebieg liny do rysowania: węzły obciążeń i punkty pośrednie co Samplestep
    void putMessenger( span_result &result, double const Samplestep ) const {
        auto nodes { messenger.nodes() };
        auto const step { std::max( 0.1, Samplestep ) };
        {
            double x { step };
            while( x < length ) { nodes.push_back( x ); x += step; }
        }
        std::sort( nodes.begin(), nodes.end() );
        nodes.erase( std::unique( nodes.begin(), nodes.end(), []( double L, double R ) { return std::abs( L - R ) < 1e-6; } ), nodes.end() );
        for( auto const x : nodes ) {
            auto const y { messenger.height( x ) };
            result.messenger.push_back( { x, y } );
            auto const chord { heightstart + ( heightend - heightstart ) * x / length };
            result.sag = std::max( result.sag, chord - y );
        }
    }

    network_type const &type;
    double length;
    std::vector<double> positions;
    std::vector<double> loads;
    YZones zones;
    double yweight;
    double heightstart;
    double heightend;
    cable messenger;
};

} // namespace

span_result solve_span( network_type const &Type, span_input const &Input, double const Samplestep ) {

    checkSpan( Type, Input );
    HangerSpan span { Type, Input };
    return span.solve( Samplestep );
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
    // bez wieszaków przewód jezdny też wisi pod własnym ciężarem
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

void join_y( network_type const &Type, span_result &Span, double const Length, bool const Atend, y_half const &Neighbour ) {

    auto const &mine { Atend ? Span.y_half_end : Span.y_half_start };
    if( mine.reach <= 0.0 || Neighbour.reach <= 0.0 || Type.y_tension <= 0.0 ) { return; }
    // współrzędna u: od zacisku w tym przęśle (0), przez oś podwieszenia (mine.reach), do zacisku w sąsiednim
    auto const total { mine.reach + Neighbour.reach };
    cable rope { total, mine.junction, Neighbour.junction };
    rope.add_zone( 0.0, total, Type.y_tension, Type.y_mass * gravity );
    for( auto const &load : mine.loads ) { rope.add_load( mine.reach - load.first, load.second ); }
    for( auto const &load : Neighbour.loads ) { rope.add_load( mine.reach + load.first, load.second ); }
    rope.solve();
    // punkty linki w tym przęśle: oś podwieszenia, wieszaki, zacisk
    std::vector stations { 0.0, mine.reach };
    for( auto const &load : mine.loads ) { stations.push_back( load.first ); }
    std::sort( stations.begin(), stations.end() );
    stations.erase( std::unique( stations.begin(), stations.end(), []( double L, double R ) { return std::abs( L - R ) < 1e-9; } ), stations.end() );
    std::vector<point2> points;
    for( auto const s : stations ) {
        points.push_back( { Atend ? Length - s : s, rope.height( mine.reach - s ) } );
    }
    if( Atend ) { std::reverse( points.begin(), points.end() ); }
    for( auto &item : Span.hangers ) {
        if( false == item.on_y ) { continue; }
        for( auto const &point : points ) {
            if( std::abs( point.x - item.x ) < 1e-6 ) { item.length = point.y - Type.y_hanger_drop; }
        }
    }
    ( Atend ? Span.y_end : Span.y_start ) = points;
}

} // namespace catenary
