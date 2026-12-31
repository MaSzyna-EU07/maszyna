/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"

#include "world/SunkenTrackBed.h"
#include "world/TrackBedJoint.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <format>
#include <limits>
#include <ranges>

namespace track_bed {

namespace {

std::size_t constexpr pieceSize { 2 * ringSize };
std::size_t constexpr middlePoint { ringSize / 2 };
std::size_t constexpr edgePoint { 1 }; // of the right side; the ring goes from the right foot to the left one

float constexpr cellAlong { 0.4f }; // m, the size of the finer mesh
float constexpr cellRagged { 0.25f }; // along the grooves, for their edges
float constexpr cellAcross { 0.25f };
float constexpr coverLength { 2.f }; // m of a piece of the ground over the rails
std::size_t constexpr coverColumns { 4 }; // the points across it on a side
std::size_t constexpr pieceCovers { 6 }; // the lengths of them a piece of the bed has, 12 m
float constexpr wholeTo { 0.2f }; // how far the edge of the bed is broken up where it's still drawn whole
float constexpr roughness { 0.035f }; // m the surface goes up and down by at most
float constexpr fullRise { 0.04f }; // m, risen by this much or more the surface is fully uneven
float constexpr headGap { 0.003f }; // m the ground stays under the top of a rail it isn't over
float constexpr grooveFloor { 0.040f }; // m under the top of the rail
float constexpr ragged { 0.045f }; // m the edge of a groove has crumbled off by at most
float constexpr raggedFall { 0.3f }; // of it the edge has gone down as well
float constexpr scattered { 0.45f }; // m the stones of a ballast reach past its foot
float constexpr scatterLift { 0.012f }; // m over the ground there
float constexpr grooveTuck { 0.005f }; // m the bottom of the groove goes under the head
float constexpr shoulder { 0.03f }; // m under the top of the rail the ground goes under the field side of the head
float constexpr web { 0.007f }; // half of the web of the rail, which hides the step between the two sides
float constexpr lead { 4.f }; // m from an end the track takes the depth of the one joined there
float constexpr sweptWall { 0.05f }; // m the ground goes down over at the edge of the place of a blade
float constexpr coveredFrom { 0.02f }; // m past the head of a rail of a covered switch the ground begins to come up
float constexpr coveredTo { 0.12f }; // and lies as high as over the rails, clear of the wheels
float constexpr coveredEnd { 0.5f }; // m from the ends of a covered switch the ground between the rails comes up to that of the tracks there
float constexpr coveredClear { 0.12f }; // m from the running edge it does so at
float constexpr yieldFrom { 0.15f }; // m past the axis one strip of a switch begins to go under the other, along the blades
float constexpr yieldTo { 0.28f }; // and has gone
float constexpr sweptLead { 0.4f }; // and at its ends along the track
float constexpr clearLead { 1.f }; // m the ground comes up over past a clear zone
float constexpr sideSlope { 0.05f }; // how fast a strip goes down under the one beside it, m a metre
float constexpr sideDrop { 0.05f }; // m it goes down by at most
float constexpr sideReach { 6.f }; // m, a strip further than this isn't beside any more
// the same under the bed of another track: quickly, as its rails may lie close to the middle, and under the grooves by them
float constexpr neighbourSlope { 0.9f };
float constexpr neighbourLap { 0.1f }; // m, twice how far the two go on over each other past the middle, so there's no gutter between them
float constexpr neighbourDrop { 0.12f };
float constexpr blanketWall { 0.06f }; // m under the top of the rails those of the ground over a switch go down to
float constexpr wallFoot { 0.02f }; // m the walls at the ends of the ground go down under the bed not sunk
float constexpr brokenAt { 0.8f }; // of the way down the side the edge has broken up whole
float constexpr groundReach { 2.f }; // m past the edge of the bed its side meets the ground at the latest, clear of the rails of a track alongside
float constexpr groundNear { 0.6f }; // and at the soonest
float constexpr groundOver { 0.35f }; // m the side goes on along the ground, thinning out
float constexpr groundLift { 0.015f }; // m over it
float constexpr groundSteep { 0.4f }; // how steep the side goes down to a ground lying deeper
float constexpr groundCell { 1.f }; // m along the track between the places the ground is looked for at
std::size_t constexpr groundSamples { 9 }; // across a side
int constexpr groundColumns { 9 }; // of the mesh across it
float constexpr patchDepth { 0.5f }; // how much the depth changes either way with patches at 1

// a wave of the ground: its direction and length (rad/m in x and z), its phase and its part of the whole
struct Wave {
    double x;
    double z;
    double phase;
    double part;
};
// waves of 0.7 to 5 m in directions which don't repeat together
std::array<Wave, 6> constexpr surfaceWaves { {
    { 1.13, 0.61, 0.3, 0.28 },
    { -0.87, 1.71, 1.9, 0.24 },
    { 3.07, -1.33, 4.1, 0.18 },
    { 2.21, 3.89, 2.7, 0.14 },
    { -6.43, 2.57, 5.2, 0.09 },
    { 4.79, 8.11, 0.8, 0.07 } } };
// and of 10 to 30 m, of the patches
std::array<Wave, 3> constexpr patchWaves { {
    { 0.17, 0.13, 0.7, 0.45 },
    { -0.21, 0.31, 2.9, 0.33 },
    { 0.47, 0.38, 4.4, 0.22 } } };

// and of 0.9 to 2.7 m, of the edges of the grooves
std::array<Wave, 3> constexpr raggedWaves { {
    { 5.3, 4.7, 1.1, 0.4 },
    { -3.1, 2.9, 3.6, 0.35 },
    { 1.3, -1.9, 0.2, 0.25 } } };

// and of 0.5 to 1.1 m, of the clods the ground over a blade breaks into
std::array<Wave, 4> constexpr clodWaves { {
    { 7.1, 3.7, 2.2, 0.3 },
    { -4.3, 8.3, 0.6, 0.27 },
    { 11.3, -5.1, 3.9, 0.23 },
    { 2.9, 5.3, 5.0, 0.2 } } };

template <std::size_t Count_>
double sum( std::array<Wave, Count_> const &Waves, double const X, double const Z, double const Shift ) {

    auto result { 0.0 };
    for( auto const &wave : Waves ) {
        result += wave.part * std::sin( X * wave.x + Z * wave.z + wave.phase + Shift );
    }
    return result;
}

// a smooth step from 0 to 1
float eased( float const Value ) {

    auto const value { std::clamp( Value, 0.f, 1.f ) };
    return value * value * ( 3.f - 2.f * value );
}

glm::vec2 plan( glm::vec3 const &Point ) {

    return { Point.x, Point.z };
}

// the points of the middle of a strip, in the plan
std::vector<glm::vec2> middleOf( gfx::vertex_array const &Strip ) {

    std::vector<glm::vec2> points;
    for( std::size_t piece = 0; piece < Strip.size() / pieceSize; ++piece ) {
        auto const *middle { &Strip[ pieceSize * piece + 2 * middlePoint ] };
        if( points.empty() ) {
            points.push_back( plan( middle[ 0 ].position ) );
        }
        points.push_back( plan( middle[ 1 ].position ) );
    }
    return points;
}

// how far to the side of the line the point lies
float sideOf( std::vector<glm::vec2> const &Line, glm::vec2 const &Point ) {

    auto nearest { std::numeric_limits<float>::max() };
    auto side { 0.f };
    for( std::size_t index = 1; index < Line.size(); ++index ) {
        auto const from { Line[ index - 1 ] };
        auto const along { Line[ index ] - from };
        auto const length { glm::dot( along, along ) };
        if( length <= 0.f ) {
            continue;
        }
        // the first and the last part go on straight, for what lies past the ends
        auto const share { std::clamp( glm::dot( Point - from, along ) / length, index == 1 ? -10.f : 0.f, index + 1 == Line.size() ? 10.f : 1.f ) };
        auto const off { Point - ( from + along * share ) };
        if( auto const distance { glm::dot( off, off ) }; distance < nearest ) {
            nearest = distance;
            side = ( off.x * -along.y + off.y * along.x ) / std::sqrt( length );
        }
    }
    return side;
}

// what the ground does at a column of the mesh
enum class Kind {
    slope, // down to the foot of the bed
    open, // the surface
    lip, // and its edge by a groove, crumbled
    field, // against the field side of the head, going under it
    under, // under the head, by the web
    groove, // the bottom of the groove
    swept // where a blade moves
};
struct Column {
    float across; // m from the axis, the right positive
    Kind kind;
    float amount { 1.f }; // of the rise, on the slope
};

// where the ground lies at a station along the track
struct Station {
    std::array<gfx::basic_vertex, ringSize> ring;
    float distance;
    Levels levels;
    // where the side of the bed meets the ground, m past the edge of the bed, of the right side and the left; 0: not known
    std::array<float, 2> meets {};
};

// the marks of a strip added to another one with Append()
void appendMarks( gfx::userdata_array &Marks, gfx::userdata_array const &Added ) {

    if( Added.empty() ) {
        return;
    }
    if( false == Marks.empty() ) {
        Marks.push_back( gfx::vertex_userdata { Marks.back() } );
        Marks.push_back( Added.front() );
    }
    Marks.insert( Marks.end(), Added.begin(), Added.end() );
}

// adds the next two points of a wall under the edge of the ground: from right to left the one at the top and the one at its foot, the other
// way round where it closes the start of the ground, so it faces away from it
void addWall( gfx::vertex_array &Strip, gfx::basic_vertex const &Top, float const Foot, bool const End ) {

    auto low { Top };
    low.position.y = std::min( Top.position.y, Foot );
    // the texture goes on down it
    low.texture.y += ( Top.position.y - low.position.y ) * 0.25f;
    Strip.push_back( End ? Top : low );
    Strip.push_back( End ? low : Top );
}

class Bed {
public:
    Bed( gfx::vertex_array const &Strip, Sinking const &How ) :
        m_how { How } {
        // the edges of the grooves crumble with the unevenness of the ground. a grooved rail has its own
        m_ragged = How.grooveTop - How.grooveBottom > 0.005f ? ragged * std::min( 1.f, 2.f * How.values.rough ) : 0.f;
        m_cell = ( How.grooveTop > 0.f && m_ragged > 0.f ) || How.swept.has_value() ? cellRagged : cellAlong;
        if( How.beside != nullptr ) {
            m_own = middleOf( Strip );
            m_other = middleOf( *How.beside );
            // the end of the path tells which side the other one goes off to
            m_way = sideOf( m_own, m_other.back() ) < 0.f ? -1.f : 1.f;
        }
        else if( false == How.neighbours.empty() ) {
            m_own = middleOf( Strip );
        }
        makeStations( Strip );
        makeColumns();
        if( How.ground ) {
            if( false == m_other.empty() ) {
                auto const &ring { m_stations.back().ring };
                m_rightway = glm::distance( m_other.back(), plan( ring[ edgePoint ].position ) ) < glm::distance( m_other.back(), plan( ring[ ringSize - 1 - edgePoint ].position ) ) ? 1.f : -1.f;
            }
            meetGround();
        }
    }
    Sunk Lay( gfx::vertex_array &Output, std::vector<BedPiece> *Pieces ) const {

        Sunk result;
        auto const width { m_columns.size() };
        std::vector<gfx::basic_vertex> grid;
        gfx::userdata_array marks;
        grid.reserve( width * m_stations.size() );
        marks.reserve( width * m_stations.size() );
        for( auto const &station : m_stations ) {
            for( auto const &column : m_columns ) {
                grid.push_back( placed( station, column ) );
                marks.push_back( { glm::vec4 { -broken( station, column ), 0.f, 0.f, 0.f } } );
            }
        }
        light( grid, width );
        Output.clear();
        // the sides broken up at their foot are drawn apart from the rest
        auto const right { brokenColumns( marks, width, true ) };
        auto const left { brokenColumns( marks, width, false ) };
        auto const cover { static_cast<std::size_t>( std::lround( coverLength / m_cell ) ) };
        auto const strip = [ this, &grid, width, right, left, cover ]( std::size_t const From, std::size_t const To, std::size_t const Step, gfx::vertex_array &Into ) {
            lace( grid, width, { From, To, right, width - 1 - left, Step, thinned( Step, cover ) }, Into ); };
        auto const fringe = [ this, &grid, &marks, width, right, left, cover ]( std::size_t const From, std::size_t const To, std::size_t const Step, gfx::vertex_array &Into, gfx::userdata_array &Marks ) {
            for( auto const &[ first, last ] : { std::pair { std::size_t { 0 }, right }, std::pair { width - 1 - left, width - 1 } } ) {
                if( first == last ) { continue; }
                gfx::vertex_array side;
                gfx::userdata_array marked;
                lace( grid, width, { From, To, first, last, Step, thinned( Step, cover ) }, side, &marks, &marked );
                appendMarks( Marks, marked );
                Append( Into, side );
            } };
        auto const rows { m_stations.size() - 1 };
        std::array<std::size_t, bedLevels> const steps { 1, std::max<std::size_t>( 1, cover / 2 ), 3 * cover };
        auto const step { Pieces != nullptr ? pieceCovers * cover : 1 };
        strip( 0, rows, step, Output );
        wall( grid, width, { 0, rows, m_slopes, width - 1 - m_slopes }, Output );
        fringe( 0, rows, step, result.fringe, result.marks );
        auto const sheets { coverGrids() };
        layCovers( sheets, result.covers );
        if( m_how.swept.has_value() ) { result.pushed = pushedGround(); }
        if( m_how.covered.has_value() ) { layBlankets( result.blankets ); }
        if( Pieces == nullptr ) {
            return result;
        }
        layCover( sheets, 0, rows, step, result.cover );
        for( std::size_t first = 0; first < rows; first += pieceCovers * cover ) {
            auto const last { std::min( first + pieceCovers * cover, rows ) };
            BedPiece piece { .from = m_stations[ first ].distance, .to = m_stations[ last ].distance };
            auto const &start { m_stations[ first ].ring[ middlePoint ].position };
            auto const &end { m_stations[ last ].ring[ middlePoint ].position };
            piece.middle = 0.5f * ( start + end );
            piece.radius = 0.5f * ( piece.to - piece.from ) + groundReach;
            for( std::size_t level = 0; level < bedLevels; ++level ) {
                auto &laid { piece.levels[ level ] };
                strip( first, last, steps[ level ], laid.strip );
                wall( grid, width, { first, last, m_slopes, width - 1 - m_slopes }, laid.strip );
                fringe( first, last, steps[ level ], laid.fringe, laid.marks );
                if( level > 0 ) {
                    layCover( sheets, first, last, steps[ level ], laid.cover );
                }
            }
            Pieces->push_back( std::move( piece ) );
        }
        return result;
    }

private:
    // the part of the grid laced into a strip: its rows and columns, the last ones too
    struct Part {
        std::size_t from;
        std::size_t to;
        std::size_t first;
        std::size_t last;
        std::size_t step { 1 }; // every which row of it, with the first and the last one
        int thin { 0 }; // 1: without every other column where the ground is one, 2: without any the shape of the section can do without
    };
    // how many columns of a side go apart from the rest, from its foot to the column where hardly anything of the ground is gone yet, which
    // is drawn whole: none of a side not broken
    std::size_t brokenColumns( gfx::userdata_array const &Marks, std::size_t const Width, bool const Right ) const {

        auto const least = [ this, &Marks, Width, Right ]( std::size_t const Column ) {
            auto found { 0.f };
            for( std::size_t row = 0; row < m_stations.size(); ++row ) {
                found = std::min( found, Marks[ row * Width + ( Right ? Column : Width - 1 - Column ) ].data.x );
            }
            return found; };
        std::size_t column { 0 };
        while( column < m_slopes && least( column ) < -wholeTo ) { ++column; }
        return column;
    }
    void makeStations( gfx::vertex_array const &Strip ) {

        auto const pieces { Strip.size() / pieceSize };
        std::vector<float> lengths( pieces );
        for( std::size_t piece = 0; piece < pieces; ++piece ) {
            auto const *middle { &Strip[ pieceSize * piece + 2 * middlePoint ] };
            lengths[ piece ] = glm::distance( middle[ 0 ].position, middle[ 1 ].position );
            m_length += lengths[ piece ];
        }
        auto passed { 0.f };
        for( std::size_t piece = 0; piece < pieces; ++piece ) {
            auto const *ring { &Strip[ pieceSize * piece ] };
            auto const steps { std::max( 1, static_cast<int>( std::ceil( lengths[ piece ] / m_cell ) ) ) };
            // each piece begins where the one before ended; the texture may start over there, so it has a station of its own
            for( int step = 0; step <= steps; ++step ) {
                auto const share { static_cast<float>( step ) / static_cast<float>( steps ) };
                Station station {};
                for( std::size_t point = 0; point < ringSize; ++point ) {
                    station.ring[ point ] = between( ring[ 2 * point ], ring[ 2 * point + 1 ], share );
                }
                station.distance = passed + share * lengths[ piece ];
                station.levels = levelsAt( station );
                m_stations.push_back( station );
            }
            passed += lengths[ piece ];
        }
    }
    // the columns between two places across, no further apart than a cell, with the Last one or up to it
    static void addCells( std::vector<Column> &Side, float const From, float const To, Kind const What, bool const Last ) {

        auto const count { std::max( 1, static_cast<int>( std::ceil( std::abs( To - From ) / cellAcross ) ) ) };
        for( int cell = 0; cell < count + ( Last ? 1 : 0 ); ++cell ) {
            auto const share { static_cast<float>( cell ) / static_cast<float>( count ) };
            Side.push_back( { std::lerp( From, To, share ), What, What == Kind::slope ? share : 1.f } );
        }
    }
    void makeColumns() {

        auto const &ring { m_stations.front().ring };
        auto const half { 0.5f * m_how.gauge };
        auto const field { half + m_how.head };
        auto const middle { half + 0.5f * m_how.head };
        auto const edge { glm::distance( ring[ edgePoint ].position, ring[ middlePoint ].position ) };
        auto const foot { edge + glm::distance( ring[ 0 ].position, ring[ edgePoint ].position ) };
        std::vector<Column> side;
        auto const cells = [ &side ]( float const From, float const To, Kind const What, bool const Last ) { addCells( side, From, To, What, Last ); };
        if( m_how.ground ) {
            for( int cell = 0; cell < groundColumns; ++cell ) {
                auto const share { static_cast<float>( cell ) / static_cast<float>( groundColumns ) };
                side.push_back( { std::lerp( foot, edge, share ), Kind::slope, share } );
            }
        }
        else {
            cells( foot, edge, Kind::slope, false );
        }
        m_slopes = side.size();
        auto const outer { std::min( edge, field + 0.004f ) };
        if( auto const covered { field + coveredTo }; m_how.covered.has_value() && covered < edge - 0.05f ) {
            cells( edge, covered, Kind::open, false );
            cells( covered, outer, Kind::open, true );
        }
        else {
            cells( edge, outer, Kind::open, true );
        }
        side.push_back( { std::min( outer, field - 0.0005f ), Kind::field } );
        side.push_back( { std::min( outer, middle + web ), Kind::under } );
        side.push_back( { std::min( outer, middle - web ), Kind::groove } );
        if( m_how.grooveTop > 0.f ) {
            side.push_back( { half + grooveTuck, Kind::groove } );
            side.push_back( { half - m_how.grooveBottom, Kind::groove } );
            m_inner = half - m_how.grooveTop;
        }
        else {
            m_inner = half - 0.01f;
        }
        m_outer = outer;
        auto const outside { side };
        if( m_how.swept.has_value() && false == m_other.empty() ) {
            // over the place of the other blade, which the strip of the other path has
            cells( m_inner, yieldTo, Kind::open, true );
            side.push_back( { yieldFrom, Kind::open } );
        }
        else {
            cells( m_inner, 0.f, Kind::open, false );
        }
        if( m_how.grooveTop > 0.f ) { side[ outside.size() ].kind = Kind::lip; }
        auto bladed { outside };
        if( m_how.swept.has_value() ) {
            // the place of a blade beside the stock rail, and the rest of the way to the axis
            auto const width { m_how.swept->width };
            bladed.back().kind = Kind::swept; // by the web of the rail
            for( auto const across : { half - 0.01f, half - 0.5f * width, half - width } ) {
                bladed.push_back( { across, Kind::swept } );
            }
            m_bladed = std::max( 0.f, half - width - sweptWall );
            std::swap( side, bladed );
            cells( m_bladed, 0.f, Kind::open, false );
            std::swap( side, bladed );
        }
        auto const &right { m_how.swept.has_value() && m_how.swept->side > 0.f ? bladed : side };
        auto const &left { m_how.swept.has_value() && m_how.swept->side < 0.f ? bladed : side };
        m_columns = right;
        m_columns.push_back( { 0.f, Kind::open } );
        for( auto const &column : left | std::views::reverse ) {
            m_columns.push_back( { -column.across, column.kind, column.amount } );
        }
        keepColumns();
    }
    // which columns a strip thinned out keeps
    void keepColumns() {

        using enum Kind;
        // the columns the shape of the section can't do without: where one kind of ground goes over into another, the middle, and
        // two by the foot of a side, where it goes down
        for( std::size_t index = 0; index < m_columns.size(); ++index ) {
            auto const kind { m_columns[ index ].kind };
            auto const inside { index > 0 && index + 1 < m_columns.size() && m_columns[ index - 1 ].kind == kind && m_columns[ index + 1 ].kind == kind };
            auto const fromfoot { std::min( index, m_columns.size() - 1 - index ) };
            auto const down { kind == slope && ( fromfoot == 1 || fromfoot == 3 ) };
            if( kind != under && ( false == inside || down || m_columns[ index ].across == 0.f ) ) {
                m_kept.push_back( 2 );
            }
            else {
                m_kept.push_back( kind != under && fromfoot % 2 == 1 ? 1 : 0 );
            }
        }
    }
    Levels levelsAt( Station const &Place ) const {

        auto const &values { m_how.values };
        auto const point { m_how.origin + glm::dvec3 { Place.ring[ middlePoint ].position } };
        auto levels { LevelsOf( values, m_how.room ) };
        if( values.patches > 0.f ) {
            auto const change = [ &values, &point ]( double const Shift ) {
                return values.patches * patchDepth * static_cast<float>( std::clamp( 1.4 * sum( patchWaves, point.x, point.z, Shift ), -1.0, 1.0 ) ); };
            // a side which isn't sunk stays so
            auto const moved = [ &change ]( float const Value, double const Shift ) {
                return Value > 0.f ? std::clamp( Value + change( Shift ), 0.f, mostSunken ) : 0.f; };
            levels = LevelsOf( { moved( values.between, 0.0 ), moved( values.left, 1.7 ), moved( values.right, 3.9 ) }, m_how.room );
            if( m_how.grooveTop <= 0.f ) {
                auto const least { m_how.room * ( 1.f - mostUngrooved ) };
                levels = { std::max( levels.between, least ), std::max( levels.left, least ), std::max( levels.right, least ) };
            }
        }
        auto const own { LevelsOf( values, m_how.room ) };
        auto const reach { std::max( 0.01f, std::min( lead, 0.5f * m_length ) ) };
        for( int end = 0; end < 2; ++end ) {
            auto const &other { m_how.joined[ end ] };
            if( false == other.has_value() ) {
                continue;
            }
            // the less sunk of the two at the joint, so both come to the same there
            auto const share { eased( ( end == 0 ? Place.distance : m_length - Place.distance ) / reach ) };
            auto const met = [ share, this ]( float const Level, float const Own, float const Other ) {
                return std::lerp( std::min( std::max( Own, Other ), m_how.room ), Level, share ); };
            levels = { met( levels.between, own.between, other->between ), met( levels.left, own.left, other->left ), met( levels.right, own.right, other->right ) };
        }
        auto share { 1.f };
        for( auto const &zone : m_how.clear ) {
            share = std::min( share, eased( std::max( zone.from - Place.distance, Place.distance - zone.to ) / clearLead ) );
        }
        return { std::lerp( m_how.room, levels.between, share ), std::lerp( m_how.room, levels.left, share ), std::lerp( m_how.room, levels.right, share ) };
    }
    // the bed without its sinking at a place across, and its share of the way from the axis to the edge or from there to the foot
    static gfx::basic_vertex base( Station const &Place, float const Across ) {

        auto const right { Across >= 0.f };
        auto const &middle { Place.ring[ middlePoint ] };
        auto const &edge { Place.ring[ right ? edgePoint : ringSize - 1 - edgePoint ] };
        auto const &foot { Place.ring[ right ? 0 : ringSize - 1 ] };
        auto const reach { glm::distance( middle.position, edge.position ) };
        auto const across { std::abs( Across ) };
        if( across <= reach ) {
            return between( middle, edge, reach > 0.f ? across / reach : 0.f );
        }
        auto const rest { glm::distance( edge.position, foot.position ) };
        return between( edge, foot, rest > 0.f ? std::min( 1.f, ( across - reach ) / rest ) : 0.f );
    }
    float levelOf( Station const &Place, float const Across ) const {

        auto const half { 0.5f * ( m_how.gauge + m_how.head ) };
        if( Across > half ) { return Place.levels.right; }
        return Across < -half ? Place.levels.left : Place.levels.between;
    }
    // how high over the top of the rails the surface lies at the place, with its unevenness
    float surfaceAt( Station const &Place, glm::vec3 const &Point, float const Level ) const {

        auto const rise { m_how.room - Level };
        auto const amplitude { roughness * m_how.values.rough * std::clamp( rise / fullRise, 0.f, 1.f ) * endShare( Place ) };
        auto const found { static_cast<float>( sum( surfaceWaves, m_how.origin.x + Point.x, m_how.origin.z + Point.z, 0.0 ) ) };
        // under the heads the ground stays clear of them, over them it's free
        auto const most { m_how.grooveTop > 0.f ? 3.f * std::max( 0.f, -Level ) - headGap : -( 1.f - mostUngrooved ) * m_how.room };
        return std::min( -Level + amplitude * found, std::max( most, -m_how.room ) );
    }
    // the same at the edge of the bed, the side of a covered switch lying as high as the ground over its rails
    float edgeSurface( Station const &Place, glm::vec3 const &Edge, float const Across ) const {

        auto const surface { surfaceAt( Place, Edge, levelOf( Place, Across ) ) };
        return m_how.covered.has_value() ? std::lerp( surface, coveredAt( Place, Edge, Across ), coveredShare( Place, Across ) ) : surface;
    }
    float endShare( Station const &Place ) const {

        return std::clamp( std::min( Place.distance, m_length - Place.distance ), 0.f, 1.f );
    }
    float topAt( Station const &Place, float const Across ) const {

        auto const reach { std::max( 0.01f, glm::distance( Place.ring[ edgePoint ].position, Place.ring[ middlePoint ].position ) ) };
        auto const &right { Place.ring[ edgePoint ].position };
        auto const &left { Place.ring[ ringSize - 1 - edgePoint ].position };
        return std::lerp( left.y, right.y, 0.5f + 0.5f * std::clamp( Across / reach, -1.f, 1.f ) ) + m_how.room;
    }
    // how high over the plane of the tops of the rails the column lies: at the surface of the ground there, or under it by the rails.
    // Across: its place with the edge of the groove crumbled
    float heightOf( Station const &Place, Column const &Where, float const Surface, float const Across, float const Level ) const {

        switch( Where.kind ) {
        using enum Kind;
        case lip:
            return Surface - raggedFall * std::abs( Where.across - Across ) * std::clamp( ( m_how.room - Level ) / fullRise, 0.f, 1.f );
        case field:
            return std::min( Surface, -headGap );
        case under:
            return std::min( Surface, -shoulder );
        case groove:
            return std::min( Surface, -grooveFloor );
        case swept:
            return std::lerp( Surface, std::min( Surface, -m_how.room ), sweptShare( Place ) );
        default:
            return Surface;
        }
    }
    gfx::basic_vertex placed( Station const &Place, Column const &Where ) const {

        auto const across { crumbled( Place, Where ) };
        auto vertex { base( Place, across ) };
        auto const level { levelOf( Place, Where.across ) };
        if( Where.kind == Kind::slope ) {
            auto const edge { base( Place, std::copysign( glm::distance( Place.ring[ edgePoint ].position, Place.ring[ middlePoint ].position ), Where.across ) ) };
            auto const rise { edgeSurface( Place, edge.position, Where.across ) + m_how.room };
            // sunk, the side goes on nearly level and drops at its very end, so its edge breaks up over the ground a little under it
            // rather than being cut off by it in a line
            auto const out { 1.f - Where.amount };
            auto const level_side { 1.f - out * out * out * out * out * out };
            auto const top { edge.position.y + rise };
            auto const foot { Place.ring[ Where.across >= 0.f ? 0 : ringSize - 1 ].position.y };
            auto const share { sunkShare( level ) };
            vertex.position.y = std::lerp( vertex.position.y + Where.amount * rise, std::lerp( foot, top, level_side ), share );
            if( auto const meets { Place.meets[ Where.across >= 0.f ? 0 : 1 ] }; meets > 0.f ) {
                auto const aside { besideEdge( Place, Where.across >= 0.f, out * ( meets + groundOver ) ) };
                vertex.texture = glm::mix( vertex.texture, aside.texture, share );
                auto place { aside.position };
                place.y = sideHeight( Place, Where.across >= 0.f, out * ( meets + groundOver ), top );
                vertex.position = glm::mix( vertex.position, place, share );
            }
        }
        else {
            // the plane of the tops of the rails, over the edges of the bed: its middle lies a centimetre higher
            auto const top { topAt( Place, Where.across ) };
            auto surface { surfaceAt( Place, vertex.position, level ) };
            if( auto const comes { coveredShare( Place, Where.across ) }; comes > 0.f ) {
                surface = std::lerp( surface, coveredAt( Place, vertex.position, Where.across ), comes );
            }
            auto const height { heightOf( Place, Where, surface, across, level ) };
            vertex.position.y = top + height;
            if( Where.kind == Kind::groove || Where.kind == Kind::swept ) {
                // the texture goes on down the wall rather than being stretched over it
                vertex.texture = base( Place, across + std::copysign( surface - height, across ) ).texture;
            }
        }
        vertex.position.y -= Where.amount * sideways( plan( vertex.position ) ) + underOthers( plan( vertex.position ) );
        if( auto const yields { yielding( Place, Where.across ) }; yields > 0.f ) {
            // under the bed of the other path
            auto const under { Place.ring[ Where.across >= 0.f ? edgePoint : ringSize - 1 - edgePoint ].position.y - 0.02f };
            vertex.position.y = std::lerp( vertex.position.y, std::min( vertex.position.y, under ), yields );
        }
        return vertex;
    }
    // the place across of the column at the station: that of the edge of a groove goes off the rail by as much as it has crumbled, so the
    // wheels never have less room than the groove gives them
    float crumbled( Station const &Place, Column const &Where ) const {

        auto const across { std::abs( Where.across ) };
        auto const half { 0.5f * m_how.gauge };
        auto const wall { Where.kind == Kind::groove && across < half - 0.02f };
        if( m_ragged <= 0.f || ( Where.kind != Kind::lip && false == wall ) ) {
            return Where.across;
        }
        auto const point { m_how.origin + glm::dvec3 { base( Place, std::copysign( half, Where.across ) ).position } };
        auto const wave { std::clamp( 1.5 * sum( raggedWaves, point.x, point.z, Where.across > 0.f ? 0.0 : 2.3 ), -1.0, 1.0 ) };
        auto const off { m_ragged * ( 0.5f + 0.5f * static_cast<float>( wave ) ) * ( wall ? 0.7f : 1.f ) };
        return std::copysign( std::max( 0.f, across - off ), Where.across );
    }
    // along the blades the two strips of a switch lie over each other, and each has the place of one blade: past its axis, on the side of the
    // other path, a strip goes under the other one, which would be covered by it there. 1: gone under
    float yielding( Station const &Place, float const Across ) const {

        if( m_other.empty() || false == m_how.swept.has_value() || Across * m_how.swept->side >= 0.f ) {
            return 0.f;
        }
        return sweptShare( Place ) * eased( ( std::abs( Across ) - yieldFrom ) / ( yieldTo - yieldFrom ) );
    }
    // whether a blade moves at the station, led in at the ends of its place
    float sweptShare( Station const &Place ) const {

        if( false == m_how.swept.has_value() ) {
            return 0.f;
        }
        return 1.f - eased( std::max( m_how.swept->from - Place.distance, Place.distance - m_how.swept->to ) / sweptLead );
    }
    // how much of the edge has broken up: all of it at the foot, where the side is sunk
    float broken( Station const &Place, Column const &Where ) const {

        if( Where.kind != Kind::slope ) {
            return 0.f;
        }
        if( auto const yields { yielding( Place, Where.across ) }; yields > 0.f && Where.amount < 1.f ) {
            return std::max( yields, 1.f - Where.amount );
        }
        auto const share { sunkShare( levelOf( Place, Where.across ) ) };
        if( auto const meets { Place.meets[ Where.across >= 0.f ? 0 : 1 ] }; meets > 0.f ) {
            // about where it meets the ground, half a metre before it and what's left past it
            auto const off { ( 1.f - Where.amount ) * ( meets + groundOver ) };
            return std::clamp( ( off - meets + 0.5f ) / ( 0.5f + groundOver ), 0.f, 1.f ) * share;
        }
        return eased( ( 1.f - Where.amount ) / brokenAt ) * share;
    }
    // the place on the plane of the bed the distance past its edge, going on as the bed does
    static gfx::basic_vertex besideEdge( Station const &Place, bool const Right, float const Distance ) {

        auto const &middle { Place.ring[ middlePoint ] };
        auto vertex { Place.ring[ Right ? edgePoint : ringSize - 1 - edgePoint ] };
        auto const reach { std::max( 0.01f, glm::distance( plan( middle.position ), plan( vertex.position ) ) ) };
        auto const share { Distance / reach };
        vertex.texture += ( vertex.texture - middle.texture ) * share;
        vertex.position.x += ( vertex.position.x - middle.position.x ) * share;
        vertex.position.z += ( vertex.position.z - middle.position.z ) * share;
        return vertex;
    }
    // the height of the side at the distance past the edge of the bed, which lies at Top: level from the edge, then to where it meets the
    // ground, and along it from there. never under it
    float sideHeight( Station const &Place, bool const Right, float const Distance, float const Top ) const {

        auto const meets { Place.meets[ Right ? 0 : 1 ] };
        auto const here { m_how.ground( besideEdge( Place, Right, Distance ).position ) };
        if( Distance >= meets && here.has_value() ) {
            return *here + groundLift;
        }
        auto const met { m_how.ground( besideEdge( Place, Right, meets ).position ).value_or( Top - groundLift ) + groundLift };
        auto const height { std::lerp( Top, met, eased( Distance / meets ) ) };
        return here.has_value() ? std::max( height, *here + groundLift ) : height;
    }
    // where the side of the station meets the ground: the nearest place it comes up to the level of the edge again, else as far off as it takes
    // to go down to it without being steep. none where the ground isn't known
    std::optional<float> meeting( Station const &Place, bool const Right ) const {

        auto const &edge { Place.ring[ Right ? edgePoint : ringSize - 1 - edgePoint ].position };
        auto const &foot { Place.ring[ Right ? 0 : ringSize - 1 ].position };
        auto const width { std::clamp( glm::distance( plan( edge ), plan( foot ) ), groundNear, groundReach ) };
        auto const reach { glm::distance( Place.ring[ edgePoint ].position, Place.ring[ middlePoint ].position ) };
        auto const top { edge.y + edgeSurface( Place, edge, Right ? reach : -reach ) + m_how.room };
        // towards the other path of a switch no further than the bed itself
        auto const way { Right ? 1.f : -1.f };
        auto const most { false == m_other.empty() && way == m_rightway ? width : groundReach };
        std::optional<float> lowest;
        for( std::size_t sample = 0; sample < groundSamples; ++sample ) {
            auto const distance { std::lerp( groundNear, most, static_cast<float>( sample ) / static_cast<float>( groundSamples - 1 ) ) };
            auto const ground { m_how.ground( besideEdge( Place, Right, distance ).position ) };
            if( false == ground.has_value() ) {
                continue;
            }
            if( *ground >= top - 0.02f - 0.03f * distance ) {
                return distance;
            }
            lowest = std::min( lowest.value_or( *ground ), *ground );
        }
        if( false == lowest.has_value() ) {
            return std::nullopt;
        }
        return std::clamp( ( top - *lowest ) / groundSteep, std::min( width, most ), most );
    }
    // where a side meets the ground: the distances along the track, a metre apart, and where it meets at each. none when that's unknown
    // somewhere along it
    std::vector<std::pair<float, float>> meetingsAlong( bool const Right ) const {

        std::vector<std::pair<float, float>> found;
        for( auto const &station : m_stations ) {
            if( false == found.empty() && station.distance - found.back().first < groundCell && &station != &m_stations.back() ) {
                continue;
            }
            auto const meets { meeting( station, Right ) };
            if( false == meets.has_value() ) {
                return {};
            }
            found.emplace_back( station.distance, *meets );
        }
        return found;
    }
    // the places found evened out along the track. at the ends of the track as found, so the tracks joined there come to the same
    static std::vector<std::pair<float, float>> evenedOut( std::vector<std::pair<float, float>> const &Found ) {

        auto evened { Found };
        for( std::size_t index = 0; index < Found.size(); ++index ) {
            auto const reach { std::min( { index, Found.size() - 1 - index, std::size_t { 2 } } ) };
            auto total { 0.f };
            for( auto beside_it = index - reach; beside_it <= index + reach; ++beside_it ) { total += Found[ beside_it ].second; }
            evened[ index ].second = total / static_cast<float>( 2 * reach + 1 );
        }
        return evened;
    }
    // finds where the sides of the stations meet the ground
    void meetGround() {

        for( std::size_t side = 0; side < 2; ++side ) {
            auto const evened { evenedOut( meetingsAlong( side == 0 ) ) };
            if( evened.empty() ) {
                // unknown somewhere along the side: it keeps to its own foot
                continue;
            }
            std::size_t next { 1 };
            for( auto &station : m_stations ) {
                while( next + 1 < evened.size() && evened[ next ].first < station.distance ) { ++next; }
                if( evened.size() == 1 ) {
                    station.meets[ side ] = evened.front().second;
                    continue;
                }
                auto const &[ from, metfrom ] { evened[ next - 1 ] };
                auto const &[ to, metto ] { evened[ next ] };
                auto const share { std::clamp( ( station.distance - from ) / std::max( 1e-4f, to - from ), 0.f, 1.f ) };
                station.meets[ side ] = std::lerp( metfrom, metto, share );
            }
        }
    }
    // how much of a side is that of a sunk track rather than of a ballast: none where it isn't sunk, nor of a paving
    float sunkShare( float const Level ) const {

        return std::clamp( ( m_how.room - Level ) / fullRise, 0.f, 1.f ) * std::min( 1.f, 2.f * m_how.values.rough );
    }
    // how far the strip is let down at a place under the one beside it
    float sideways( glm::vec2 const &Point ) const {

        if( m_other.empty() ) {
            return 0.f;
        }
        auto const own { m_way * sideOf( m_own, Point ) }; // towards the other path
        auto const other { -m_way * sideOf( m_other, Point ) }; // from the other path towards this one
        return std::abs( other ) > sideReach ? 0.f : std::clamp( sideSlope * 0.5f * ( own - other ), 0.f, sideDrop );
    }
    // and under the beds of the other tracks leaving the switch this one leaves
    float underOthers( glm::vec2 const &Point ) const {

        auto drop { 0.f };
        for( auto const &line : m_how.neighbours ) {
            auto const past { std::abs( sideOf( m_own, Point ) ) - std::abs( sideOf( line, Point ) ) };
            drop = std::max( drop, std::clamp( neighbourSlope * ( past - neighbourLap ), 0.f, neighbourDrop ) );
        }
        return drop;
    }
    // the ends of the strip closed by walls down to the bed, for where what's joined there lies lower, as after wheels
    void wall( std::vector<gfx::basic_vertex> const &Grid, std::size_t const Width, Part const &Which, gfx::vertex_array &Output ) const {

        for( auto const row : { Which.from, Which.to } ) {
            if( auto const atend { row + 1 == m_stations.size() }; row == 0 || atend ) {
                closeRow( Grid, Width, Which, row, atend, Output );
            }
        }
    }
    void closeRow( std::vector<gfx::basic_vertex> const &Grid, std::size_t const Width, Part const &Which, std::size_t const Row, bool const End, gfx::vertex_array &Output ) const {

        auto const &ring { m_stations[ Row ].ring };
        auto const foot { std::min( ring[ edgePoint ].position.y, ring[ ringSize - 1 - edgePoint ].position.y ) - wallFoot };
        gfx::vertex_array strip;
        for( auto column = Which.first; column <= Which.last; ++column ) {
            addWall( strip, Grid[ Row * Width + column ], foot, End );
        }
        Append( Output, strip );
    }
    // the normals of the surface, led into those of the bed at the ends of the strip, where it meets other tracks
    void light( std::vector<gfx::basic_vertex> &Grid, std::size_t const Width ) const {

        auto const rows { m_stations.size() };
        std::vector<glm::vec3> normals( Grid.size() );
        for( std::size_t row = 0; row < rows; ++row ) {
            // a station laid twice, at the joint of two pieces, takes the rows around both
            auto before { row > 0 ? row - 1 : row };
            auto after { row + 1 < rows ? row + 1 : row };
            if( before > 0 && m_stations[ row ].distance - m_stations[ before ].distance < 1e-4f ) { --before; }
            if( after + 1 < rows && m_stations[ after ].distance - m_stations[ row ].distance < 1e-4f ) { ++after; }
            for( std::size_t column = 0; column < Width; ++column ) {
                auto const &here { Grid[ row * Width + column ] };
                auto const along { Grid[ after * Width + column ].position - Grid[ before * Width + column ].position };
                auto const across { Grid[ row * Width + std::min( column + 1, Width - 1 ) ].position - Grid[ row * Width + ( column > 0 ? column - 1 : 0 ) ].position };
                auto normal { glm::cross( along, across ) };
                if( normal.y < 0.f ) { normal = -normal; }
                auto const length { glm::length( normal ) };
                normals[ row * Width + column ] = length > 1e-9f ? normal / length : here.normal;
            }
        }
        for( std::size_t row = 0; row < rows; ++row ) {
            auto const share { endShare( m_stations[ row ] ) };
            for( std::size_t column = 0; column < Width; ++column ) {
                auto const index { row * Width + column };
                auto &normal { Grid[ index ].normal };
                normal = glm::normalize( glm::mix( normal, normals[ index ], share ) );
            }
        }
    }
    // the part of the grid as a triangle strip, added to Output
    void lace( std::vector<gfx::basic_vertex> const &Grid, std::size_t const Width, Part const &Which, gfx::vertex_array &Output,
               gfx::userdata_array const *Marks = nullptr, gfx::userdata_array *Marked = nullptr ) const {

        auto const put = [ &Grid, &Output, Marks, Marked ]( std::size_t const Index ) {
            Output.push_back( Grid[ Index ] );
            if( Marks != nullptr ) { Marked->push_back( ( *Marks )[ Index ] ); }
        };
        auto last { std::numeric_limits<std::size_t>::max() };
        for( auto row = Which.from; row < Which.to; ) {
            if( doubled( row ) ) {
                ++row;
                continue;
            }
            // to the next row wanted, but never over one laid twice, at which the texture may start over
            auto next { row + 1 };
            while( next < Which.to && ( next - Which.from ) % Which.step != 0 && false == doubled( next ) ) { ++next; }
            auto const first { row * Width };
            if( last != std::numeric_limits<std::size_t>::max() ) {
                // triangles of no area lead the strip over to the next row
                put( last );
                put( first + Which.first );
            }
            for( auto column = Which.first; column <= Which.last; ++column ) {
                if( column != Which.first && column != Which.last && Which.thin > ( Width == m_columns.size() ? m_kept[ column ] : 1 ) ) { continue; }
                put( first + column );
                put( next * Width + column );
            }
            last = next * Width + Which.last;
            row = next;
        }
    }
    // how thin a strip with every Step row is, Cover: the rows of a piece of the ground over the rails
    static int thinned( std::size_t const Step, std::size_t const Cover ) {

        if( Step == 1 ) {
            return 0;
        }
        return Step > Cover ? 2 : 1;
    }
    // whether the row lies at the place of the next one
    bool doubled( std::size_t const Row ) const {

        return Row + 1 < m_stations.size() && m_stations[ Row + 1 ].distance - m_stations[ Row ].distance < 1e-5f;
    }
    // m between the axes of the two paths of a switch at the station
    float apart( Station const &Place ) const {

        return m_other.empty() ? 0.f : std::abs( sideOf( m_other, plan( Place.ring[ middlePoint ].position ) ) );
    }
    // how high over the top of the rails the ground of a covered switch lies there, its rails under it
    float coveredAt( Station const &Place, glm::vec3 const &Point, float const Across ) const {

        auto const levels { LevelsOf( *m_how.covered, m_how.room ) };
        auto const half { 0.5f * ( m_how.gauge + m_how.head ) };
        auto const beside { Across > 0.f ? levels.right : levels.left };
        auto level { std::abs( Across ) <= half ? levels.between : beside };
        // at the ends as the tracks joined there have it, where they lie shallower
        for( int end = 0; end < 2; ++end ) {
            if( auto const &other { m_how.joined[ end ] }; other.has_value() ) {
                auto const share { eased( ( end == 0 ? Place.distance : m_length - Place.distance ) / lead ) };
                level = std::lerp( std::max( level, other->between ), level, share );
            }
        }
        auto const found { static_cast<float>( sum( surfaceWaves, m_how.origin.x + Point.x, m_how.origin.z + Point.z, 0.0 ) ) };
        // never under the tops of the rails by the thickness of a leaf: it either covers them or it isn't there
        return std::max( -level + roughness * m_how.values.rough * endShare( Place ) * found, m_how.values.between < m_how.covered->between ? -m_how.room : -level );
    }
    // how much the ground left by the wheels has come up to that at the place: past the rails, and between them at the ends
    float coveredShare( Station const &Place, float const Across ) const {

        if( false == m_how.covered.has_value() ) {
            return 0.f;
        }
        auto const half { 0.5f * m_how.gauge };
        auto const field { half + m_how.head };
        if( auto const across { std::abs( Across ) }; across >= half - coveredClear ) {
            auto share { std::clamp( ( across - field - coveredFrom ) / ( coveredTo - coveredFrom ), 0.f, 1.f ) };
            if( m_how.swept.has_value() && Across * m_how.swept->side < 0.f ) {
                // towards the other path only where it has gone off far enough
                share *= std::clamp( ( 0.5f * apart( Place ) - field - coveredTo ) / 0.2f, 0.f, 1.f );
            }
            return share;
        }
        return 1.f - eased( std::min( Place.distance, m_length - Place.distance ) / coveredEnd );
    }
    void layBlankets( std::vector<Blanket> &Blankets ) const {

        auto const side { m_how.swept.has_value() ? m_how.swept->side : 1.f };
        auto const half { 0.5f * m_how.gauge };
        auto const field { half + m_how.head };
        auto const away { field + coveredTo };
        auto const cells { static_cast<std::size_t>( std::lround( coverLength / m_cell ) ) };
        for( std::size_t first = 0; first + 1 < m_stations.size(); first += cells ) {
            auto const last { std::min( first + cells, m_stations.size() - 1 ) };
            Blanket piece;
            piece.side = side;
            piece.from = m_stations[ first ].distance;
            piece.to = m_stations[ last ].distance;
            for( auto index = first; index <= last; ++index ) {
                auto const &station { m_stations[ index ] };
                // to the middle between the paths, a little over it, or to the far side of its own rails
                auto const inner { m_other.empty() ? -away : -std::min( 0.5f * apart( station ) + 0.01f, away ) };
                std::array<float, Blanket::columns> const across {
                    away, field + 0.05f, field, half + 0.035f, half, half - 0.04f, half - 0.08f, half - 0.12f, half - 0.16f, half - 0.2f, half - 0.25f, half - 0.3f,
                    half - 0.36f, half - 0.44f, std::lerp( half - 0.44f, inner, 0.33f ), std::lerp( half - 0.44f, inner, 0.67f ), inner };
                Blanket::Row row {};
                for( std::size_t column = 0; column < across.size(); ++column ) {
                    auto vertex { base( station, side * across[ column ] ) };
                    row.above[ column ] = coveredAt( station, vertex.position, side * across[ column ] );
                    vertex.position.y = topAt( station, side * across[ column ] ) + row.above[ column ];
                    vertex.normal = { 0.f, 1.f, 0.f };
                    row.points[ column ] = vertex;
                    row.in[ column ] = half - across[ column ];
                    auto const place { m_how.origin + glm::dvec3 { vertex.position } };
                    row.clod[ column ] = 0.5f + 0.5f * static_cast<float>( std::clamp( 1.6 * sum( clodWaves, place.x, place.z, 0.0 ), -1.0, 1.0 ) );
                }
                row.share = sweptShare( station );
                row.closed = apart( station );
                row.bend = m_how.swept.has_value() ? bendAt( *m_how.swept, station.distance ) : 0.f;
                auto const inwards { plan( row.points.back().position ) - plan( row.points.front().position ) };
                row.inward = glm::vec3 { inwards.x, 0.f, inwards.y } / std::max( 0.01f, glm::length( inwards ) );
                piece.rows.push_back( row );
            }
            Blankets.push_back( std::move( piece ) );
        }
    }
    // what the ground in the place of the blade is laid of
    PushedGround pushedGround() const {

        auto const &zone { *m_how.swept };
        auto const half { 0.5f * m_how.gauge };
        PushedGround result;
        result.side = zone.side;
        result.end = half - m_bladed;
        result.depth = zone.depth;
        result.ragged = std::min( 1.f, 2.f * m_how.values.rough );
        for( std::size_t index = 0; index < m_stations.size(); ++index ) {
            auto const &station { m_stations[ index ] };
            // with a row past either end
            if( auto const near_it = [ this, &zone ]( std::size_t const Index ) {
                    return Index < m_stations.size() && m_stations[ Index ].distance > zone.from - sweptLead && m_stations[ Index ].distance < zone.to + sweptLead; };
                false == ( near_it( index ) || near_it( index + 1 ) || ( index > 0 && near_it( index - 1 ) ) ) ) {
                continue;
            }
            auto const &middle { station.ring[ middlePoint ] };
            auto const edge { base( station, zone.side * half ) };
            auto const across { plan( middle.position ) - plan( edge.position ) };
            auto const width { std::max( 0.01f, glm::length( across ) ) };
            auto const level { station.levels.between };
            auto const inner { base( station, zone.side * m_bladed ) };
            auto const point { m_how.origin + glm::dvec3 { edge.position } };
            auto const top { topAt( station, zone.side * half ) };
            PushedGround::Row row {};
            row.edge = { edge.position.x, top, edge.position.z };
            row.inward = { across.x / width, 0.f, across.y / width };
            row.texture = edge.texture;
            row.permetre = ( middle.texture - edge.texture ) / width;
            row.surface = {
                surfaceAt( station, edge.position, level ) - sideways( plan( edge.position ) ),
                topAt( station, zone.side * m_bladed ) - top + surfaceAt( station, inner.position, level ) - sideways( plan( inner.position ) ) };
            row.share = sweptShare( station );
            row.closed = m_other.empty() ? 0.f : std::abs( sideOf( m_other, plan( middle.position ) ) );
            row.bend = bendAt( zone, station.distance );
            row.wave = 0.5f + 0.5f * static_cast<float>( std::clamp( 1.5 * sum( raggedWaves, point.x, point.z, 4.1 ), -1.0, 1.0 ) );
            result.rows.push_back( row );
        }
        return result;
    }
    static float bendAt( SweptZone const &Zone, float const Distance ) {

        if( Zone.bends.empty() ) {
            return std::clamp( ( Zone.to - Distance ) / std::max( 0.01f, Zone.to - Zone.from ), 0.f, 1.f );
        }
        for( std::size_t index = 1; index < Zone.bends.size(); ++index ) {
            auto const &from { Zone.bends[ index - 1 ] };
            auto const &to { Zone.bends[ index ] };
            if( Distance <= to.x ) {
                return std::lerp( from.y, to.y, std::clamp( ( Distance - from.x ) / std::max( 1e-4f, to.x - from.x ), 0.f, 1.f ) );
            }
        }
        return Zone.bends.back().y;
    }
    // the ground over the rails, on the right and on the left: a grid of coverColumns, empty where none comes over the rail
    using Sheets = std::array<std::vector<gfx::basic_vertex>, 2>;
    Sheets coverGrids() const {

        Sheets result;
        if( m_how.grooveTop <= 0.f ) {
            return result;
        }
        for( auto const right : { true, false } ) {
            auto const side { right ? 1.f : -1.f };
            if( false == covered( side, 0, m_stations.size() - 1 ) ) {
                continue;
            }
            // from the right to the left on either side, as the bed, so its triangles face up
            auto const shares { right ? std::array { 1.f, 0.7f, 0.35f, 0.f } : std::array { 0.f, 0.35f, 0.7f, 1.f } };
            static_assert( shares.size() == coverColumns );
            auto &grid { result[ right ? 0 : 1 ] };
            grid.reserve( m_stations.size() * coverColumns );
            Column const lip { side * m_inner, Kind::lip };
            Column const open { side * m_outer, Kind::open };
            for( auto const &station : m_stations ) {
                auto const inner { placed( station, lip ).position.y };
                auto const outer { placed( station, open ).position.y };
                auto const from { crumbled( station, lip ) };
                for( auto const share : shares ) {
                    auto vertex { base( station, std::lerp( from, open.across, share ) ) };
                    vertex.position.y = std::lerp( inner, outer, share );
                    grid.push_back( vertex );
                }
            }
            light( grid, coverColumns );
        }
        return result;
    }
    void layCovers( Sheets const &Grids, std::vector<Cover> &Covers ) const {

        auto const cells { static_cast<std::size_t>( std::lround( coverLength / m_cell ) ) };
        for( std::size_t first = 0; first + 1 < m_stations.size(); first += cells ) {
            auto const last { std::min( first + cells, m_stations.size() - 1 ) };
            Cover cover { m_stations[ first ].distance, m_stations[ last ].distance, {} };
            layCover( Grids, first, last, 1, cover.vertices );
            if( false == cover.vertices.empty() ) {
                Covers.push_back( std::move( cover ) );
            }
        }
    }
    // the ground between the rows over the rails it lies over there. a coarse one goes without the walls at the ends
    void layCover( Sheets const &Grids, std::size_t const First, std::size_t const Last, std::size_t const Step, gfx::vertex_array &Output ) const {

        for( auto const side : { 1.f, -1.f } ) {
            auto const &grid { Grids[ side > 0.f ? 0 : 1 ] };
            if( grid.empty() || false == covered( side, First, Last ) ) {
                continue;
            }
            gfx::vertex_array strip;
            lace( grid, coverColumns, { First, Last, 0, coverColumns - 1, Step, thinned( Step, static_cast<std::size_t>( std::lround( coverLength / m_cell ) ) ) }, strip );
            if( Step == 1 ) {
                for( auto const row : { First, Last } ) {
                    closeRow( grid, coverColumns, { First, Last, 0, coverColumns - 1 }, row, row == Last, strip );
                }
            }
            Append( Output, strip );
        }
    }
    // whether the ground lies over the rail of the side somewhere between the rows
    bool covered( float const Side, std::size_t const First, std::size_t const Last ) const {

        return std::any_of( m_stations.begin() + First, m_stations.begin() + Last + 1, [ Side ]( Station const &Place ) {
            return std::min( Place.levels.between, Side > 0.f ? Place.levels.right : Place.levels.left ) < 0.f; } );
    }
    static gfx::basic_vertex between( gfx::basic_vertex const &From, gfx::basic_vertex const &To, float const Share ) {

        return {
            glm::mix( From.position, To.position, Share ),
            glm::normalize( glm::mix( From.normal, To.normal, Share ) ),
            glm::mix( From.texture, To.texture, Share ) };
    }

    Sinking const &m_how;
    std::vector<Station> m_stations;
    std::vector<Column> m_columns; // from the right foot of the bed to the left one
    std::vector<int> m_kept; // how thin a strip still has them (Part::thin)
    std::size_t m_slopes { 0 }; // the columns of a side of the bed, from its foot, without the one at its edge
    float m_length { 0.f };
    float m_cell { cellAlong };
    float m_ragged { 0.f }; // m the edges have crumbled off by at most
    float m_inner { 0.f }; // the edges of the ground beside a rail, m from the axis: by the groove and by the field side of the head
    float m_outer { 0.f };
    float m_bladed { 0.f }; // the edge of the ground by the place of a blade
    std::vector<glm::vec2> m_own;
    std::vector<glm::vec2> m_other;
    float m_way { 1.f };
    float m_rightway { 1.f }; // 1: the other path goes off to the right of the track, -1: to its left
};

} // namespace

bool Blanket::bladed() const {

    return std::ranges::any_of( rows, []( Row const &Which ) { return Which.share > 0.f; } );
}

namespace {

float constexpr bladeHead { 0.0735f }; // m, the width of the head of a blade

// a smooth hill: 0 at its foot at From, 1 at Top, 0 at To
float hill( float const At, float const From, float const Top, float const To ) {

    return At < Top ? eased( ( At - From ) / ( Top - From ) ) : eased( ( To - At ) / ( To - Top ) );
}

} // namespace

float Blanket::Broken( Row const &Place, std::size_t const Column, Sweep const &Swept ) {

    float constexpr edge { 0.05f }; // m the hole breaks up over at its edge
    auto const in { Place.in[ Column ] };
    auto const clod { Place.clod[ Column ] };
    // the ground gives way after 1.2 to 7 cm, a clod after another, and holds on where the blade hardly moves
    auto const gone { std::clamp( ( ( Swept.most - Swept.least ) * Place.bend - 0.012f - 0.058f * clod ) / 0.02f, 0.f, 1.f ) };
    // from the back of the blade where it was nearest to the rail to its face where it was farthest. off the stock rail, which doesn't
    // move, only clods of it fall
    auto const back { std::max( Place.closed + Swept.least * Place.bend - bladeHead, 0.02f - 0.13f * ( 1.f - clod ) ) - 0.02f * ( 1.f - clod ) };
    auto const face { Place.closed + Swept.most * Place.bend + 0.07f * ( 1.f - clod ) };
    return Place.share * gone * std::clamp( ( std::min( in - back, face - in ) + edge ) / edge, 0.f, 1.f );
}

float Blanket::Height( Row const &Place, std::size_t const Column, Sweep const &Swept ) {

    auto const in { Place.in[ Column ] };
    auto const lumps { 0.5f + Place.clod[ Column ] };
    auto const pushed { ( Swept.most - Swept.start ) * Place.bend };
    auto const squeezed { ( Swept.start - Swept.least ) * Place.bend };
    auto const face { Place.closed + Swept.most * Place.bend };
    auto const back { Place.closed + Swept.least * Place.bend - bladeHead };
    // the ground heaves up before the blade, either way it goes
    auto const heaved { Place.share * lumps * std::max(
        std::min( 0.055f, 0.6f * pushed ) * hill( in, face - 0.05f, face + 0.06f, face + 0.25f ),
        std::min( 0.03f, 0.4f * squeezed ) * hill( in, back - 0.12f, back - 0.03f, back + 0.05f ) ) };
    // and by a hole it sinks in, never under the rails
    return Place.points[ Column ].position.y + heaved - 0.5f * std::clamp( Place.above[ Column ], 0.f, 0.05f ) * Broken( Place, Column, Swept );
}

gfx::vertex_array Blanket::Mesh( Sweep const &Swept ) const {

    auto const vertex = [ &Swept ]( Row const &Place, std::size_t const Column ) {
        auto result { Place.points[ Column ] };
        result.position.y = Height( Place, Column, Swept );
        auto const before { Column > 0 ? Column - 1 : 0 };
        auto const after { std::min( Column + 1, columns - 1 ) };
        auto const slope { ( Height( Place, after, Swept ) - Height( Place, before, Swept ) ) / std::max( 0.01f, Place.in[ after ] - Place.in[ before ] ) };
        result.normal = glm::normalize( glm::vec3 { 0.f, 1.f, 0.f } - Place.inward * slope );
        return result; };
    gfx::vertex_array strip;
    for( std::size_t row = 0; row + 1 < rows.size(); ++row ) {
        gfx::vertex_array piece;
        for( std::size_t count = 0; count < columns; ++count ) {
            // from the right to the left, as the bed
            auto const column { side > 0.f ? count : columns - 1 - count };
            piece.push_back( vertex( rows[ row ], column ) );
            piece.push_back( vertex( rows[ row + 1 ], column ) );
        }
        Append( strip, piece );
    }
    // closed at its ends, down to where the wheels leave the ground
    for( auto const *end : { &rows.front(), &rows.back() } ) {
        gfx::vertex_array piece;
        for( std::size_t count = 0; count < columns; ++count ) {
            auto const column { side > 0.f ? count : columns - 1 - count };
            addWall( piece, vertex( *end, column ), end->points[ column ].position.y - end->above[ column ] - blanketWall, end == &rows.back() );
        }
        Append( strip, piece );
    }
    return strip;
}

gfx::userdata_array Blanket::Marks( Sweep const &Swept ) const {

    auto const mark = [ this, &Swept ]( std::size_t const Which, std::size_t const Column ) {
        return gfx::vertex_userdata { glm::vec4 { -Broken( rows[ Which ], Column, Swept ), 0.f, 0.f, 0.f } }; };
    gfx::userdata_array marks;
    for( std::size_t row = 0; row + 1 < rows.size(); ++row ) {
        gfx::userdata_array piece;
        for( std::size_t count = 0; count < columns; ++count ) {
            auto const column { side > 0.f ? count : columns - 1 - count };
            piece.push_back( mark( row, column ) );
            piece.push_back( mark( row + 1, column ) );
        }
        appendMarks( marks, piece );
    }
    for( auto const end : { std::size_t { 0 }, rows.size() - 1 } ) {
        gfx::userdata_array piece;
        for( std::size_t count = 0; count < columns; ++count ) {
            piece.insert( piece.end(), 2, mark( end, side > 0.f ? count : columns - 1 - count ) );
        }
        appendMarks( marks, piece );
    }
    return marks;
}

gfx::vertex_array PushedGround::Mesh( Sweep const &Swept ) const {

    std::size_t constexpr columns { 11 };
    float constexpr slit { 0.008f }; // m between the blade and the ground
    float constexpr wheels { 0.042f }; // m under the top of the rails no ground comes over, for the flanges
    float constexpr flange { 0.08f }; // m from the running edge of a rail they take, and the clearance
    struct Point {
        float in; // m from the edge
        float height; // over the top of the rails
    };
    std::vector<std::array<Point, columns>> sections;
    for( auto const &row : rows ) {
        auto const ground = [ &row, this ]( float const In ) { return std::lerp( row.surface[ 0 ], row.surface[ 1 ], std::clamp( In / end, 0.f, 1.f ) ); };
        auto const pushed { ( Swept.most - Swept.start ) * row.bend };
        auto const squeezed { ( Swept.start - Swept.least ) * row.bend };
        auto const uneven { std::lerp( 1.f, 0.4f + 1.2f * row.wave, ragged ) };
        auto const back { row.closed + Swept.least * row.bend - bladeHead - slit };
        auto const face { row.closed + Swept.most * row.bend + slit + std::min( 0.2f * pushed, 0.02f ) * uneven };
        auto const ridge { std::min( 0.065f, 0.7f * pushed ) * uneven };
        auto const reach { 0.08f + std::min( 0.1f, pushed ) * uneven }; // m the ridge spreads over
        auto const heap { std::min( 0.02f, 0.25f * squeezed ) * uneven };
        // nothing's left between the blade and the stock rail where they come together
        auto const behind { back > 0.02f };
        auto const low { std::min( -depth, ground( 0.f ) ) };
        std::array<Point, columns> section { {
            { -0.01f, behind ? ground( 0.f ) + 0.5f * heap : low },
            { back, behind ? ground( back ) + heap : low },
            { back + 0.012f, low },
            { face, low },
            { face + 0.015f, ground( face ) + 0.55f * ridge },
            { face + 0.045f, ground( face ) + ridge },
            { face + 0.045f + 0.3f * reach, ground( face ) + 0.8f * ridge },
            { face + 0.045f + 0.6f * reach, ground( face ) + 0.3f * ridge },
            { face + 0.045f + 0.8f * reach, ground( face ) + 0.08f * ridge },
            { face + 0.045f + reach, ground( face + 0.045f + reach ) },
            { end, ground( end ) } } };
        // under the flanges beside the stock rail and the blade closed, and past them no higher than the rails
        auto const highest = [ &row ]( float const In ) {
            return std::lerp( -wheels, -0.008f, eased( ( std::min( In, In - row.closed ) - flange ) / 0.04f ) ); };
        auto least { -0.01f };
        for( std::size_t column = 0; column < columns; ++column ) {
            auto &point { section[ column ] };
            point.in = std::clamp( point.in, least, end );
            least = point.in;
            // led into the ground past the ends of the place, a little under it
            auto const level { ground( point.in ) };
            point.height = std::lerp( level - 0.004f, column == 0 || column + 1 == columns ? point.height : std::min( point.height, std::max( level, highest( point.in ) ) ), row.share );
        }
        section.back().height = ground( end ) - 0.004f * ( 1.f - row.share );
        sections.push_back( section );
    }
    auto const vertex = [ this, &sections ]( std::size_t const Row, std::size_t const Column ) {
        auto const &row { rows[ Row ] };
        auto const &section { sections[ Row ] };
        auto const &point { section[ Column ] };
        auto const &before { section[ Column > 0 ? Column - 1 : 0 ] };
        auto const &after { section[ std::min( Column + 1, columns - 1 ) ] };
        auto const slope { ( after.height - before.height ) / std::max( 0.01f, after.in - before.in ) };
        // the texture goes along the surface, down the walls as well
        auto along { section[ columns - 1 ].in };
        for( auto column = Column; column + 1 < columns; ++column ) {
            along -= std::hypot( section[ column + 1 ].in - section[ column ].in, section[ column + 1 ].height - section[ column ].height );
        }
        return gfx::basic_vertex {
            row.edge + row.inward * point.in + glm::vec3 { 0.f, point.height, 0.f },
            glm::normalize( glm::vec3 { 0.f, 1.f, 0.f } - row.inward * slope ),
            row.texture + row.permetre * along }; };
    gfx::vertex_array strip;
    for( std::size_t row = 0; row + 1 < rows.size(); ++row ) {
        gfx::vertex_array piece;
        for( std::size_t count = 0; count < columns; ++count ) {
            // from the right to the left, as the bed
            auto const column { side > 0.f ? count : columns - 1 - count };
            piece.push_back( vertex( row, column ) );
            piece.push_back( vertex( row + 1, column ) );
        }
        Append( strip, piece );
    }
    return strip;
}

Sunken ReadSunken( std::string_view const Text ) {

    std::array<float, 5> values { 0.f, 0.f, 0.f, 0.f, 1.f };
    std::size_t count { 0 };
    for( auto const part : Text | std::views::split( ';' ) ) {
        if( count == values.size() ) {
            break;
        }
        // a word which isn't a number leaves the value as it is without it
        std::string_view const word { part.begin(), part.end() };
        std::from_chars( word.data(), word.data() + word.size(), values[ count ] );
        ++count;
    }
    if( count < 3 ) {
        values[ 1 ] = values[ 0 ];
        values[ 2 ] = values[ 0 ];
    }
    for( std::size_t index = 0; index < 3; ++index ) {
        values[ index ] = std::clamp( values[ index ], 0.f, mostSunken );
    }
    return { values[ 0 ], values[ 1 ], values[ 2 ], std::clamp( values[ 3 ], 0.f, 1.f ), std::clamp( values[ 4 ], 0.f, 1.f ) };
}

std::string WriteSunken( Sunken const &Values ) {

    if( false == Values.any() ) {
        return {};
    }
    auto text { std::format( "{}", Values.between ) };
    auto const wrinkled { Values.rough != 1.f };
    if( Values.uniform() && Values.patches == 0.f && false == wrinkled ) {
        return text;
    }
    text += std::format( ";{};{}", Values.left, Values.right );
    if( Values.patches != 0.f || wrinkled ) {
        text += std::format( ";{}", Values.patches );
    }
    if( wrinkled ) {
        text += std::format( ";{}", Values.rough );
    }
    return text;
}

Sunken Capped( Sunken const &Values, float const Most ) {

    return { std::min( Values.between, Most ), std::min( Values.left, Most ), std::min( Values.right, Most ), Values.patches, Values.rough };
}

Levels LevelsOf( Sunken const &Values, float const Room ) {

    return { Room * ( 1.f - Values.between ), Room * ( 1.f - Values.left ), Room * ( 1.f - Values.right ) };
}

Sunk Sink( gfx::vertex_array &Strip, Sinking const &How, std::vector<BedPiece> *Pieces ) {

    if( Strip.size() < pieceSize || false == How.values.any() || How.room <= 0.f ) {
        return {};
    }
    return Bed { Strip, How }.Lay( Strip, Pieces );
}

void Append( gfx::vertex_array &Strip, gfx::vertex_array const &Added ) {

    if( Added.empty() ) {
        return;
    }
    if( false == Strip.empty() ) {
        auto const last { Strip.back() };
        Strip.push_back( last );
        Strip.push_back( Added.front() );
    }
    Strip.insert( Strip.end(), Added.begin(), Added.end() );
}

void AppendFringe( Sunk &Laid, Sunk const &Added ) {

    appendMarks( Laid.marks, Added.marks );
    Append( Laid.fringe, Added.fringe );
}

namespace {

// what is scattered past the foot of one side of a piece of the bed, none of a bed without sides, or of a wall
std::optional<Sunk> scatteredBeside( gfx::basic_vertex const *Ring, bool const Right ) {

    auto const *foot { Ring + ( Right ? 0 : 2 * ( ringSize - 1 ) ) };
    auto const *edge { Ring + 2 * ( Right ? edgePoint : ringSize - 1 - edgePoint ) };
    if( glm::distance( plan( edge[ 0 ].position ), plan( foot[ 0 ].position ) ) < 0.05f || glm::distance( plan( edge[ 1 ].position ), plan( foot[ 1 ].position ) ) < 0.05f ) {
        return std::nullopt;
    }
    // past the foot by the way the side goes in the plan, level, a little over the ground
    auto const past = []( gfx::basic_vertex const &Edge, gfx::basic_vertex const &Foot, float const Share ) {
        auto const way { plan( Foot.position ) - plan( Edge.position ) };
        auto const length { glm::length( way ) };
        auto const off { way * ( scattered * Share / length ) };
        auto vertex { Foot };
        vertex.position += glm::vec3 { off.x, scatterLift, off.y };
        vertex.normal = glm::normalize( Foot.normal + glm::vec3 { 0.f, 2.f, 0.f } );
        vertex.texture += ( Foot.texture - Edge.texture ) * ( scattered * Share / glm::distance( Foot.position, Edge.position ) );
        return vertex;
    };
    Sunk result;
    for( auto const share : Right ? std::array { 1.f, 0.f } : std::array { 0.f, 1.f } ) {
        for( std::size_t end = 0; end < 2; ++end ) {
            result.fringe.push_back( past( edge[ end ], foot[ end ], share ) );
            result.marks.push_back( { glm::vec4 { -share, 0.f, 0.f, 0.f } } );
        }
    }
    return result;
}

} // namespace

Sunk Scatter( gfx::vertex_array const &Strip ) {

    Sunk result;
    for( std::size_t piece = 0; piece < Strip.size() / pieceSize; ++piece ) {
        for( auto const right : { true, false } ) {
            if( auto const side { scatteredBeside( &Strip[ pieceSize * piece ], right ) }; side.has_value() ) {
                AppendFringe( result, *side );
            }
        }
    }
    return result;
}

bool Buries( Sinking const &How, float const Length, float const Distance, float const Depth ) {

    float constexpr least { 0.03f }; // m of ground over it, for the unevenness
    auto const buries = [ &How, Depth ]( Levels const &Ground ) {
        return std::max( { Ground.between, Ground.left, Ground.right } ) + How.values.patches * patchDepth * How.room <= Depth - least; };
    if( false == buries( LevelsOf( How.values, How.room ) ) ) {
        return false;
    }
    for( int end = 0; end < 2; ++end ) {
        auto const &other { How.joined[ end ] };
        if( other.has_value() && ( end == 0 ? Distance : Length - Distance ) < lead && false == buries( *other ) ) {
            return false;
        }
    }
    auto const outside = [ Distance ]( float const From, float const To, float const Margin ) {
        return Distance < From - Margin || Distance > To + Margin; };
    return std::ranges::all_of( How.clear, [ &outside ]( ClearZone const &Zone ) { return outside( Zone.from, Zone.to, clearLead + 0.15f ); } );
}

} // namespace track_bed
