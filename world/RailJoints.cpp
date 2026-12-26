/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/RailJoints.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <optional>

#include "world/TrackBuckle.h"

namespace rail_joints {

namespace {

// a joint this close to the end of the track is taken as lying on it
double constexpr end_tolerance { 1e-4 };
// what's left of the rail between a cut and the ring of the strip beside it
double constexpr least_rail { 0.001 };

gfx::basic_vertex between( gfx::basic_vertex const &From, gfx::basic_vertex const &To, float const Part ) {

    return {
        glm::mix( From.position, To.position, Part ),
        glm::normalize( glm::mix( From.normal, To.normal, Part ) ),
        glm::mix( From.texture, To.texture, Part ) };
}

// a block of a strip between two rings of it: pairs of a point at its start and the same one at its end
struct strip_block {
    gfx::basic_vertex const *points;
    std::size_t ring;
    double from;
    double to;

    float part( double const Distance ) const {
        return static_cast<float>( ( Distance - from ) / ( to - from ) ); }
    void add( double const Start, double const End, gfx::vertex_array &Output ) const {
        for( std::size_t j = 0; j < ring; ++j ) {
            auto const &first { points[ 2 * j ] };
            auto const &last { points[ 2 * j + 1 ] };
            Output.push_back( Start > from ? between( first, last, part( Start ) ) : first );
            Output.push_back( End < to ? between( first, last, part( End ) ) : last );
        } }
    site joint( double const Distance ) const {
        site result;
        for( std::size_t j = 0; j < ring; ++j ) {
            result.ring.push_back( between( points[ 2 * j ], points[ 2 * j + 1 ], part( Distance ) ) );
        }
        result.along = glm::normalize( points[ 1 ].position - points[ 0 ].position );
        result.texturestep = static_cast<float>( ( points[ 1 ].texture.y - points[ 0 ].texture.y ) / ( to - from ) );
        return result; }
};

// adds the triangle facing the way of its normals
void add_triangle( std::array<gfx::basic_vertex, 3> Corners, gfx::vertex_array &Triangles ) {

    auto const &[ a, b, c ] { Corners };
    if( glm::dot( glm::cross( b.position - a.position, c.position - a.position ), a.normal + b.normal + c.normal ) < 0.f ) {
        std::swap( Corners[ 1 ], Corners[ 2 ] );
    }
    Triangles.insert( Triangles.end(), Corners.begin(), Corners.end() );
}

// the plane of the cross-section of the rail in the world, by the points of its ring: out of the track, up and along the rail
struct section_frame {
    glm::vec3 origin;
    glm::vec3 outward;
    glm::vec3 up;
    glm::vec3 along;
    glm::vec2 texture; // of the web in the middle of the joint
    float texturestep;
    float middle; // the height the texture is taken at

    glm::vec3 direction( glm::vec3 const &Vector ) const {
        return outward * Vector.x + up * Vector.y + along * Vector.z; }
    gfx::basic_vertex vertex( glm::vec3 const &Point, glm::vec3 const &Normal ) const {
        return {
            origin + direction( Point ),
            glm::normalize( direction( Normal ) ),
            texture + glm::vec2 { 0.5f * ( Point.y - middle ), texturestep * Point.z } }; }
    // a flat face of four corners in their order around it
    void add_face( std::array<glm::vec3, 4> const &Corners, glm::vec3 const &Normal, gfx::vertex_array &Triangles ) const {
        std::array<gfx::basic_vertex, 4> points;
        std::ranges::transform( Corners, points.begin(), [ this, &Normal ]( glm::vec3 const &Corner ) { return vertex( Corner, Normal ); } );
        add_triangle( { points[ 0 ], points[ 1 ], points[ 2 ] }, Triangles );
        add_triangle( { points[ 0 ], points[ 2 ], points[ 3 ] }, Triangles ); }
};

std::optional<section_frame> frame_of( site const &Site, std::vector<glm::vec2> const &Profile, bool const Mirrored ) {

    if( Profile.size() < 3 || Site.ring.size() != Profile.size() ) {
        return std::nullopt;
    }
    auto const index = [ &Profile ]( auto const Found ) { return static_cast<std::size_t>( std::distance( Profile.begin(), Found ) ); };
    auto const inner { index( std::ranges::min_element( Profile, {}, &glm::vec2::x ) ) };
    auto const outer { index( std::ranges::max_element( Profile, {}, &glm::vec2::x ) ) };
    auto const top { index( std::ranges::max_element( Profile, {}, &glm::vec2::y ) ) };
    auto const place = [ &Site, Mirrored ]( std::size_t const Index ) -> gfx::basic_vertex const & {
        return Site.ring[ Mirrored ? Site.ring.size() - 1 - Index : Index ]; };
    auto const wide { Profile[ outer ] - Profile[ inner ] };
    auto const high { Profile[ top ] - Profile[ inner ] };
    auto const area { wide.x * high.y - wide.y * high.x };
    if( std::abs( area ) < 1e-6f ) {
        return std::nullopt;
    }
    auto const across { place( outer ).position - place( inner ).position };
    auto const upward { place( top ).position - place( inner ).position };
    section_frame result;
    result.outward = ( across * high.y - upward * wide.y ) / area;
    result.up = ( upward * wide.x - across * high.x ) / area;
    result.origin = place( inner ).position - result.outward * Profile[ inner ].x - result.up * Profile[ inner ].y;
    result.along = Site.along;
    auto const bottom { std::ranges::min( Profile, {}, &glm::vec2::y ).y };
    result.middle = 0.5f * ( Profile[ top ].y + bottom );
    auto const web { index( std::ranges::min_element( Profile, {}, [ &result ]( glm::vec2 const &Point ) { return std::abs( Point.y - result.middle ); } ) ) };
    result.texture = place( web ).texture;
    result.texturestep = Site.texturestep;
    return result;
}

// the room for a fishplate on one side of the web
struct plate_room {
    float side; // 1 out of the track, -1 toward its middle
    float face; // the side of the web, x of the profile
    float depth; // how far the plate reaches from the web
    float top; // under the head at the web and at the depth
    float topedge;
    float foot; // over the foot at the web and at the depth
    float footedge;
};

// the heights of the outline of the rail at X nearest to the middle of it, below and above; none where the rail isn't over or under it
std::optional<glm::vec2> clear_heights( std::vector<glm::vec2> const &Profile, float const X, float const Middle ) {

    std::optional<float> below;
    std::optional<float> above;
    for( std::size_t i = 0; i + 1 < Profile.size(); ++i ) {
        auto const &a { Profile[ i ] };
        auto const &b { Profile[ i + 1 ] };
        if( a.x == b.x || ( a.x - X ) * ( b.x - X ) > 0.f ) {
            continue;
        }
        auto const y { a.y + ( b.y - a.y ) * ( X - a.x ) / ( b.x - a.x ) };
        if( y < Middle ) {
            below = std::max( below.value_or( y ), y );
        }
        else {
            above = std::min( above.value_or( y ), y );
        }
    }
    if( false == below.has_value() || false == above.has_value() ) {
        return std::nullopt;
    }
    return glm::vec2 { *below, *above };
}

std::optional<plate_room> room_beside( std::vector<glm::vec2> const &Profile, float const Side, float const Middle ) {

    auto constexpr clearance { 0.001f };
    std::optional<float> face;
    for( std::size_t i = 0; i + 1 < Profile.size(); ++i ) {
        auto const &a { Profile[ i ] };
        auto const &b { Profile[ i + 1 ] };
        if( a.y == b.y || ( a.y - Middle ) * ( b.y - Middle ) > 0.f ) {
            continue;
        }
        auto const x { a.x + ( b.x - a.x ) * ( Middle - a.y ) / ( b.y - a.y ) };
        face = ( Side > 0.f ? std::max( face.value_or( x ), x ) : std::min( face.value_or( x ), x ) );
    }
    if( false == face.has_value() ) {
        return std::nullopt;
    }
    // as deep as the head covers it, 26 mm at most
    for( auto millimetres { 26 }; millimetres >= 10; millimetres -= 2 ) {
        auto const depth { 0.001f * static_cast<float>( millimetres ) };
        auto const edge { clear_heights( Profile, *face + Side * depth, Middle ) };
        auto const web { clear_heights( Profile, *face + Side * 0.004f, Middle ) };
        if( false == edge.has_value() || false == web.has_value() || edge->y - edge->x < 0.05f || web->y - web->x < 0.05f ) {
            continue;
        }
        return plate_room { Side, *face, depth, web->y - clearance, edge->y - clearance, web->x + clearance, edge->x + clearance };
    }
    return std::nullopt;
}

// a six-sided bolt head or nut standing out of the plate, its axis across the rail
void add_bolt( section_frame const &Frame, plate_room const &Room, float const Along, gfx::vertex_array &Triangles ) {

    auto constexpr radius { 0.021f }; // 36 mm across the flats
    auto const height { Room.side > 0.f ? 0.022f : 0.016f }; // the nuts outside, the heads inside
    auto const from { Room.face + Room.side * 0.5f * Room.depth };
    auto const to { from + Room.side * height };
    auto const level { 0.5f * ( Room.topedge + Room.footedge ) };
    auto const corner = [ Along, level ]( int const Index, float const X ) {
        auto const angle { static_cast<float>( Index ) * std::numbers::pi_v<float> / 3.f };
        return glm::vec3 { X, level + radius * std::sin( angle ), Along + radius * std::cos( angle ) }; };
    glm::vec3 const outward { Room.side, 0.f, 0.f };
    for( int i = 0; i < 6; ++i ) {
        auto const angle { ( static_cast<float>( i ) + 0.5f ) * std::numbers::pi_v<float> / 3.f };
        Frame.add_face( { corner( i, from ), corner( i + 1, from ), corner( i + 1, to ), corner( i, to ) }, { 0.f, std::sin( angle ), std::cos( angle ) }, Triangles );
    }
    Frame.add_face( { corner( 0, to ), corner( 1, to ), corner( 2, to ), corner( 3, to ) }, outward, Triangles );
    Frame.add_face( { corner( 3, to ), corner( 4, to ), corner( 5, to ), corner( 6, to ) }, outward, Triangles );
}

// the plate of a model put into the room, its lowest and highest points at Heights
void add_plate( section_frame const &Frame, plate_room const &Room, gfx::vertex_array const &Plate, glm::vec2 const &Heights, gfx::vertex_array &Triangles ) {

    auto const scale { ( Room.topedge - Room.footedge ) / ( Heights.y - Heights.x ) };
    auto const thickness { std::min( scale, 1.f ) };
    std::array<gfx::basic_vertex, 3> corners;
    for( std::size_t i = 0; i + 2 < Plate.size(); i += 3 ) {
        for( std::size_t j = 0; j < corners.size(); ++j ) {
            auto const &vertex { Plate[ i + j ] };
            corners[ j ] = Frame.vertex(
                { Room.face + Room.side * thickness * vertex.position.x, Room.footedge + scale * ( vertex.position.y - Heights.x ), Room.side * vertex.position.z },
                { Room.side * vertex.normal.x / thickness, vertex.normal.y / scale, Room.side * vertex.normal.z } );
        }
        add_triangle( corners, Triangles );
    }
}

void add_plate( section_frame const &Frame, plate_room const &Room, gfx::vertex_array &Triangles ) {

    auto const height { Room.topedge - Room.footedge };
    auto const waist { 0.5f * Room.depth };
    // from the web under the head, down the outer face with its waist for the bolts, to the web over the foot
    std::array<glm::vec2, 8> const outline { {
        { 0.f, Room.top },
        { Room.depth, Room.topedge },
        { Room.depth, Room.topedge - 0.22f * height },
        { waist, Room.topedge - 0.30f * height },
        { waist, Room.footedge + 0.30f * height },
        { Room.depth, Room.footedge + 0.22f * height },
        { Room.depth, Room.footedge },
        { 0.f, Room.foot } } };
    auto constexpr half { static_cast<float>( half_plate ) };
    auto const point = [ &Room ]( glm::vec2 const &Place, float const Along ) {
        return glm::vec3 { Room.face + Room.side * Place.x, Place.y, Along }; };
    for( std::size_t i = 0; i + 1 < outline.size(); ++i ) {
        auto const &a { outline[ i ] };
        auto const &b { outline[ i + 1 ] };
        auto const way { b - a };
        Frame.add_face( { point( a, -half ), point( b, -half ), point( b, half ), point( a, half ) }, { -Room.side * way.y, way.x, 0.f }, Triangles );
    }
    // the ends of the plate, the bulge at its top, the waist and the bulge at its bottom
    for( auto const end : { -half, half } ) {
        for( auto const &[ a, b, c, d ] : { std::array { 0, 1, 2, 3 }, std::array { 0, 3, 4, 7 }, std::array { 7, 4, 5, 6 } } ) {
            Frame.add_face( { point( outline[ a ], end ), point( outline[ b ], end ), point( outline[ c ], end ), point( outline[ d ], end ) }, { 0.f, 0.f, end }, Triangles );
        }
    }
    for( auto const along : { -0.2885f, -0.1059f, 0.1059f, 0.2885f } ) {
        add_bolt( Frame, Room, along, Triangles );
    }
}

} // namespace

bool jointed( double const Rail ) {

    return Rail > shortest_rail && Rail <= longest_rail;
}

double gap( double const Rail, double const Temperature ) {

    return std::clamp( track_buckle::steel_expansion * Rail * ( closing_temperature - Temperature ), 0.0, most_gap );
}

double clatter( double const Gap ) {

    return closed_clatter + ( 1.0 - closed_clatter ) * std::clamp( Gap, 0.0, most_gap ) / usual_gap;
}

std::vector<double> places( double const Origin, double const Way, double const Length, double const Rail ) {

    std::vector<double> result;
    if( Rail <= 0.0 || Length <= 0.0 ) {
        return result;
    }
    auto const low { Way > 0.0 ? Origin : Origin - Length };
    auto const first { static_cast<long long>( std::ceil( ( low - end_tolerance ) / Rail ) ) };
    auto const last { static_cast<long long>( std::ceil( ( low + Length - end_tolerance ) / Rail ) ) };
    for( auto index { first }; index < last; ++index ) {
        auto const place { static_cast<double>( index ) * Rail };
        result.push_back( std::clamp( Way > 0.0 ? place - Origin : Origin - place, 0.0, Length ) );
    }
    std::ranges::sort( result );
    return result;
}

std::vector<site> cut( gfx::vertex_array &Strip, std::size_t const Ring, double const Texturelength, double const From, std::vector<double> const &Distances ) {

    std::vector<site> result;
    if( Ring < 3 || Distances.empty() || Texturelength <= 0.0 ) {
        return result;
    }
    gfx::vertex_array output;
    output.reserve( Strip.size() + 2 * Ring * Distances.size() );
    auto next { Distances.begin() };
    auto start { From };
    auto constexpr margin { half_cut + least_rail };
    for( std::size_t first = 0; first + 2 * Ring <= Strip.size(); first += 2 * Ring ) {
        // the texture runs along the rail by its length
        auto const length { Texturelength * std::abs( static_cast<double>( Strip[ first + 1 ].texture.y ) - Strip[ first ].texture.y ) };
        strip_block const block { Strip.data() + first, Ring, start, start + length };
        auto const lastblock { first + 4 * Ring > Strip.size() };
        auto from { block.from };
        for( ; next != Distances.end() && ( *next < block.to || lastblock ); ++next ) {
            // whole within the block
            auto const place { std::max( from + margin, std::min( *next, block.to - margin ) ) };
            if( *next < From || place > block.to - margin + 1e-9 ) {
                continue;
            }
            block.add( from, place - half_cut, output );
            result.push_back( block.joint( place ) );
            from = place + half_cut;
        }
        block.add( from, block.to, output );
        start = block.to;
    }
    Strip.swap( output );
    return result;
}

gfx::vertex_array rail_end( site const &Site, double const Gap, bool const After ) {

    auto const edge { static_cast<float>( half_cut ) };
    auto const face { static_cast<float>( 0.5 * std::clamp( Gap, 0.0, most_gap ) ) };
    auto const moved = [ &Site ]( gfx::basic_vertex Vertex, float const Along ) {
        Vertex.position += Site.along * Along;
        Vertex.texture.y += Site.texturestep * Along;
        return Vertex; };
    gfx::vertex_array result;
    result.reserve( 2 * Site.ring.size() );
    for( auto const &vertex : Site.ring ) {
        result.push_back( moved( vertex, After ? face : -edge ) );
        result.push_back( moved( vertex, After ? edge : -face ) );
    }
    return result;
}

void add_strip( gfx::vertex_array const &Strip, std::size_t const Ring, gfx::vertex_array &Triangles ) {

    for( std::size_t first = 0; first + 2 * Ring <= Strip.size(); first += 2 * Ring ) {
        for( std::size_t j = first; j + 3 < first + 2 * Ring; j += 2 ) {
            for( auto const corner : { j, j + 1, j + 2, j + 2, j + 1, j + 3 } ) {
                Triangles.push_back( Strip[ corner ] );
            }
        }
    }
}

bool plate_fits( std::vector<glm::vec2> const &Profile ) {

    if( Profile.empty() ) {
        return false;
    }
    auto const [ lowest, highest ] { std::ranges::minmax( Profile, {}, &glm::vec2::y ) };
    auto const middle { 0.5f * ( lowest.y + highest.y ) };
    return room_beside( Profile, -1.f, middle ).has_value() && room_beside( Profile, 1.f, middle ).has_value();
}

namespace {

// the rooms on both sides of the web handed on with the frame of the joint. returns: false when there's none
template <typename Add_>
bool add_beside( site const &Site, std::vector<glm::vec2> const &Profile, bool const Mirrored, Add_ const &Add ) {

    auto const frame { frame_of( Site, Profile, Mirrored ) };
    if( false == frame.has_value() ) {
        return false;
    }
    auto const inner { room_beside( Profile, -1.f, frame->middle ) };
    auto const outer { room_beside( Profile, 1.f, frame->middle ) };
    if( false == inner.has_value() || false == outer.has_value() ) {
        return false;
    }
    Add( *frame, *inner );
    Add( *frame, *outer );
    return true;
}

} // namespace

bool add_fishplates( site const &Site, std::vector<glm::vec2> const &Profile, bool const Mirrored, gfx::vertex_array &Triangles ) {

    return add_beside( Site, Profile, Mirrored, [ &Triangles ]( section_frame const &Frame, plate_room const &Room ) { add_plate( Frame, Room, Triangles ); } );
}

bool add_fishplates( site const &Site, std::vector<glm::vec2> const &Profile, bool const Mirrored, gfx::vertex_array const &Plate, gfx::vertex_array &Triangles ) {

    if( Plate.empty() ) {
        return false;
    }
    auto const height = []( gfx::basic_vertex const &Vertex ) { return Vertex.position.y; };
    auto const [ lowest, highest ] { std::ranges::minmax( Plate, {}, height ) };
    glm::vec2 const heights { lowest.position.y, highest.position.y };
    if( heights.y - heights.x < 0.01f ) {
        return false;
    }
    return add_beside( Site, Profile, Mirrored, [ &Plate, &heights, &Triangles ]( section_frame const &Frame, plate_room const &Room ) { add_plate( Frame, Room, Plate, heights, Triangles ); } );
}

} // namespace rail_joints
