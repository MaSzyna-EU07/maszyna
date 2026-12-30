/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"

#include "world/TrackBedJoint.h"

#include <algorithm>

namespace track_bed {

namespace {

// a piece of the strip between two rings: the points of the section in pairs, of the nearer ring to p1 and of the further one
std::size_t constexpr pieceSize { 2 * ringSize };
std::size_t constexpr middlePoint { ringSize / 2 };
float constexpr leastShift { 0.001f }; // m, a smaller step isn't seen

gfx::basic_vertex between( gfx::basic_vertex const &From, gfx::basic_vertex const &To, float const Share ) {

    return {
        glm::mix( From.position, To.position, Share ),
        glm::normalize( glm::mix( From.normal, To.normal, Share ) ),
        glm::mix( From.texture, To.texture, Share ) };
}

// the strip seen from the end the ramp is at: the pieces counted from there, their rings nearer to the end and further from it
struct EndView {
    gfx::vertex_array &strip;
    bool atEnd;

    std::size_t pieces() const {
        return strip.size() / pieceSize; }
    std::size_t start( std::size_t const Piece ) const {
        return pieceSize * ( atEnd ? pieces() - 1 - Piece : Piece ); }
    gfx::basic_vertex &nearer( std::size_t const Piece, std::size_t const Point ) const {
        return strip[ start( Piece ) + 2 * Point + ( atEnd ? 1 : 0 ) ]; }
    gfx::basic_vertex &further( std::size_t const Piece, std::size_t const Point ) const {
        return strip[ start( Piece ) + 2 * Point + ( atEnd ? 0 : 1 ) ]; }
    glm::vec3 along( std::size_t const Piece ) const {
        return further( Piece, middlePoint ).position - nearer( Piece, middlePoint ).position; }
};

// moves the ring by the share of the shift, and leans its normals back as the ramp goes up along Inward
void move_ring( std::array<gfx::basic_vertex *, ringSize> const &Ring, Ramp const &Laid, glm::vec3 const &Inward, float const Share ) {

    auto across { Ring.front()->position - Ring.back()->position };
    across.y = 0.f;
    if( glm::length( across ) > 0.f ) {
        across = glm::normalize( across );
    }
    for( std::size_t point = 0; point < ringSize; ++point ) {
        auto &vertex { *Ring[ point ] };
        auto const shift { Share * Laid.shift[ point ] };
        vertex.position += across * shift.x + glm::vec3 { 0.f, shift.y, 0.f };
        auto const slope { shift.y / static_cast<float>( Laid.length ) };
        vertex.normal = glm::normalize( vertex.normal + Inward * ( slope * vertex.normal.y ) );
    }
}

} // namespace

Ramp MeetHalfway( Section const &Own, Section const &Theirs, bool const Facing, double const Limit ) {

    Ramp result;
    auto step { 0.f };
    for( std::size_t point = 0; point < ringSize; ++point ) {
        auto theirs { Theirs[ Facing ? ringSize - 1 - point : point ] };
        if( Facing ) {
            theirs.x = -theirs.x;
        }
        result.shift[ point ] = 0.5f * ( theirs - Own[ point ] );
        step = std::max( step, glm::length( result.shift[ point ] ) );
    }
    if( step < leastShift ) {
        return {};
    }
    result.length = std::min( step / rampSlope, Limit );
    return result;
}

void LayRamp( gfx::vertex_array &Strip, Ramp const &Laid, bool const Atend ) {

    EndView const view { Strip, Atend };
    if( Laid.length <= 0.0 || view.pieces() == 0 ) {
        return;
    }
    // the piece the ramp ends in
    auto last { std::size_t { 0 } };
    auto passed { 0.0 };
    auto length { static_cast<double>( glm::length( view.along( 0 ) ) ) };
    while( last + 1 < view.pieces() && passed + length < Laid.length ) {
        passed += length;
        ++last;
        length = glm::length( view.along( last ) );
    }
    auto const share { static_cast<float>( length > 0.0 ? std::clamp( ( Laid.length - passed ) / length, 0.0, 1.0 ) : 1.0 ) };
    // cut in two at the end of the ramp
    std::array<gfx::basic_vertex, pieceSize> nearerpiece;
    std::array<gfx::basic_vertex, pieceSize> furtherpiece;
    auto const nearerside { std::size_t { Atend ? 1U : 0U } };
    for( std::size_t point = 0; point < ringSize; ++point ) {
        auto const &from { view.nearer( last, point ) };
        auto const &to { view.further( last, point ) };
        auto const cut { between( from, to, share ) };
        nearerpiece[ 2 * point + nearerside ] = from;
        nearerpiece[ 2 * point + 1 - nearerside ] = cut;
        furtherpiece[ 2 * point + nearerside ] = cut;
        furtherpiece[ 2 * point + 1 - nearerside ] = to;
    }
    auto const place { Strip.begin() + static_cast<std::ptrdiff_t>( view.start( last ) ) };
    std::ranges::copy( Atend ? nearerpiece : furtherpiece, place );
    auto const &added { Atend ? furtherpiece : nearerpiece };
    Strip.insert( place, added.begin(), added.end() );
    // the rings up to there moved, the less the further from the end
    passed = 0.0;
    for( std::size_t piece = 0; piece <= last; ++piece ) {
        auto const along { view.along( piece ) };
        auto const reached { passed + glm::length( along ) };
        if( reached <= passed ) {
            continue;
        }
        auto const inward { glm::normalize( glm::vec3 { along.x, 0.f, along.z } ) };
        std::array<gfx::basic_vertex *, ringSize> nearer;
        std::array<gfx::basic_vertex *, ringSize> further;
        for( std::size_t point = 0; point < ringSize; ++point ) {
            nearer[ point ] = &view.nearer( piece, point );
            further[ point ] = &view.further( piece, point );
        }
        move_ring( nearer, Laid, inward, static_cast<float>( std::max( 0.0, 1.0 - passed / Laid.length ) ) );
        move_ring( further, Laid, inward, static_cast<float>( std::max( 0.0, 1.0 - reached / Laid.length ) ) );
        passed = reached;
    }
}

} // namespace track_bed
