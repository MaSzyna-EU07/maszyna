/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>

#include <glm/glm.hpp>

#include "rendering/geometrybank.h"

// the vertices of a drawn span of the catenary made ready to be blown aside by traction.vert (TTraction::sway_vertices()): the place
// of each vertex along the span, 0..1, goes into its texture x, and a line (Lines: the vertices in pairs) running along the span
// is cut into pieces of an eighth of it at most, so it bends. the triangles of the solids up close only get their places.
// Origin: what the positions of the vertices are counted from; Point1, Point2: the ends of the span.
// Cut false (no wind on the wires: TTraction::sway_cut()) leaves the vertices exactly as they are, and so does a span shorter than
// a centimetre
inline void traction_sway_vertices( gfx::vertex_array &Vertices, bool const Lines, bool const Cut, glm::dvec3 const &Origin, glm::dvec3 const &Point1, glm::dvec3 const &Point2 ) {

    if( false == Cut ) { return; }
    auto const along { glm::dvec2 { Point2.x - Point1.x, Point2.z - Point1.z } };
    auto const length { glm::length( along ) };
    if( length < 0.01 ) { return; }
    auto const axis { along / length };
    auto const parameter = [&Origin, &Point1, &axis, length]( glm::vec3 const &Position ) {
        auto const offset { glm::dvec2 { Position.x + Origin.x - Point1.x, Position.z + Origin.z - Point1.z } };
        return static_cast<float>( std::clamp( glm::dot( offset, axis ) / length, 0.0, 1.0 ) );
    };
    if( false == Lines ) {
        for( auto &vertex : Vertices ) {
            vertex.texture.x = parameter( vertex.position );
        }
        return;
    }
    // a line running along the span is bent in pieces of an eighth of it at most
    gfx::vertex_array result;
    result.reserve( Vertices.size() );
    for( std::size_t i = 0; i + 1 < Vertices.size(); i += 2 ) {
        auto const &from { Vertices[ i ] };
        auto const &to { Vertices[ i + 1 ] };
        auto const span { std::abs( parameter( to.position ) - parameter( from.position ) ) };
        auto const pieces { std::max( 1, static_cast<int>( std::ceil( span * 8.f - 0.01f ) ) ) };
        auto start { from };
        start.texture.x = parameter( start.position );
        for( int piece = 1; piece <= pieces; ++piece ) {
            auto end { to };
            if( piece < pieces ) {
                auto const t { static_cast<float>( piece ) / static_cast<float>( pieces ) };
                end.position = glm::mix( from.position, to.position, t );
            }
            end.texture.x = parameter( end.position );
            result.emplace_back( start );
            result.emplace_back( end );
            start = end;
        }
    }
    Vertices.swap( result );
}
