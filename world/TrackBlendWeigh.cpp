/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the weights of the blending of a track put in the userdata of its vertices (track_blend::blending::weigh()), apart from the rest
// of TrackBlend.cpp: it needs nothing of the engine, so the unit tests reach it

#include "stdafx.h"

#include "world/TrackBlend.h"

namespace track_blend {

void blending::weigh( gfx::vertex_array const &Vertices, gfx::userdata_array &Userdata ) const {

    Userdata.resize( Vertices.size(), gfx::vertex_userdata { glm::vec4 { 0.f } } );
    for( std::size_t index = 0; index < Vertices.size(); ++index ) {
        glm::dvec3 const position { Vertices[ index ].position };
        auto &data { Userdata[ index ].data };
        for( int end = 0; end < 3; ++end ) {
            auto const &blend { ends[ end ] };
            auto value { none_mark };
            if( blend.active ) {
                // measured along the line of the end, so both tracks give the vertices of their joint the same distance
                auto const fraction { static_cast<float>( glm::dot( position - blend.point, blend.inward ) / blend.length ) };
                value = ( blend.peak < 1.f ? fraction : single_mark - fraction );
            }
            data[ 1 + end ] = value;
        }
    }
}

} // namespace track_blend
