/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "scene/placedblocks.h"

#include "model/eu07m/eu07m_build.h"
#include "model/vertex.h"

namespace scene::placed_blocks {

namespace {

// an offset from the origin of a shape turned onto the body, in doubles and rounded once
glm::vec3 turned( glm::vec3 const &Offset, world_geometry::block_frame const &Frame ) {

    return glm::vec3 { Frame.vector( glm::dvec3 { Offset } ) };
}

} // namespace

void Place( shape_blocks::SectionBlock &Block, world_geometry::block_frame const &Frame ) {

    for( auto &position : Block.positions ) {
        position = turned( position, Frame );
    }
    for( auto &attributes : Block.attributes ) {
        auto tangentFrame { eu07m::decode_qtangent( attributes.qtangent ) };
        tangentFrame.normal = turned( tangentFrame.normal, Frame );
        tangentFrame.tangent = turned( tangentFrame.tangent, Frame );
        attributes.qtangent = eu07m::encode_qtangent( tangentFrame );
    }
    for( auto &node : Block.nodes ) {
        node.center = Frame.point( node.center );
        node.origin = Frame.point( node.origin );
    }
}

void Place( std::vector<shape_blocks::GroundShape> &Ground, world_geometry::block_frame const &Frame ) {

    for( auto &shape : Ground ) {
        shape.origin = Frame.point( shape.origin );
        for( auto &position : shape.positions ) {
            position = turned( position, Frame );
        }
        if( shape.positions.empty() ) { continue; }
        shape.lowest = shape.positions.front();
        shape.highest = shape.positions.front();
        for( auto const &position : shape.positions ) {
            shape.lowest = glm::min( shape.lowest, position );
            shape.highest = glm::max( shape.highest, position );
        }
    }
}

void Place( std::vector<world_vertex> &Vertices, world_geometry::block_frame const &Frame ) {

    for( auto &vertex : Vertices ) {
        vertex.position = Frame.point( vertex.position );
        vertex.normal = turned( vertex.normal, Frame );
    }
}

double SectionBend( world_geometry::scenery_placement const &Placement, double const Half ) {

    auto const frame { Placement.block( glm::dvec3 { 0.0 } ) };
    glm::dvec3 const corner { Half, 0.0, Half };
    return glm::length( frame.point( corner ) - Placement.place( corner ) );
}

} // namespace scene::placed_blocks
