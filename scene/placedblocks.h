/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// world.planet with the cache of the shapes (world.terrain): the sections of the cache keep their shapes in the axes of the scenery, so
// that its blocks hold the very shapes they hold on the plane. on the body a section goes there whole, turned by the frame of the
// placement at its middle and moved where the placement puts that middle (world_geometry::block_frame), and what is read of its block
// goes with it

#include "scene/shapeblocks.h"
#include "world/worldimport.h"

#include <vector>

struct world_vertex;

namespace scene::placed_blocks {

// the block put onto the body: the positions of the meshes turned about the origins of their shapes, the tangent frames of the vertices
// turned with them, the origins of the shapes and the middles of their areas moved. the texture coordinates and the user data stay
void Place( shape_blocks::SectionBlock &Block, world_geometry::block_frame const &Frame );
// the ground of the logic of the block put onto the body likewise
void Place( std::vector<shape_blocks::GroundShape> &Ground, world_geometry::block_frame const &Frame );
// the vertices of a shape of the section put onto the body likewise: the positions moved, the normals turned
void Place( std::vector<world_vertex> &Vertices, world_geometry::block_frame const &Frame );

// how far a corner of a square section of the plane goes from the point the placement gives it, when the section goes onto the body
// whole: of the section around the zero of the scenery, Half metres to a side of its middle. d^2 / 2R on a sphere of radius R
double SectionBend( world_geometry::scenery_placement const &Placement, double Half );
// the most a corner of a section may go from its place for the sections to go onto the body whole: 4 cm on the Earth's size stays under
// it, a small planet (world.planet.radius under about 2500 km) doesn't, and its shapes go onto it one vertex at a time
inline constexpr double sectionBendLimit { 0.1 };

} // namespace scene::placed_blocks
