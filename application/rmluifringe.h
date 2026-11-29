/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <span>
#include <vector>

namespace rmlui
{

struct point
{
	float x{0.f};
	float y{0.f};
};

// the antialiasing of the edges of a mesh of RmlUi drawn without a texture, which RmlUi doesn't do itself: a strip along its
// outline, which fades from the colour of the edge to nothing, as imgui does it for its own shapes. the outline is made of the
// edges of the triangles no other triangle has, the vertices told apart by where they are: the edge where the background of a
// box meets its border isn't on the outline, as they're made of vertices of their own in the same places
struct fringe
{
	// the vertices of the outer side of the strip: the vertex of the mesh each one is a copy of (drawn in its colour, but clear),
	// and where it is
	std::vector<int> sources;
	std::vector<point> positions;
	// the triangles of the strip, as indices: one below the number of the vertices of the mesh is a vertex of the mesh, one
	// from that number up is the vertex of the outer side that much above it. curved: along the edges which are neither
	// horizontal nor vertical; straight: along those which are, which are sharp already unless the mesh is transformed
	std::vector<int> curved;
	std::vector<int> straight;
};

// the strip of Width (in the units of the positions, pixels) around the mesh of Positions and the triangles of Indices
fringe fringe_of(std::span<point const> Positions, std::span<int const> Indices, float Width);

} // namespace rmlui
