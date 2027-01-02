/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "rendering/geometrybank.h"

#include <span>

namespace gfx
{

// a triangle mesh cut by a plane
struct ClippedMesh
{
	index_array indices;
	vertex_array vertices;
	userdata_array userdata; // empty when the mesh has none
};

// the part of the triangles of the mesh no further than Distance along Axis (a unit vector) from the origin. a triangle across the
// plane is cut along it, its corners there taking the normal, the texture coordinates and the rest from the edges cut. without
// Indices every three vertices are a triangle. the result has two triangles for each one of the mesh wherever the plane is, those not
// needed with no area, so that it can replace another cut of the same mesh in its place in the buffers
ClippedMesh ClipTriangles(std::span<basic_index const> Indices, std::span<basic_vertex const> Vertices, std::span<vertex_userdata const> Userdata, glm::vec3 const &Axis, float Distance);

} // namespace gfx
