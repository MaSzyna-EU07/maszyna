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
#include <vector>

// the simplified levels of the meshes of the models (gfx.models.simplify), made by meshoptimizer as a model loads
namespace gfx {

// a simplified mesh: how far it may lie from the full one (metres), and its own vertices
struct SimplifiedMesh {
    float error { 0.f };
    index_array indices;
    vertex_array vertices;
};

// a simplified mesh in the bank of its model
struct MeshLevel {
    float error { 0.f };
    geometry_handle handle;
};

// the triangles put in the order the cache of the vertices of the gpu takes best; the vertices stay where they are
void OrderTriangles( index_array &indices, std::size_t const vertexCount );

// the simplified levels of an indexed list of triangles, each coarser than the one before. scale: how many metres a unit of the mesh is.
// none for a mesh too small to gain from them, or one with a vertex which isn't finite
std::vector<SimplifiedMesh> MakeMeshLevels( vertex_array const &vertices, index_array const &indices, float const scale );

// the coarsest of the levels which lies at most allowed metres from the full mesh, which is own
geometry_handle LevelWithin( std::span<MeshLevel const> const levels, geometry_handle const &own, float const allowed );

// how far (metres of the model) a level may lie from the full mesh for a model whose middle is distance metres away: angle metres for
// each metre to its near end. scale: how much larger than the model it is drawn. below 0 with the camera within the model
float AllowedError( float const distance, float const boundingRadius, float const scale, float const angle );

} // namespace gfx
