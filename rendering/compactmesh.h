/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the static geometry of the scenery in the compact layout of the EU07M models (docs/world-format-eu07.md, section 8): 28 bytes a
// vertex instead of the 48 of basic_vertex, and indexed

#include "rendering/geometrybank.h"

#include <atomic>
#include <cstdint>

namespace gfx {

// the triangles of a chunk in the compact layout, welded: the vertices which are the same in every bit of what goes to the gpu (the
// position, the tangent frame packed as a quaternion, the texture coordinates and the user data) are one vertex, so the gpu gets the
// very data the triangles would give it apart
struct CompactMesh {
    index_array indices;
    position_array positions;
    compact_array attributes;
    userdata_array userdata;
};

// the compact mesh of a list of triangles (GL_TRIANGLES) of basic_vertex with their tangents (calculate_tangents()). keepOrder: the
// triangles stay in their order, which translucent geometry is blended in; otherwise they're put in the order the vertex cache of the
// gpu takes best (meshoptimizer). returns: false, with the mesh empty, when the vertices aren't whole triangles of finite numbers or
// the user data doesn't go with them; the caller draws them as they are
bool MakeCompactMesh( vertex_array const &vertices, userdata_array const &userdata, bool keepOrder, CompactMesh &mesh );

// what the compact meshes of the shapes of the scenery made of their triangles, for the memory report (debug.memorystats)
struct CompactMeshStats {
    std::atomic<std::uint64_t> meshes { 0 };
    std::atomic<std::uint64_t> vertices { 0 }; // of the triangles given
    std::atomic<std::uint64_t> welded { 0 }; // left of them
    std::atomic<std::uint64_t> indices { 0 };
    std::atomic<std::uint64_t> microseconds { 0 }; // spent making them
    std::atomic<std::uint64_t> cached { 0 }; // of the meshes, those taken from the cache of the shapes (scene/shapeblocks.h)
    std::atomic<std::uint64_t> cachedMicroseconds { 0 }; // spent reading and checking the blocks of them
};
CompactMeshStats &CompactShapeStats();

} // namespace gfx
