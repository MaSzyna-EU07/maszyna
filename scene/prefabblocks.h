/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the prefabs of the cache of the shapes (docs/world-format-eu07.md, section 11, "Prefabs in the cache of the shapes"): with
// world.terrain.prefabs the geometry of a shape node of a template is kept once in the file, as a prefab, and each copy the loader
// placed as a record of where it went, rather than the triangles of every copy. the block of a section is put back together from them
// when it's read (shape_blocks::Decode()), so what is drawn is made as without them

#include "rendering/compactmesh.h"

#include <cstddef>
#include <cstdint>
#include <span>
#include <unordered_map>
#include <vector>

struct world_vertex;

namespace scene::prefab_blocks {

// where a shape of a template instance went, as the loader noted it while the tape was recorded: its geometry in the library of the
// region, the rotation [deg] and the offset PlaceVertices() gave it, and the place of its first vertex in the shape it is part of
struct Piece {
    std::uint32_t geometry { 0 };
    std::uint32_t first { 0 };
    glm::vec3 rotation { 0.f };
    glm::dvec3 offset { 0.0 };

    friend bool operator==( Piece const &, Piece const & ) = default;
};

// turns the vertices of a shape about Z, X and then Y by the rotation [deg], then moves them by the offset, as the loader places a
// shape (basic_region::insert()); a zero rotation or offset leaves them as they are
void PlaceVertices( std::vector<world_vertex> &Vertices, glm::vec3 const &Rotation, glm::dvec3 const &Offset );

// the geometries of the shapes of template instances in their own frame, each once, while the tape is recorded
class Library {
public:
    // the number of the geometry of the vertices, a new one for vertices not met before; each call counts a use of it
    std::uint32_t Add( std::vector<world_vertex> const &Vertices );
    std::vector<world_vertex> const &Vertices( std::uint32_t Geometry ) const {
        return geometries[ Geometry ].vertices; }
    std::size_t Uses( std::uint32_t Geometry ) const {
        return geometries[ Geometry ].uses; }
    std::size_t Size() const {
        return geometries.size(); }
    void Clear();

private:
    struct Geometry {
        std::vector<world_vertex> vertices;
        std::size_t uses { 0 };
    };
    std::vector<Geometry> geometries;
    std::unordered_multimap<std::uint64_t, std::uint32_t> byHash;
};

// whether the geometry placed as the piece gives the vertices of the shape from the piece's first one, bit for bit
bool Matches( Piece const &Placed, std::vector<world_vertex> const &Geometry, std::vector<world_vertex> const &Shape );

// the mesh of a prefab: the triangles of the geometry welded in their order, in its own frame, as a shape's are (MakeCompactMesh()).
// returns: false when they can't be made compact
bool MakePrefab( std::vector<world_vertex> const &Geometry, gfx::CompactMesh &Mesh );

// the prefab as an EU07M primitive block (docs/eu07m-format.md): the header, the positions, the QTangent and UV, the indices of 16
// bits below 65536 vertices and of 32 otherwise
std::vector<std::byte> EncodePrefab( gfx::CompactMesh const &Mesh );
// the prefab of an EU07M primitive block. returns: false, the mesh left empty, when the block isn't one whole of positions,
// attributes and indices within its vertices, of finite numbers
bool DecodePrefab( std::span<std::byte const> Block, gfx::CompactMesh &Mesh );

// the table of the prefabs of a file (its package block PFAB): each prefab's block with its id (eu07m::block_hash())
std::vector<std::byte> EncodeTable( std::vector<gfx::CompactMesh> const &Prefabs );
// the prefabs of the table. returns: false, none given, when it isn't whole or a block isn't the one its id names
bool DecodeTable( std::span<std::byte const> Table, std::vector<gfx::CompactMesh> &Prefabs );

// appends the prefab placed by the rotation [deg] about Z, X and then Y and the offset to the mesh: its positions turned and moved,
// its tangent frames turned, its indices after the vertices the mesh had
void AppendPlaced( gfx::CompactMesh const &Prefab, glm::vec3 const &Rotation, glm::vec3 const &Offset, gfx::CompactMesh &Mesh );

} // namespace scene::prefab_blocks
