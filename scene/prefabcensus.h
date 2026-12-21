/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the census of the prefabs (docs/world-format-eu07.md, section 11): while the scenery is read for the cache of the shapes
// (world.terrain), the shapes of the template instances are grouped by the geometry they make relative to their instance, and the
// counts go to the log when that cache is written. nothing of it is drawn or written; it tells what prefabs in the cache would hold

#include <array>
#include <cstdint>
#include <map>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

struct world_vertex;

namespace scene::prefab_census {

// where the loader puts the vertices of a shape node (basic_region::insert()): turned about Z, X and then Y by the rotation [deg], then
// moved by the offset. the scale the scenery has at the node doesn't reach a shape; it's only looked at by InstCarries()
struct Placement {
    glm::dvec3 offset { 0.0 };
    glm::vec3 rotation { 0.f };
    glm::vec3 scale { 1.f };
};

// what of a shape node is drawn besides its vertices: its material, its visibility range and its colours. the material is told by its
// name, as the handle a renderer gives for it needn't be the same for the same name (the null renderer gives a new one each time)
struct Look {
    std::string material;
    double rangeMinSquared { 0.0 };
    double rangeMaxSquared { 0.0 };
    glm::vec4 diffuse { 0.f };
    glm::vec4 ambient { 0.f };
    glm::vec4 specular { 0.f };
};

// the hash of the geometry of a shape node in its own frame: its vertices as read, and its look
std::uint64_t GeometryHash( std::vector<world_vertex> const &Vertices, Look const &Appearance );

// a node of an instance: its geometry, and where the loader puts it relative to the first node of the instance (the anchor): the
// rotation between the two as a matrix rounded to 1e-6, the offset between them in the frame of the anchor rounded to 1 mm
struct NodeKey {
    std::uint64_t geometry { 0 };
    std::array<std::int64_t, 12> placement {};

    friend auto operator<=>( NodeKey const &, NodeKey const & ) = default;
};

NodeKey MakeNodeKey( std::uint64_t Geometry, Placement const &Anchor, Placement const &Node );

// the key of the geometry of an instance: its nodes, in whatever order they come
std::uint64_t InstanceKey( std::vector<NodeKey> Nodes );

// whether an INST of 32 B (section 8: a rotation and a scale per axis, the scale in the frame of the model) gives what the scale of the
// scenery gives after the rotation (state_serializer::transform()): with the same scale in x and z and a turn about Y alone, or a turn
// about Y by a multiple of 90 degrees, or the same scale on all three axes
bool InstCarries( Placement const &Where );

// the counts of a template, by its file
struct TemplateCount {
    std::string file;
    std::size_t instances { 0 };
    std::size_t geometries { 0 };
    std::uint64_t corners { 0 };
};

// the counts of the census of a scenario
struct Summary {
    std::size_t instances { 0 }; // root template instances with triangles
    std::size_t geometries { 0 }; // distinct geometries among them: the prefabs they'd make
    std::uint64_t templateCorners { 0 }; // the corners of their triangles
    std::uint64_t otherCorners { 0 }; // the corners of the triangles of the shapes outside templates
    std::uint64_t basicBytes { 0 }; // of the template instances: 48 B a corner (basic_vertex, no indices)
    std::uint64_t compactBytes { 0 }; // 28 B a welded vertex and 4 B an index (the compact cache)
    // each geometry once, 28 B a welded vertex and 2 B an index (4 B in a geometry of more than 65535 vertices), and an INST of 32 B
    // for each instance
    std::uint64_t prefabBytes { 0 };
    std::size_t uncarried { 0 }; // instances with a node under a scale an INST couldn't carry (InstCarries())
    std::vector<TemplateCount> top; // the templates with the most corners, the most first
};

class Census {
public:
    // a shape node as it's read: of the root template instance Instance of the file Template, or of none (0)
    void Add( std::uint64_t Instance, std::string_view Template, std::vector<world_vertex> const &Vertices, Look const &Appearance, Placement const &Where );
    // the counts, with the given number of the largest templates
    Summary Summarise( std::size_t Top );

private:
    struct GeometryCount {
        std::uint64_t corners { 0 };
        std::uint64_t welded { 0 };
    };
    struct TemplateTally {
        std::size_t instances { 0 };
        std::uint64_t corners { 0 };
        std::vector<std::uint64_t> keys;
    };
    // the instance read is complete
    void finishInstance();

    std::unordered_map<std::uint64_t, GeometryCount> nodeGeometries; // by GeometryHash()
    std::unordered_map<std::uint64_t, GeometryCount> prefabs; // by InstanceKey()
    std::map<std::string, TemplateTally, std::less<>> templates;
    Summary totals;
    // the instance being read
    std::uint64_t instance { 0 };
    std::string file;
    Placement anchor;
    std::vector<NodeKey> nodes;
    GeometryCount count;
    bool carried { true };
};

// the summary as the lines of the log
std::vector<std::string> SummaryLines( Summary const &Counts );

} // namespace scene::prefab_census
