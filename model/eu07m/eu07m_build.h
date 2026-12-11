/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the helpers which make and read the data of an EU07M model: the tangent frames, the transforms of the nodes, the index of
// the names and the bounds

#include "model/eu07m/eu07m_model.h"

#include <glm/glm.hpp>

#include <span>

namespace eu07m {

struct tangent_frame {
	glm::vec3 normal{0.f, 0.f, 1.f};
	glm::vec3 tangent{1.f, 0.f, 0.f};
	float handedness{1.f}; // -1 where the bitangent is flipped (mirrored texture)
};

// the snorm16 quaternion of the frame. a degenerate normal or tangent gets an arbitrary perpendicular one
std::array<std::int16_t, 4> encode_qtangent(tangent_frame const &Frame);
tangent_frame decode_qtangent(std::array<std::int16_t, 4> const &Packed);
// a unit quaternion (x, y, z, w) packed as the three smallest components and the index of the largest, and back. the largest is made
// positive (q and -q are the same rotation); a quaternion of no length packs as the identity
packed_rotation encode_rotation(std::array<float, 4> const &Quaternion);
std::array<float, 4> decode_rotation(packed_rotation const &Packed);

// the transform of the node within its parent: the matrix of XFRM, or T * R * S
glm::mat4 local_transform(model const &Model, std::uint32_t Node);
// the transforms of all nodes within their parents
std::vector<glm::mat4> local_transforms(model const &Model);
// the transforms of all nodes within the model, in one pass (the parents come first)
std::vector<glm::mat4> model_transforms(model const &Model);

// fills the TRS fields of the node from the matrix. returns false when T * R * S doesn't give the matrix back (shear),
// and the matrix has to be kept in XFRM
bool set_transform(node_record &Node, glm::mat4 const &Matrix, float Tolerance = 1e-5f);

// the sorted index of the names of the nodes
void build_name_index(model &Model);
// the nodes with the name, case-insensitive, in the order of the nodes
std::vector<std::uint32_t> find_nodes(model const &Model, std::string_view Name);

// the bounds of every node (its own geometry, in its space) and of the whole model, and the spheres of the primitives
void compute_bounds(model &Model);

// puts Node in as the last child of Parent (-1: as the last root) and moves each reference to the nodes after it: the parents and
// the subtrees, the transforms, the primitives, the skins, the tracks of the clips, the targets of the components and the nodes
// in their data. the index of the names and the bounds, where the model has them, are built again. returns the index of the node
std::uint32_t insert_node(model &Model, std::int32_t Parent, node_record Node);
// the node can be taken out: a leaf which nothing points at but what goes with it (its components, its transform, its own mesh), whose
// mesh no other node draws, has no vertex groups and no component aimed at it, and whose components aren't pointed at by the data of
// others (the bindings of a channel, the light sources of a light slot, the sockets of a spring, a chain or a model reference, a
// property whose value is a component)
bool node_removable(model &Model, std::uint32_t Node);
// takes out the node, which node_removable() allows, with its components, its transform and its mesh with the primitives; their
// vertices and indices, where no other primitive shares them, leave the streams. each reference to the nodes, the meshes, the
// primitives, the components and the vertices after them moves back; the data of the components taken out stays unreferenced. the
// index of the names and the bounds, where the model has them, are built again. false, and nothing changed, when it can't be
bool remove_node(model &Model, std::uint32_t Node);
// moves Node with its subtree to the end of the children of Parent (-1: to the end of the roots), keeping the depth-first order: each
// reference to the nodes moves with them, as insert_node() moves them. false, and nothing changed, when Parent is in the subtree of Node
// or either is out of range. returns the index of the node then in Moved
bool move_node(model &Model, std::uint32_t Node, std::int32_t Parent, std::uint32_t &Moved);
// appends a component of the type aimed at the target, with its data; returns its index. a node or a vertex group without
// components lists it as its range
std::uint32_t add_component(model &Model, std::uint32_t Type, target_kind Kind, std::uint32_t Target, std::span<std::byte const> Data);

} // namespace eu07m
