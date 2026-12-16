/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the geometry of an EU07M model as the game draws it: one chunk of the geometry bank of the model for each node with a mesh, made of
// the first primitive of the mesh (a submodel of E3D has one geometry), in the order of the nodes, for the primitives with vertices.
// TModel3d::LoadFromEU07M() makes the chunks in this order, and the streaming of the geometry (modelstreaming) fills them in it

#include "model/eu07m/eu07m_model.h"

#include <cstdint>
#include <string_view>
#include <vector>

namespace eu07m {

// the primitives which become the chunks, in their order
std::vector<std::uint32_t> drawn_primitives(model const &Model);

// what keeps the streams of the model from being loaded after the rest of it (modelstreaming); empty when nothing does: the skins
// (their bind pose goes to the gpu with the model), the stars and the texts of E3D (made of the vertices at load), a node without
// its bounds (the radius and the bounds of the model are taken from them instead of from the vertices)
std::string_view not_streamable(model const &Model);

// the vertices and the indices of a drawn primitive, as the geometry bank takes them
struct primitive_geometry {
	std::vector<std::uint32_t> indices; // local to the primitive; empty for a primitive without indices
	std::vector<position> positions;
	std::vector<attributes> vertex_attributes;
	std::vector<userdata> vertex_userdata; // empty when the model has none
};
primitive_geometry geometry_of(model const &Model, std::uint32_t Primitive);

} // namespace eu07m
