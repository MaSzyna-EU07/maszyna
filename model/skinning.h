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

#include <array>
#include <cstdint>
#include <span>
#include <vector>

#include <glm/glm.hpp>

class TSubModel;

// the skinning of the vertices of a submodel by the joints of a skin (EU07M SKIN, SKJT, VSKN / VSKW). the vertices lie in the bind
// pose, in the space of the model; the matrix of a joint is world(joint) * inverse bind(joint), world being the posed transform of
// the joint from the root of the model
namespace skinning
{

// the joints of a vertex (into the joints of its skin) and their weights, which add up to 1
struct vertex_weights
{
	std::array<std::uint16_t, 4> joints{};
	std::array<float, 4> weights{};
};

// a skin of a model: its joints and their inverse bind matrices
struct skin
{
	std::vector<TSubModel *> joints;
	std::vector<glm::mat4> inverse_bind;
};

// what a skinned submodel keeps for the skinning: its vertices in the bind pose, its indices and the weights of its vertices
struct skinned_geometry
{
	int skin{-1}; // into the skins of the model
	gfx::vertex_array rest;
	gfx::index_array indices;
	std::vector<vertex_weights> weights;
};

// the weights of 8 or 16 bits of the file made into floats adding up to 1; a vertex without weights follows joint 0
template <typename Weight> vertex_weights unpack(std::array<std::uint16_t, 4> const &Joints, std::array<Weight, 4> const &Weights);

// the matrices the vertices of a submodel are skinned by, in the space of the submodel: inverse(Mesh) * Joint[j] * InverseBind[j],
// Mesh and Joint posed from the root of the model, so the placement of the instance cancels out
std::vector<glm::mat4> palette(glm::mat4 const &Mesh, std::span<glm::mat4 const> Joints, std::span<glm::mat4 const> InverseBind);

// true when every matrix of the palette leaves the vertices where they are: the rest pose. the rotation within Tolerance, the
// translation within Tolerance times Scale (at least 1), the distance from the origin of what the palette was made of
// (palette_scale()), as the float chain rounds in proportion to it
bool rest_pose(std::span<glm::mat4 const> Palette, float Tolerance = 1e-5f, float Scale = 1.f);
// the largest distance from the origin along an axis of the mesh and the joints a palette is made of
float palette_scale(glm::mat4 const &Mesh, std::span<glm::mat4 const> Joints);

// the vertices moved by the palette: positions by the blended matrix, normals and tangents by its rotation, renormalised. a joint out
// of the palette counts as the identity. Out has as many vertices as Rest
void skin_vertices(std::span<gfx::basic_vertex const> Rest, std::span<vertex_weights const> Weights, std::span<glm::mat4 const> Palette, std::span<gfx::basic_vertex> Out);

} // namespace skinning
