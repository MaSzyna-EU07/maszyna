/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the geometry of a tree made from its skeleton, at one level of detail: the bark of the branches as tubes, the leaves and the
// sprays of needles as folded diamonds of two triangles near and as clumps further off (there's no alpha anywhere, the textures
// give them their look), the flowers and the fruits; the leaves and the petals are written once and seen from both sides
// (mesh_part::two_sided). the foliage is lit out of the crown and shaded by its depth in it. every vertex knows its bone, and how
// it goes in the wind (flex, phase), which the export writes into the userdata of the model (sway_of()); the leaves are in the order
// of their rank, and the time of the year keeps those below its share of them (writeLeaves()). engine-free

#include <array>
#include <cstdint>
#include <vector>

#include "utilities/glmconfig.h"

#include "world/trees/treeskeleton.h"

namespace trees
{

enum class part
{
	bark,
	leaves, // and the needles
	flowers,
	fruits,
	twigs, // of a bare tree from afar: clumps in the colour of the twigs, where the twigs are too thin to be drawn one by one
	shapedLeaves, // the leaves in the outline of their species (treegenx.detail): of the nearest level, near by only
};

// added to the phase of the flutter of the leaves of a tree in more detail (treegenx.detail): it turns their flutter by whole turns,
// so they flutter as before, and it tells the shaders a leaf, which takes the shade of its tree (tree_tint(), tree_sway.glsl)
inline constexpr float leaf_mark{2.f};

struct vertex
{
	glm::vec3 position{0.f}; // metres from the foot of the tree, y up
	glm::vec3 normal{0.f, 1.f, 0.f};
	glm::vec2 uv{0.f};
	glm::vec4 tangent{1.f, 0.f, 0.f, 1.f};
	std::uint8_t bone{0};
	float phase{0.f}; // 0..1, where the flutter of this leaf or twig is in its cycle
	float flex{0.f}; // 0..1, how much it flutters
	float rank{0.f}; // 0..1, the order in which the leaves come and go
	float shade{1.f}; // 0..1, how much light reaches a leaf: 0 deep in the crown and under it, 1 on its outside
	float swing{0.f}; // metres the branch it's on swings it in a wind of 10 m/s (treegenx.detail); 0 on the trunk
};

struct mesh_part
{
	part kind{part::bark};
	bool two_sided{false}; // seen from both sides: leaves, petals
	bool lit_as_crown{false}; // the normals out of the crown on both sides, so the foliage is lit as one body
	std::vector<vertex> vertices;
	std::vector<std::uint32_t> indices; // triangles
};

struct tree_mesh
{
	std::vector<mesh_part> parts;
	int level{0}; // of detail

	std::size_t triangles() const;
	mesh_part const *find(part Kind) const;
};

// the levels of detail: 0 everything, the leaves one by one; 1 to 3 the thinner branches left out and the leaves as fewer, larger
// clumps, the area of the leaves kept, so a crown is as full from any distance
int constexpr levels{4};

// Share: of the leaves of the full tree, 1 for the full tree; under 1 the leaves are fewer and larger and the thinnest twigs have
// no bark, for trees planted by the thousand. Bare: the tree is drawn without its leaves, so its twigs show. detailed: the tree near
// by in more detail (treegenx.detail): the nearest level has its leaves in the outline of their species too (part::shapedLeaves),
// up to six triangles each, drawn near by in place of the leaves, and every level's big branches swing each on its own
// (vertex::swing)
tree_mesh build_mesh(skeleton const &Skeleton, species const &Species, instance const &Tree, int Level, float Share = 1.f, bool Bare = false, bool detailed = false);

} // namespace trees
