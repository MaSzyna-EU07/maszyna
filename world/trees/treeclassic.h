/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/
#pragma once
// the classic trees of the sceneries (include tree.inc, treesmall.inc or treebig.inc: a texture on crossed quads, its place, turn,
// height and half width) drawn as trees of TreeGenX instead (eu07.ini: treegenx.classic): the include reads a model node of the
// pool in place of the quads, the species told by the texture. engine-free
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "world/trees/treepool.h"

namespace trees
{
// the species of the pool a classic tree of the texture (l61_plants/drzewo1024a, case and slashes as they come) is grown as; none
// for a texture of no tree (grass, reeds, crops), which stays as it is
std::optional<std::string_view> classic_species(std::string_view Texture);
// the text the include of a classic tree (File: the file included, Parameters: those of the include) reads instead: a model node
// of the variant of the pool, at the place and the height of the tree, leaving the state of the scenery as the template leaves it;
// none for another include or a tree of no species
std::optional<std::string> classic_tree_text(std::string_view File, std::vector<std::string> const &Parameters, pool_settings const &Settings);
// the model node of that tree alone, at the origin of the include: the editor plants it at the place the include gives
// (editor_mode::treegenx_convert_classic())
std::optional<std::string> classic_tree_node(std::string_view File, std::vector<std::string> const &Parameters, pool_settings const &Settings);
// the tree of the pool drawn in place of a classic tree placed as a model node (treegenx.classicmodels): Model: tree.t3d or
// tree_small.t3d, crossed quads too, Texture: the skin of the node, HeightScale: the vertical scale in effect for it, X, Z: its place,
// which picks the variant. the yaw is on top of the turn of the node. none for another model or a texture of no tree
std::optional<placement> ClassicModelTree(std::string_view Model, std::string_view Texture, float HeightScale, double X, double Z, pool_settings const &Settings);
} // namespace trees
