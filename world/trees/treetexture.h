/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the textures of the trees of the generator, made as the models are and written beside them: the bark of the trunk and of the
// branches, tiling both ways (the mesh wraps it round a branch and repeats it every bark_tile metres up it), and the leaves, four
// in a square in the colours of the season, each cell over one leaf (its midrib up the middle, as leaf_blade() lays its
// coordinates). the colours of the profile are painted in, so no game data is needed. engine-free, so it can be tested on its own

#include "world/trees/treespecies.h"

#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

#include "utilities/glmconfig.h"

namespace trees
{

struct image
{
	int width{0};
	int height{0};
	std::vector<std::uint8_t> rgb; // rows from the top, three bytes a texel
};

// what a bark looks like
enum class bark_look
{
	furrowed, // ridges and furrows up the trunk: oak, lime, poplar, robinia, alder, willow
	plated, // scales and plates: pine, spruce
	smooth, // smooth and mottled: beech, hornbeam, the young maple, the plums
	birch, // white with dark dashes across it
};

bark_look look_of_bark(species const &Species);

// the bark in Colour, Size texels square; the twigs (Twig) finer
image bark_image(species const &Species, glm::ivec3 const &Colour, bool Twig, int Size = 256);
// the relief of the bark (not of the twigs) as a map of normals in the space of the texture, x along u, y up v, z out of the bark,
// each 0..255 for -1..1: tiling as bark_image() and over the same texels (treegenx.detail)
image BarkNormals(species const &profile, int size = 256);
// a leaf or a needle in Colour, Size texels square
image leaf_image(species const &Species, glm::ivec3 const &Colour, int Size = 128);
// four leaves two by two, in the colours from First to Last, each Cell texels square: a leaf takes the one of its rank
image leaf_atlas(species const &Species, glm::ivec3 const &First, glm::ivec3 const &Last, int Cell = 128);

// the name of a texture of a species beside its models, without the extension: <id>_bark, <id>_twig, <id>_leaves0 ...
std::string texture_name(species const &Species, std::string_view Part);

// writes an uncompressed 24 bit TGA, aside first and renamed, so a texture half written is never read
bool write_tga(image const &Image, std::filesystem::path const &Path, std::string &Error);

} // namespace trees
