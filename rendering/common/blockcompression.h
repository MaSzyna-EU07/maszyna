/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <span>
#include <vector>

namespace gfx
{

// the compressed formats an uncompressed image can be made into: bc1 (dxt1, 8 bytes a block of 4x4 texels, the colour only) and bc3
// (dxt5, 16 bytes a block, the colour of bc1 and the alpha of its own), and for the maps of values bc7 (16 bytes a block, all the
// channels together)
enum class BlockFormat
{
	bc1,
	bc3,
	bc7
};

// how the texels given to the compression are laid out, 4 bytes each
enum class TexelOrder
{
	rgba,
	bgra
};

// a block of 4x4 texels, rgba, the rows one after another
using TexelBlock = std::array<std::array<std::uint8_t, 4>, 16>;

// the colour of the texels of a block as a bc1 block, always of 4 colours (the alpha of the texels isn't looked at)
std::array<std::uint8_t, 8> EncodeBc1Block(TexelBlock const &Texels);
// the alpha of the texels of a block as the alpha block of bc3 (bc4)
std::array<std::uint8_t, 8> EncodeAlphaBlock(TexelBlock const &Texels);

// whether every texel of an image of 4 bytes per texel (the alpha last) is opaque
bool TexelsOpaque(std::span<std::uint8_t const> Texels);

// what the compression of an image with its mipmaps gives: the levels one after another, the largest first
struct CompressedImage
{
	std::vector<std::uint8_t> data;
	std::uint32_t levels{0};
};

// what the image to compress is and how it's compressed
struct CompressionSource
{
	std::span<std::uint8_t const> texels; // 4 bytes per texel, the rows one after another
	std::uint32_t width{0};
	std::uint32_t height{0};
	TexelOrder order{TexelOrder::rgba};
	BlockFormat format{BlockFormat::bc1};
	// the colour is srgb: the mipmaps average it in linear light, as the gpu does for an srgb image. the alpha is averaged as it is
	bool srgb{true};
	// once it's true the compression ends, with nothing made: a large image takes seconds
	std::atomic<bool> const *cancelled{nullptr};
};

// compresses an image and the whole chain of its mipmaps (down to 1x1, each half the size of the one before, rounded down), as the
// gpu makes it of a single level. the blocks at the right and bottom edges of a size not divisible by 4 repeat the last texels
CompressedImage CompressWithMipmaps(CompressionSource const &Source);

} // namespace gfx
