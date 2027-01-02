/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the image a Python screen drew, taken straight from the memory of Pillow rather than through a copy made by python. Pillow
// (its recent versions) shows it through the Arrow C data interface: https://arrow.apache.org/docs/format/CDataInterface.html

#include <cstddef>
#include <cstdint>
#include <span>

namespace python_image
{

// the two structures of the interface, laid out as it says
struct ArrowSchema
{
	char const *format;
	char const *name;
	char const *metadata;
	std::int64_t flags;
	std::int64_t childCount;
	ArrowSchema **children;
	ArrowSchema *dictionary;
	void (*release)(ArrowSchema *);
	void *privateData;
};

struct ArrowArray
{
	std::int64_t length;
	std::int64_t nullCount;
	std::int64_t offset;
	std::int64_t bufferCount;
	std::int64_t childCount;
	void const **buffers;
	ArrowArray **children;
	ArrowArray *dictionary;
	void (*release)(ArrowArray *);
	void *privateData;
};

// whether there is an image to be uploaded: Bytes of memory with all its pixels, of 4 bytes each. A screen whose script failed the first
// time has none yet, and a texture can't be made without a size
bool IsImage(int Width, int Height, std::size_t Bytes);

// the pixels of an image of 4 bytes a pixel, row by row from the top without gaps; nullptr when the memory shown is anything else
std::uint8_t const *FindPixels(ArrowSchema const &Schema, ArrowArray const &Array, int Width, int Height);

// copies such pixels bottom row first, as the texture takes them. Opaque: the fourth byte becomes 255, for an image without
// transparency, where Pillow leaves anything in it. Target takes Width * Height * 4 bytes. returns: whether that changed anything in Target
bool CopyFlipped(std::uint8_t const *Pixels, int Width, int Height, bool Opaque, std::span<char> Target);

} // namespace python_image
