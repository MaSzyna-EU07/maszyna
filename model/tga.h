/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <istream>
#include <optional>
#include <vector>

// the tga files the game takes: truecolour (types 2 and 10) and greyscale (types 3 and 11) images, plain or run length encoded.
// what the textures make of them is the matter of texture_source::load_TGA() (model/Texture.cpp). the code here knows nothing of
// opengl or vulkan, so that it can be tested on its own
namespace tga
{

struct Header
{
	unsigned int width{0};
	unsigned int height{0};
	int bytesPerPixel{0}; // 1, 3 or 4
	bool runLength{false}; // run length encoded
	bool topFirst{false}; // the first row of the file is the top one
};

// reads the header and skips the id after it, which leaves the stream at the texels. none for a file cut short in the header and
// for an image the game doesn't take
std::optional<Header> ReadHeader(std::istream &File);

// reads the texels, 4 bytes (bgra) each in the order of the rows of the file: a grey value goes to all the colours, and the images
// without alpha are opaque. a run is cut at the end of the image, and a file cut short still gives an image of the full size
void ReadTexels(std::istream &File, Header const &Image, std::vector<unsigned char> &Texels);

} // namespace tga
