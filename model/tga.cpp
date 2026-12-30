/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "model/tga.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstring>

namespace tga
{

namespace
{

// the types of the images (byte 2 of the header)
constexpr int typeColour{2};
constexpr int typeGrey{3};
constexpr int typeColourRunLength{10};
constexpr int typeGreyRunLength{11};

bool isTaken(int const Type, int const BytesPerPixel)
{
	if (Type == typeColour || Type == typeColourRunLength)
	{
		return BytesPerPixel == 1 || BytesPerPixel == 3 || BytesPerPixel == 4;
	}
	return (Type == typeGrey || Type == typeGreyRunLength) && BytesPerPixel == 1;
}

// a texel of the file as bgra. past the end of the file it stays the last one read
struct TexelReader
{
	std::istream &file;
	int bytesPerPixel;
	std::array<unsigned char, 4> texel{255, 255, 255, 255}; // the alpha stays opaque for the images without it

	void next()
	{
		file.read(reinterpret_cast<char *>(texel.data()), bytesPerPixel);
		if (bytesPerPixel == 1)
		{
			texel[1] = texel[0];
			texel[2] = texel[0];
		}
	}
};

void readRunLength(TexelReader &Reader, std::vector<unsigned char> &Texels)
{
	std::size_t offset{0};
	do
	{
		std::byte packet{0};
		Reader.file.read(reinterpret_cast<char *>(&packet), 1);
		// the high bit tells a texel repeated from texels given one by one, the rest is their count less one
		bool const repeated{(packet & std::byte{0x80}) != std::byte{0}};
		auto const end{std::min(offset + (std::to_integer<std::size_t>(packet & std::byte{0x7f}) + 1) * 4, Texels.size())};
		if (repeated)
		{
			Reader.next();
		}
		for (; offset < end; offset += 4)
		{
			if (!repeated)
			{
				Reader.next();
			}
			std::memcpy(&Texels[offset], Reader.texel.data(), 4);
		}
	} while (offset < Texels.size() && Reader.file);
}

} // namespace

std::optional<Header> ReadHeader(std::istream &File)
{
	std::array<unsigned char, 18> bytes{};
	if (!File.read(reinterpret_cast<char *>(bytes.data()), bytes.size()))
	{
		return std::nullopt;
	}
	File.ignore(bytes[0]);

	int const type{bytes[2]};
	Header image;
	image.width = bytes[13] * 256u + bytes[12];
	image.height = bytes[15] * 256u + bytes[14];
	image.bytesPerPixel = bytes[16] / 8;
	image.runLength = type == typeColourRunLength || type == typeGreyRunLength;
	image.topFirst = (std::byte{bytes[17]} & std::byte{0x20}) != std::byte{0};
	if (image.width == 0 || image.height == 0 || !isTaken(type, image.bytesPerPixel))
	{
		return std::nullopt;
	}
	return image;
}

void ReadTexels(std::istream &File, Header const &Image, std::vector<unsigned char> &Texels)
{
	// 65535 by 65535 pixels don't fit an int
	Texels.resize(std::size_t{Image.width} * Image.height * 4);

	TexelReader reader{File, Image.bytesPerPixel};
	if (Image.runLength)
	{
		readRunLength(reader, Texels);
		return;
	}
	if (Image.bytesPerPixel == 4)
	{
		File.read(reinterpret_cast<char *>(Texels.data()), static_cast<std::streamsize>(Texels.size()));
		return;
	}
	for (std::size_t offset = 0; offset < Texels.size(); offset += 4)
	{
		reader.next();
		std::memcpy(&Texels[offset], reader.texel.data(), 4);
	}
}

} // namespace tga
