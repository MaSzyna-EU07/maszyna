#include "stdafx.h"
#include "doctest.h"
#include "model/tga.h"

#include <sstream>
#include <string>
#include <vector>

// the tga files as the textures read them: truecolour and greyscale, plain and run length encoded, whole and cut short
namespace
{
using Bytes = std::vector<unsigned char>;

// a file of an image of the given type, with an id of 3 bytes between the header and the data
Bytes tgaFile(unsigned char const Type, unsigned char const Width, unsigned char const Height, unsigned char const Bits, Bytes const &Data)
{
	Bytes file{3, 0, Type, 0, 0, 0, 0, 0, 0, 0, 0, 0, Width, 0, Height, 0, Bits, 0, 'i', 'd', '!'};
	file.insert(file.end(), Data.begin(), Data.end());
	return file;
}

std::istringstream streamOf(Bytes const &File)
{
	return std::istringstream(std::string(File.begin(), File.end()));
}

bool taken(Bytes const &File)
{
	auto stream{streamOf(File)};
	return tga::ReadHeader(stream).has_value();
}

// the texels of a file the header of which has to be a good one
Bytes decoded(Bytes const &File)
{
	auto stream{streamOf(File)};
	auto const header{tga::ReadHeader(stream)};
	REQUIRE(header.has_value());
	Bytes texels;
	tga::ReadTexels(stream, *header, texels);
	return texels;
}
} // namespace

TEST_CASE("tga: a greyscale image gives its grey to all the colours, opaque")
{
	CHECK(decoded(tgaFile(3, 2, 2, 8, {0, 10, 128, 255})) == Bytes{0, 0, 0, 255, 10, 10, 10, 255, 128, 128, 128, 255, 255, 255, 255, 255});
}

TEST_CASE("tga: a run length encoded greyscale image")
{
	// three texels of 7, then two given one by one, then one of 9
	CHECK(decoded(tgaFile(11, 3, 2, 8, {0x82, 7, 0x01, 20, 30, 0x80, 9})) ==
	      Bytes{7, 7, 7, 255, 7, 7, 7, 255, 7, 7, 7, 255, 20, 20, 20, 255, 30, 30, 30, 255, 9, 9, 9, 255});
}

TEST_CASE("tga: the truecolour images")
{
	Bytes const twoTexels{1, 2, 3, 255, 4, 5, 6, 255};
	Bytes const translucent{1, 2, 3, 40, 1, 2, 3, 40, 5, 6, 7, 80};
	SUBCASE("plain, 24 bits")
	{
		CHECK(decoded(tgaFile(2, 2, 1, 24, {1, 2, 3, 4, 5, 6})) == twoTexels);
	}
	SUBCASE("plain, 32 bits")
	{
		CHECK(decoded(tgaFile(2, 3, 1, 32, translucent)) == translucent);
	}
	SUBCASE("plain, 8 bits")
	{
		CHECK(decoded(tgaFile(2, 2, 1, 8, {8, 9})) == Bytes{8, 8, 8, 255, 9, 9, 9, 255});
	}
	SUBCASE("run length encoded, 24 bits")
	{
		CHECK(decoded(tgaFile(10, 2, 1, 24, {0x01, 1, 2, 3, 4, 5, 6})) == twoTexels);
	}
	SUBCASE("run length encoded, 32 bits")
	{
		CHECK(decoded(tgaFile(10, 3, 1, 32, {0x81, 1, 2, 3, 40, 0x00, 5, 6, 7, 80})) == translucent);
	}
}

TEST_CASE("tga: the header")
{
	auto file{tgaFile(3, 5, 7, 8, {})};
	file[13] = 1;
	file[17] = 0x20;
	auto stream{streamOf(file)};
	auto const header{tga::ReadHeader(stream)};
	REQUIRE(header.has_value());
	CHECK(header->width == 261);
	CHECK(header->height == 7);
	CHECK(header->bytesPerPixel == 1);
	CHECK(header->topFirst);
	CHECK_FALSE(header->runLength);
}

TEST_CASE("tga: the images the game doesn't take")
{
	CHECK(taken(tgaFile(3, 1, 1, 8, {0})));
	CHECK_FALSE(taken(tgaFile(3, 1, 1, 16, {0, 0}))); // grey with alpha
	CHECK_FALSE(taken(tgaFile(11, 1, 1, 24, {0, 0, 0, 0})));
	CHECK_FALSE(taken(tgaFile(1, 1, 1, 8, {0}))); // with a palette
	CHECK_FALSE(taken(tgaFile(2, 1, 1, 16, {0, 0})));
	CHECK_FALSE(taken(tgaFile(3, 0, 1, 8, {})));
	CHECK_FALSE(taken(tgaFile(3, 1, 0, 8, {})));
	CHECK_FALSE(taken({}));
	auto cut{tgaFile(3, 1, 1, 8, {0})};
	cut.resize(17);
	CHECK_FALSE(taken(cut));
}

TEST_CASE("tga: a file cut short gives an image of the full size")
{
	SUBCASE("plain: the last texel read goes on")
	{
		CHECK(decoded(tgaFile(3, 4, 1, 8, {50, 60})) == Bytes{50, 50, 50, 255, 60, 60, 60, 255, 60, 60, 60, 255, 60, 60, 60, 255});
	}
	SUBCASE("run length encoded: the packets missing leave the texels empty")
	{
		// the packet read past the end of the file still counts as one texel
		CHECK(decoded(tgaFile(11, 4, 1, 8, {0x81, 50})) == Bytes{50, 50, 50, 255, 50, 50, 50, 255, 50, 50, 50, 255, 0, 0, 0, 0});
	}
	SUBCASE("cut in the id")
	{
		auto file{tgaFile(3, 1, 1, 8, {})};
		file.resize(19);
		CHECK(decoded(file).size() == 4);
	}
}

TEST_CASE("tga: a run past the end of the image is cut there")
{
	CHECK(decoded(tgaFile(11, 2, 1, 8, {0xff, 70})) == Bytes{70, 70, 70, 255, 70, 70, 70, 255});
	CHECK(decoded(tgaFile(11, 2, 1, 8, {0x7f, 70, 80, 90, 100})) == Bytes{70, 70, 70, 255, 80, 80, 80, 255});
	CHECK(decoded(tgaFile(10, 2, 1, 24, {0xff, 1, 2, 3})) == Bytes{1, 2, 3, 255, 1, 2, 3, 255});
}
