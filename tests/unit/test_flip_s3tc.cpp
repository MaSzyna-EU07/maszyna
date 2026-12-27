// characterisation of the turning of the compressed textures (DXT1, DXT3, DXT5) upside down as they are read from a .dds file
// (rendering/flip-s3tc.h, used by model/Texture.cpp)

#include "stdafx.h"
#include "doctest.h"

#include <array>
#include <concepts>
#include <cstdint>
#include <cstring>
#include <vector>

namespace {
// the functions of the header aren't inline: here they're of this file alone, whatever else the tests are linked with
#include "rendering/flip-s3tc.h"

using Bytes = std::vector<std::uint8_t>;

Bytes joined(std::vector<Bytes> const &Blocks) {
	Bytes result;
	for (auto const &block : Blocks)
		result.insert(result.end(), block.begin(), block.end());
	return result;
}

Bytes flipped(Bytes Image, int const Width, int const Height, std::invocable<char *, int, int> auto const &Flip) {
	// a guard after the image, which has to stay
	Image.insert(Image.end(), 16, 0xee);
	Flip(reinterpret_cast<char *>(Image.data()), Width, Height);
	CHECK(std::vector(Image.end() - 16, Image.end()) == Bytes(16, 0xee));
	Image.resize(Image.size() - 16);
	return Image;
}

// a block of DXT1: two colours, then a byte for each of its 4 rows of texels; Number tells the blocks apart
Bytes colours(std::uint8_t const Number) {
	return {Number, 0x10, 0x20, 0x30, 0x01, 0x02, 0x03, 0x04};
}
Bytes coloursTurned(std::uint8_t const Number) {
	return {Number, 0x10, 0x20, 0x30, 0x04, 0x03, 0x02, 0x01};
}

// the 12 bits of the alpha of every row of a DXT5 block, the first row in the lowest bits, after its two alphas
Bytes alphas(std::array<std::uint64_t, 4> const &Rows) {
	auto const bits{Rows[0] | Rows[1] << 12 | Rows[2] << 24 | Rows[3] << 36};
	Bytes result{0xa0, 0xa1};
	for (int byte = 0; byte < 6; ++byte)
		result.push_back(static_cast<std::uint8_t>(bits >> (8 * byte)));
	return result;
}

} // namespace

TEST_CASE("texture flip: the rows of a DXT1 block change places, its colours stay") {
	CHECK(flipped(joined({colours(1), colours(2)}), 4, 8, flip_s3tc::flip_dxt1_image) == joined({coloursTurned(2), coloursTurned(1)}));

	flip_s3tc::dxt1_block block;
	auto const data{colours(7)};
	std::memcpy(&block, data.data(), sizeof(block));
	flip_s3tc::flip_dxt1_block(&block);
	Bytes after(8);
	std::memcpy(after.data(), &block, sizeof(block));
	CHECK(after == coloursTurned(7));
}

TEST_CASE("texture flip: the alpha of DXT3 goes with its rows, two bytes a row") {
	Bytes const alpha{0x11, 0x12, 0x21, 0x22, 0x31, 0x32, 0x41, 0x42};
	Bytes const alphaTurned{0x41, 0x42, 0x31, 0x32, 0x21, 0x22, 0x11, 0x12};
	Bytes const clear(8, 0);
	CHECK(flipped(joined({alpha, colours(1), clear, colours(2)}), 4, 8, flip_s3tc::flip_dxt23_image) == joined({clear, coloursTurned(2), alphaTurned, coloursTurned(1)}));
}

TEST_CASE("texture flip: the alpha of DXT5 goes with its rows, 12 bits a row, the two alphas of the block stay") {
	auto const first{alphas({0x123, 0x456, 0x789, 0xabc})};
	auto const firstTurned{alphas({0xabc, 0x789, 0x456, 0x123})};
	auto const second{alphas({0xfff, 0x000, 0x0f0, 0x801})};
	auto const secondTurned{alphas({0x801, 0x0f0, 0x000, 0xfff})};
	CHECK(flipped(joined({first, colours(1), second, colours(2)}), 4, 8, flip_s3tc::flip_dxt45_image) == joined({secondTurned, coloursTurned(2), firstTurned, coloursTurned(1)}));
}

TEST_CASE("texture flip: the blocks keep their columns, a size which isn't whole blocks is rounded up to them") {
	// 6 x 14 texels: 2 x 4 blocks
	auto const image{joined({colours(1), colours(2), colours(3), colours(4), colours(5), colours(6), colours(7), colours(8)})};
	CHECK(flipped(image, 6, 14, flip_s3tc::flip_dxt1_image) ==
	      joined({coloursTurned(7), coloursTurned(8), coloursTurned(5), coloursTurned(6), coloursTurned(3), coloursTurned(4), coloursTurned(1), coloursTurned(2)}));
}

TEST_CASE("texture flip: the middle row of an odd number of rows of blocks isn't turned") {
	// so it is now: the last levels of detail (4 texels high) and the strip in the middle of a texture 12 or 20 texels high stay as
	// they were in the file, though their texels should change places as well
	CHECK(flipped(colours(1), 4, 4, flip_s3tc::flip_dxt1_image) == colours(1));
	CHECK(flipped(joined({colours(1), colours(2), colours(3)}), 4, 12, flip_s3tc::flip_dxt1_image) == joined({coloursTurned(3), colours(2), coloursTurned(1)}));
	auto const block{joined({alphas({1, 2, 3, 4}), colours(1)})};
	CHECK(flipped(block, 4, 4, flip_s3tc::flip_dxt23_image) == block);
	CHECK(flipped(block, 4, 4, flip_s3tc::flip_dxt45_image) == block);
}
