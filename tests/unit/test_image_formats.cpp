// the image formats stb_image decodes (stb/stb_image.c): those the game and the editor read (png, jpg, bmp, tga, gif). a file
// is decoded by what its content says it is, whatever its extension, so the decoders of the other formats aren't built in

#include "stdafx.h"
#include "doctest.h"

#include "stb/stb_image.h"
#include "stb/stb_image_write.h"

#include <array>
#include <cstdint>
#include <string_view>
#include <utility>
#include <vector>

namespace {

using bytes = std::vector<std::uint8_t>;

void append(void *Target, void *Data, int const Size) {
	auto const *data{static_cast<std::uint8_t const *>(Data)};
	auto &target{*static_cast<bytes *>(Target)};
	target.insert(target.end(), data, data + Size);
}

// a picture of 2 by 2 pixels: red, green, blue, white
std::array<std::uint8_t, 2 * 2 * 3> const picture{255, 0, 0, 0, 255, 0, 0, 0, 255, 255, 255, 255};

// the width and the height of what stb_image decodes of Data, 0 x 0 when it decodes nothing
std::pair<int, int> decoded(bytes const &Data) {
	int width{0};
	int height{0};
	int components{0};
	auto *pixels{stbi_load_from_memory(Data.data(), static_cast<int>(Data.size()), &width, &height, &components, 4)};
	if (pixels == nullptr) {
		return {0, 0};
	}
	stbi_image_free(pixels);
	return {width, height};
}

bytes from_text(std::string_view const Text) {
	return {Text.begin(), Text.end()};
}

} // namespace

TEST_CASE("image formats: the formats the game reads are decoded") {
	bytes png;
	REQUIRE(stbi_write_png_to_func(append, &png, 2, 2, 3, picture.data(), 2 * 3) != 0);
	CHECK(decoded(png) == std::pair{2, 2});
	bytes jpg;
	REQUIRE(stbi_write_jpg_to_func(append, &jpg, 2, 2, 3, picture.data(), 90) != 0);
	CHECK(decoded(jpg) == std::pair{2, 2});
	bytes bmp;
	REQUIRE(stbi_write_bmp_to_func(append, &bmp, 2, 2, 3, picture.data()) != 0);
	CHECK(decoded(bmp) == std::pair{2, 2});
	bytes tga;
	REQUIRE(stbi_write_tga_to_func(append, &tga, 2, 2, 3, picture.data()) != 0);
	CHECK(decoded(tga) == std::pair{2, 2});
	// one pixel, the clips of the editor's tutorial are gif
	bytes const gif{0x47, 0x49, 0x46, 0x38, 0x39, 0x61, 0x01, 0x00, 0x01, 0x00, 0x80, 0x00, 0x00, 0x00, 0x00,
	                0x00, 0xff, 0xff, 0xff, 0x21, 0xf9, 0x04, 0x01, 0x00, 0x00, 0x00, 0x00, 0x2c, 0x00, 0x00,
	                0x00, 0x00, 0x01, 0x00, 0x01, 0x00, 0x00, 0x02, 0x02, 0x44, 0x01, 0x00, 0x3b};
	CHECK(decoded(gif) == std::pair{1, 1});
}

TEST_CASE("image formats: the other formats aren't, whatever the file is named") {
	// pnm: one red pixel
	auto pnm{from_text("P6\n1 1\n255\n")};
	pnm.insert(pnm.end(), {255, 0, 0});
	CHECK(decoded(pnm) == std::pair{0, 0});
	// radiance hdr: one pixel
	auto hdr{from_text("#?RADIANCE\nFORMAT=32-bit_rle_rgbe\n\n-Y 1 +X 1\n")};
	hdr.insert(hdr.end(), {128, 128, 128, 129});
	CHECK(decoded(hdr) == std::pair{0, 0});
	// photoshop: one pixel of 3 channels, not compressed
	bytes const psd{'8', 'B', 'P', 'S', 0, 1, 0, 0, 0, 0, 0, 0, // signature, version, reserved
	                0, 3,                                        // channels
	                0, 0, 0, 1, 0, 0, 0, 1,                      // height, width
	                0, 8, 0, 3,                                  // depth, rgb
	                0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,          // colour mode data, image resources, layers
	                0, 0,                                        // not compressed
	                255, 0, 0};
	CHECK(decoded(psd) == std::pair{0, 0});
}
