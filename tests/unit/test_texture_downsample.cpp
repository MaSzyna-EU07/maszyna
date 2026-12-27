#include "stdafx.h"
#include "doctest.h"

#include "model/Texture.h"

#include <cstdint>
#include <vector>

namespace {

// an image of columns, each of a shade of its own: 40 for the first two, 80 for the next two and so on
std::vector<std::uint8_t> columns(std::size_t const Width, std::size_t const Height, std::size_t const Components) {
	std::vector<std::uint8_t> result;
	for (std::size_t row = 0; row < Height; ++row)
		for (std::size_t column = 0; column < Width; ++column)
			result.insert(result.end(), Components, static_cast<std::uint8_t>(40 * (column / 2 + 1)));
	return result;
}

} // namespace

TEST_CASE("texture downsampling: the columns of an image of an odd width stay upright") {
	for (std::size_t const width : {4, 5}) {
		CAPTURE(width);
		auto rgba{columns(width, 6, 4)};
		downsample<glm::tvec4<std::uint8_t>>(4, 6, width, rgba.data());
		auto rgb{columns(width, 6, 3)};
		downsample<glm::tvec3<std::uint8_t>>(4, 6, width, rgb.data());
		for (std::size_t row = 0; row < 3; ++row) {
			CAPTURE(row);
			CHECK(rgba[row * 2 * 4] == 40);
			CHECK(rgba[row * 2 * 4 + 4] == 80);
			CHECK(rgb[row * 2 * 3] == 40);
			CHECK(rgb[row * 2 * 3 + 3] == 80);
		}
	}
}
