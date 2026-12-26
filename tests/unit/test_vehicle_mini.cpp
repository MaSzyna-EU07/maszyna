#include "stdafx.h"
#include "doctest.h"
#include "rendering/common/vehiclemini.h"

#include <array>
#include <limits>
#include <vector>

TEST_CASE("vehicle mini: a rail vehicle keeps the scale of the miniatures drawn by hand") {
	// the EU07, 15.915 m, is 92 pixels wide at 30 rows
	auto const frame{vehicle_mini::MakeFrame(15.915, 4.4, true, 30)};
	CHECK(frame.size.x == 93);
	CHECK(frame.size.y == 30);
	auto const larger{vehicle_mini::MakeFrame(15.915, 4.4, true, 120)};
	CHECK(larger.size.x == doctest::Approx(4 * 92.8).epsilon(0.01));
	CHECK(larger.size.y == 120);
	CHECK(larger.bottom == doctest::Approx(frame.bottom));
}

TEST_CASE("vehicle mini: a flat wagon isn't drawn larger, a vehicle too high for the scale is fitted") {
	auto const flat{vehicle_mini::MakeFrame(14.0, 1.3, true, 120)};
	auto const common{vehicle_mini::MakeFrame(14.0, 4.0, true, 120)};
	CHECK(flat.size.x == common.size.x);
	auto const high{vehicle_mini::MakeFrame(14.0, 6.0, true, 120)};
	CHECK(high.bottom + 120 * high.metresPerPixel > 6.0);
}

TEST_CASE("vehicle mini: a road vehicle fills the height of the image") {
	auto const frame{vehicle_mini::MakeFrame(3.05, 1.35, false, 120)};
	auto const top{frame.bottom + 120 * frame.metresPerPixel};
	CHECK(top > 1.35);
	CHECK(top < 1.35 * 1.1);
}

TEST_CASE("vehicle mini: the alpha and the colour are taken out of the view over black and over white") {
	// nothing, something opaque, a pane letting through 3/4 of the light, brighter than white; the last one isn't a number
	auto const nan{std::numeric_limits<float>::quiet_NaN()};
	std::vector<float> black{0.f, 0.f, 0.f, 1.f, 0.5f, 0.2f, 2.f, 1.f, 0.05f, 0.1f, 0.15f, 1.f, nan, nan, nan, 1.f};
	std::vector<float> const white{1.f, 1.f, 1.f, 1.f, 0.5f, 0.2f, 2.f, 1.f, 0.8f, 0.85f, 0.9f, 1.f, nan, nan, nan, 1.f};
	auto const alpha{vehicle_mini::SplitAlpha(black, white)};
	REQUIRE(alpha.size() == 4);
	CHECK(alpha[0] == 0.f);
	CHECK(alpha[1] == 1.f);
	CHECK(alpha[2] == doctest::Approx(0.25f));
	CHECK(alpha[3] == 0.f);
	CHECK(black[6] == 2.f);
	CHECK(black[8] == doctest::Approx(0.2f));
	CHECK(black[10] == doctest::Approx(0.6f));
	CHECK(black[12] == 0.f);
}

TEST_CASE("vehicle mini: an edge is partly transparent and keeps its colour, the background takes it over") {
	// 3 pixels of 2 x 2 samples: half covered by red, empty, empty; what lies under the empty samples doesn't matter
	std::vector<std::uint8_t> colours(6 * 2 * 4, 0);
	std::vector<float> alpha(6 * 2, 0.f);
	for (auto const sample : {0, 6})
	{
		colours[sample * 4] = 255;
		alpha[sample] = 1.f;
	}
	auto const image{vehicle_mini::Resolve(colours, alpha, {3, 1}, 2)};
	REQUIRE(image.size() == 12);
	CHECK(image[0] == 255);
	CHECK(image[1] == 0);
	CHECK(image[3] == 128);
	CHECK(image[4] == 255);
	CHECK(image[7] == 0);
	CHECK(image[8] == 255);
	CHECK(image[11] == 0);
}

TEST_CASE("vehicle mini: the .bmp has 32 bits and the mask of the alpha") {
	std::array<std::uint8_t, 8> const image{10, 20, 30, 40, 50, 60, 70, 80};
	auto const file{vehicle_mini::EncodeBmp(image, {2, 1})};
	REQUIRE(file.size() == 14 + 108 + 8);
	CHECK(file[0] == 'B');
	CHECK(file[1] == 'M');
	CHECK(file[2] == file.size());
	CHECK(file[10] == 122);
	CHECK(file[14] == 108);
	CHECK(file[18] == 2);
	CHECK(file[22] == 1);
	CHECK(file[28] == 32);
	CHECK(file[30] == 3);
	CHECK(file[14 + 40 + 12 + 3] == 0xff);
	CHECK(std::vector<std::uint8_t>(file.end() - 8, file.end()) == std::vector<std::uint8_t>{30, 20, 10, 40, 70, 60, 50, 80});
}
