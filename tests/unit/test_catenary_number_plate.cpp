#include "stdafx.h"
#include "doctest.h"

#include "world/catenary_digits.h"
#include "world/catenary_numbers.h"

#include <cmath>
#include <vector>

// the number plate of a support (BN-69/9317-75): the yellow plate in its plane, the digits on it, within it, in front of it

namespace {

catenary::number_plate_frame flatFrame() {
	// the plate facing +z, its right +x, up +y, centred 1.5 m up
	return {{0.0, 1.5, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
}

double digitArea(int const digit) {
	auto const triangles{catenary::digit_triangles(digit)};
	double area{0.0};
	for (std::size_t k = 0; k + 5 < triangles.size(); k += 6) {
		area += 0.5 * ((triangles[k + 2] - triangles[k]) * (triangles[k + 5] - triangles[k + 1]) - (triangles[k + 3] - triangles[k + 1]) * (triangles[k + 4] - triangles[k]));
	}
	return area;
}

} // namespace

TEST_CASE("number plate: every digit has a shape, counter-clockwise, narrower than tall") {
	for (int digit = 0; digit < 10; ++digit) {
		CAPTURE(digit);
		CHECK(catenary::digit_triangles(digit).size() % 6 == 0);
		CHECK(digitArea(digit) > 0.1);
		CHECK(catenary::kDigitWidths[static_cast<std::size_t>(digit)] < 1.0f);
	}
	CHECK(catenary::digit_triangles(10).empty());
}

TEST_CASE("number plate: none without a number") {
	std::vector<catenary::solid_vertex> plate;
	std::vector<catenary::solid_vertex> digits;
	catenary::build_number_plate({}, flatFrame(), plate, digits);
	CHECK(plate.empty());
	CHECK(digits.empty());
}

TEST_CASE("number plate: 328 / 6 within the plate, digits in front of it") {
	std::vector<catenary::solid_vertex> plate;
	std::vector<catenary::solid_vertex> digits;
	catenary::build_number_plate({328, 6, false}, flatFrame(), plate, digits);
	REQUIRE(plate.size() == 6);
	REQUIRE(false == digits.empty());
	CHECK(digits.size() % 3 == 0);
	for (auto const &vertex : plate) {
		CHECK(std::abs(vertex.position.x) == doctest::Approx(0.5 * catenary::kNumberPlateWidth));
		CHECK(std::abs(vertex.position.y - 1.5) == doctest::Approx(0.5 * catenary::kNumberPlateHeight));
		CHECK(vertex.normal.z == doctest::Approx(1.0));
	}
	double top{-1e9};
	double bottom{1e9};
	for (auto const &vertex : digits) {
		CHECK(std::abs(vertex.position.x) <= 0.5 * catenary::kNumberPlateWidth - catenary::kNumberPlateMargin + 1e-9);
		CHECK(vertex.position.z == doctest::Approx(catenary::kNumberDigitLift));
		top = std::max(top, vertex.position.y);
		bottom = std::min(bottom, vertex.position.y);
	}
	CHECK(top < 1.5 + 0.5 * catenary::kNumberPlateHeight);
	CHECK(bottom > 1.5 - 0.5 * catenary::kNumberPlateHeight);
}

TEST_CASE("number plate: a long km gets smaller digits, both rows alike") {
	CHECK(catenary::number_digit_height({6, 2, false}) == doctest::Approx(catenary::kNumberDigitHeight));
	CHECK(catenary::number_digit_height({328, 6, false}) < catenary::kNumberDigitHeight);
	CHECK(catenary::number_digit_height({1234, 6, false}) < catenary::number_digit_height({328, 6, false}));
}
