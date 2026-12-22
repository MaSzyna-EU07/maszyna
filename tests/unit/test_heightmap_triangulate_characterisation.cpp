// characterisation of the ear clipping of the outlines of the surfaces cut out of the terrain (heightmap::triangulate): the
// winding of the outline, concave ones, degenerate corners, self-crossing outlines, which go as a fan once no ear is left

#include <cstdint>
#include <format>
#include <random>
#include <string>
#include <vector>

#include "stdafx.h"
#include "doctest.h"

#include "scene/heightmapterrain.h"

namespace {

using outline = std::vector<glm::dvec2>;

std::string dump(outline const &Outline) {
	std::string out;
	auto const indices{heightmap::triangulate(Outline)};
	for (std::size_t i = 0; i < indices.size(); ++i)
	{
		char const *separator{""};
		if (i > 0)
			separator = (i % 3 == 0) ? "," : " ";
		out += std::format("{}{}", separator, indices[i]);
	}
	return out;
}

// a polygon of the generator, the corners on a grid so that collinear and doubled ones turn up
outline randomOutline(std::mt19937 &Random, std::size_t const Count) { // NOSONAR: seeded, deterministic test data
	outline result;
	for (std::size_t i = 0; i < Count; ++i)
	{
		// drawn in the order GCC and MSVC evaluated the arguments in, the second first, so the hash below stays; Clang evaluates them
		// the other way round
		auto const second{static_cast<double>(Random() % 9) - 4.0};
		auto const first{static_cast<double>(Random() % 9) - 4.0};
		result.emplace_back(first, second);
	}
	return result;
}

} // namespace

TEST_CASE("triangulate: simple outlines") {
	CHECK(dump({}) == "");
	CHECK(dump({{0, 0}, {1, 0}}) == "");
	CHECK(dump({{0, 0}, {1, 0}, {0, 1}}) == "0 1 2");
	CHECK(dump({{0, 0}, {0, 1}, {1, 0}}) == "2 1 0");
	CHECK(dump({{0, 0}, {1, 0}, {1, 1}, {0, 1}}) == "3 0 1,1 2 3");
	CHECK(dump({{0, 0}, {0, 1}, {1, 1}, {1, 0}}) == "0 3 2,2 1 0");
	CHECK(dump({{0, 0}, {1, 0}, {2, 0}}) == "0 1 2");
}

TEST_CASE("triangulate: concave, degenerate and self-crossing outlines") {
	CHECK(dump({{0, 0}, {4, 0}, {4, 1}, {1, 1}, {1, 4}, {0, 4}}) == "0 1 2,0 2 3,5 0 3,3 4 5");
	CHECK(dump({{0, 0}, {2, 0}, {1, 1}, {2, 2}, {0, 2}}) == "0 1 2,4 0 2,2 3 4");
	CHECK(dump({{0, 0}, {1, 1}, {1, 0}, {0, 1}}) == "3 0 1,1 2 3");
	CHECK(dump({{0, 0}, {1, 0}, {2, 0}, {2, 1}, {0, 1}}) == "4 0 1,4 1 2,2 3 4");
	CHECK(dump({{0, 0}, {1, 0}, {1, 0}, {1, 1}, {0, 1}}) == "3 4 0,0 1 2,0 2 3");
	CHECK(dump({{0, 0}, {2, 0}, {2, 2}, {1, 1}, {1, 3}, {0, 2}}) == "1 2 3,0 1 3,5 0 3,3 4 5");
	CHECK(dump({{0, 0}, {3, 0}, {3, 3}, {0, 3}, {1, 1}, {2, 1}, {2, 2}, {1, 2}}) == "4 5 6,4 6 7,3 4 7,7 0 1,7 1 2,2 3 7");
}

TEST_CASE("triangulate: random outlines") {
	std::mt19937 random{12345}; // NOSONAR: seeded, deterministic test data
	std::uint64_t hash{1469598103934665603ULL};
	for (int round = 0; round < 400; ++round) {
		auto const text{dump(randomOutline(random, 3 + random() % 10))};
		for (auto const c : text) {
			hash ^= static_cast<unsigned char>(c);
			hash *= 1099511628211ULL;
		}
		hash ^= 0x2c;
		hash *= 1099511628211ULL;
	}
	CHECK(hash == 8873827235998291015ULL);
}
