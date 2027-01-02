#include "stdafx.h"
#include "doctest.h"
#include "scene/heightmapterrain.h"

#include <filesystem>
#include <memory>
#include <string>

namespace {

std::shared_ptr<heightmap::chunk_data> chunk(int const X, std::string const &Origin, bool const By_hand) {
	auto const result{heightmap::chunk_data::make_flat({X, 0}, 5.f, 100.f)};
	result->origin = Origin;
	result->by_hand = By_hand;
	return result;
}

} // namespace

TEST_CASE("terrain chunks: where the ground came from is kept in the file, and may be missing from it") {
	auto const path{(std::filesystem::path{EU07_UNIT_TESTS_SCRATCH} / "origin_test.tch").string()};
	std::string error;
	REQUIRE(heightmap::write_pack(path, {0, 0}, {chunk(0, "2025_1.00_laser", false), chunk(1, heightmap::origin_service, true), chunk(2, "", false), chunk(3, "", true)}, true, &error));
	{
		heightmap::pack_file file;
		REQUIRE(file.open(path, &error));
		auto const of_year{file.read({0, 0})};
		REQUIRE(of_year != nullptr);
		CHECK(of_year->origin == "2025_1.00_laser");
		CHECK_FALSE(of_year->by_hand);
		CHECK(of_year->heights.front() == doctest::Approx(100.f));
		auto const shaped{file.read({1, 0})};
		REQUIRE(shaped != nullptr);
		CHECK(shaped->origin == heightmap::origin_service);
		CHECK(shaped->by_hand);
		// as the terrain made before: nothing is known of it
		auto const old{file.read({2, 0})};
		REQUIRE(old != nullptr);
		CHECK(old->origin.empty());
		CHECK_FALSE(old->by_hand);
		CHECK(file.read({3, 0})->by_hand);
		// another spacing of the points is the same ground
		CHECK(of_year->resampled(2.f)->origin == "2025_1.00_laser");
	}
	std::filesystem::remove(path);
}
