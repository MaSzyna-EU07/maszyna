#include "stdafx.h"
#include "doctest.h"

#include "world/roadendloop.h"

#include <array>

// the loop a road vehicle turns back along where its road ends, kept off the rails (world/roadendloop.h)

namespace {

using road_end_loop::Rail;

// a road going along +x up to the zero
glm::dvec2 const end{0.0, 0.0};
glm::dvec2 const forward{1.0, 0.0};

// a track across the road, its axis that far ahead of the end
Rail across(double const Ahead) { return {{Ahead, -100.0}, {Ahead, 100.0}}; }

double reach(Rail const &Piece) { return road_end_loop::Reach(end, forward, std::array{Piece}); }

} // namespace

TEST_CASE("road end loop: the full size with no rails in the way") {
	CHECK(road_end_loop::Reach(end, forward, {}) == road_end_loop::Fullreach);
	CHECK(reach(across(60.0)) == road_end_loop::Fullreach);
	// behind the end, and beside the loop
	CHECK(reach(across(-10.0)) == road_end_loop::Fullreach);
	CHECK(reach({{-100.0, 20.0}, {100.0, 20.0}}) == road_end_loop::Fullreach);
	// a piece of track which ends short of the road
	CHECK(reach({{20.0, 30.0}, {20.0, 100.0}}) == road_end_loop::Fullreach);
}

TEST_CASE("road end loop: stays short of a track across the road") {
	// the road of Tomaszewo cut 15 m short of the tracks
	CHECK(reach(across(15.0)) == doctest::Approx(10.0));
	for (auto const ahead : {12.0, 20.0, 27.5, 44.0}) {
		auto const found{reach(across(ahead))};
		CHECK(found <= ahead - road_end_loop::Clearance);
		CHECK(found > ahead - road_end_loop::Clearance - 1.01);
	}
}

TEST_CASE("road end loop: the nearest of several tracks counts") {
	CHECK(road_end_loop::Reach(end, forward, std::array{across(35.0), across(20.0)}) == reach(across(20.0)));
}

TEST_CASE("road end loop: the sides of the loop keep off a track beside the road as well") {
	// the loop goes 8.9 m aside at its full size
	auto const beside{reach({{-100.0, 10.0}, {100.0, 10.0}})};
	CHECK(beside < road_end_loop::Fullreach);
	CHECK(beside == reach({{-100.0, -10.0}, {100.0, -10.0}}));
}

TEST_CASE("road end loop: the least size where the rails are at the end of the road") {
	CHECK(reach(across(3.0)) == road_end_loop::Leastreach);
	CHECK(reach(across(0.0)) == road_end_loop::Leastreach);
}

TEST_CASE("road end loop: slower on a smaller loop") {
	CHECK(road_end_loop::Speed(road_end_loop::Fullreach) == doctest::Approx(20.0));
	CHECK(road_end_loop::Speed(10.0) == doctest::Approx(10.0));
	CHECK(road_end_loop::Speed(road_end_loop::Leastreach) == doctest::Approx(8.0));
}
