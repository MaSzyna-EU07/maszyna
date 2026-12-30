#include "stdafx.h"
#include "doctest.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include "environment/watermap.h"

namespace {

// the two triangles of a rectangle of water
void add_rectangle(std::vector<water_map::triangle> &Water, glm::dvec2 const &Low, glm::dvec2 const &High, float const Level) {
	glm::dvec2 const b{High.x, Low.y};
	glm::dvec2 const d{Low.x, High.y};
	Water.emplace_back(Low, b, High, Level);
	Water.emplace_back(Low, High, d, Level);
}

// the distance of a point from a rectangle, 0 within it
double rectangle_distance(glm::dvec2 const &Point, glm::dvec2 const &Low, glm::dvec2 const &High) {
	auto const outside{glm::max(glm::max(Low - Point, Point - High), glm::dvec2{0.0})};
	return glm::length(outside);
}

} // namespace

TEST_CASE("water map: without water every cell is as far from it as the map reaches") {
	water_map map{64, 8.f, 300.f};
	map.build({1000.0, -2000.0}, {});
	CHECK(map.water_cells() == 0);
	for (auto const &cell : map.cells()) {
		CHECK(cell.distance == 300.f);
		CHECK(cell.level == 0.f);
	}
	CHECK(map.sample({1000.0, -2000.0}).distance == 300.f);
}

TEST_CASE("water map: the map lies around the place it was made for, on the lines between the cells") {
	water_map map{64, 8.f, 300.f};
	map.build({1003.0, -2005.0}, {});
	CHECK(map.size() == doctest::Approx(512.0));
	CHECK(map.corner().x == doctest::Approx(1000.0 - 256.0));
	CHECK(map.corner().y == doctest::Approx(-2008.0 - 256.0));
	CHECK(map.offset({1003.0, -2005.0}) < 8.0);
	CHECK(map.offset({1100.0, -2008.0}) == doctest::Approx(100.0));
}

TEST_CASE("water map: a pond is water within its outline and the distance grows away from it") {
	water_map map{128, 8.f, 400.f};
	std::vector<water_map::triangle> water;
	// its banks off the lines between the cells: a bank along such a line would take the cells on both sides of it
	glm::dvec2 const low{-38.0, -22.0};
	glm::dvec2 const high{54.0, 38.0};
	add_rectangle(water, low, high, 112.5f);
	map.build({0.0, 0.0}, water);
	// 12 by 8 cells of 8 m
	CHECK(map.water_cells() == 12 * 8);
	auto const cell{static_cast<double>(map.cell_size())};
	for (int z = 0; z < map.side(); ++z) {
		for (int x = 0; x < map.side(); ++x) {
			glm::dvec2 const middle{map.corner() + glm::dvec2{x + 0.5, z + 0.5} * cell};
			auto const &entry{map.cells()[static_cast<std::size_t>(z) * map.side() + x]};
			auto const exact{rectangle_distance(middle, low, high)};
			auto const distance{static_cast<double>(entry.distance)};
			CHECK(entry.level == 112.5f);
			if (exact == 0.0) {
				CHECK(distance == 0.0);
				continue;
			}
			// the distance is the one to the middle of the nearest cell of water, which lies 2 m within the banks here
			CHECK(distance >= std::min(exact, 400.0) - 0.01);
			CHECK(distance <= std::min(exact + 3.0, 400.0) + 0.01);
		}
	}
}

TEST_CASE("water map: the distance stops at the reach of the map") {
	water_map map{128, 8.f, 100.f};
	std::vector<water_map::triangle> water;
	add_rectangle(water, {-8.0, -8.0}, {8.0, 8.0}, 0.f);
	map.build({0.0, 0.0}, water);
	CHECK(map.sample({300.0, 0.0}).distance == 100.f);
	CHECK(map.sample({60.0, 0.0}).distance < 100.f);
}

TEST_CASE("water map: a stream narrower than a cell is kept along its whole length") {
	water_map map{128, 8.f, 400.f};
	std::vector<water_map::triangle> water;
	// 2 m wide, running askew across the cells
	glm::dvec2 const start{-300.0, -170.0};
	glm::dvec2 const end{310.0, 215.0};
	auto const along{glm::normalize(end - start)};
	glm::dvec2 const across{-along.y, along.x};
	water.emplace_back(start - across, end - across, end + across, 87.f);
	water.emplace_back(start - across, end + across, start + across, 87.f);
	map.build({0.0, 0.0}, water);
	CHECK(map.water_cells() > 0);
	// nowhere along the stream is the water farther than the cell next door, the one across the corner included
	for (int step = 0; step <= 100; ++step) {
		auto const point{glm::mix(start, end, step / 100.0)};
		CHECK(map.sample(point).distance < 11.4f);
		CHECK(map.sample(point).level == 87.f);
	}
	// and 100 m off it the distance is 100 m, within a cell
	auto const aside{glm::mix(start, end, 0.5) + across * 100.0};
	CHECK(map.sample(aside).distance == doctest::Approx(100.f).epsilon(0.08));
}

TEST_CASE("water map: every place takes the level of the water nearest to it") {
	water_map map{128, 8.f, 400.f};
	std::vector<water_map::triangle> water;
	add_rectangle(water, {-200.0, -40.0}, {-120.0, 40.0}, 95.f);
	add_rectangle(water, {120.0, -40.0}, {200.0, 40.0}, 140.f);
	map.build({0.0, 0.0}, water);
	CHECK(map.sample({-160.0, 0.0}).distance == 0.f);
	CHECK(map.sample({-160.0, 0.0}).level == 95.f);
	CHECK(map.sample({160.0, 0.0}).level == 140.f);
	CHECK(map.sample({-60.0, 0.0}).level == 95.f);
	CHECK(map.sample({60.0, 0.0}).level == 140.f);
	CHECK(map.sample({-60.0, 300.0}).level == 95.f);
	CHECK(map.sample({60.0, -300.0}).level == 140.f);
}

TEST_CASE("water map: water away from the map, flat triangles and broken numbers do no harm") {
	water_map map{64, 8.f, 300.f};
	std::vector<water_map::triangle> water;
	add_rectangle(water, {5000.0, 5000.0}, {5100.0, 5100.0}, 10.f);
	auto const nan{std::nan("")};
	water.push_back(water_map::triangle{{nan, 0.0}, {10.0, nan}, {0.0, 10.0}, 20.f});
	map.build({0.0, 0.0}, water);
	CHECK(map.water_cells() == 0);
	// a triangle with no area is still a line of water
	water.push_back(water_map::triangle{{-100.0, 4.0}, {0.0, 4.0}, {100.0, 4.0}, 30.f});
	// and water partly over the edge is kept where it is within
	add_rectangle(water, {200.0, -40.0}, {600.0, 40.0}, 40.f);
	map.build({0.0, 0.0}, water);
	CHECK(map.sample({0.0, 4.0}).distance == 0.f);
	CHECK(map.sample({0.0, 4.0}).level == 30.f);
	CHECK(map.sample({240.0, 0.0}).distance == 0.f);
	CHECK(map.sample({240.0, 0.0}).level == 40.f);
	// outside the map nothing is known
	CHECK(map.sample({400.0, 0.0}).distance == 300.f);
}

TEST_CASE("water map: built again elsewhere it forgets the water it held") {
	water_map map{64, 8.f, 300.f};
	std::vector<water_map::triangle> water;
	add_rectangle(water, {-38.0, -38.0}, {38.0, 38.0}, 50.f);
	map.build({0.0, 0.0}, water);
	CHECK(map.water_cells() == 100);
	map.build({160.0, 0.0}, water);
	CHECK(map.water_cells() == 100);
	CHECK(map.sample({0.0, 0.0}).distance == 0.f);
	map.build({160.0, 0.0}, {});
	CHECK(map.water_cells() == 0);
	CHECK(map.sample({0.0, 0.0}).distance == 300.f);
	map.build({0.0, 0.0}, water);
	map.clear();
	CHECK(map.water_cells() == 0);
}

namespace {

double segment_distance(glm::dvec2 const &Point, glm::dvec2 const &A, glm::dvec2 const &B) {
	auto const along{B - A};
	auto const length2{glm::dot(along, along)};
	auto const share{length2 > 0.0 ? glm::clamp(glm::dot(Point - A, along) / length2, 0.0, 1.0) : 0.0};
	return glm::length(Point - (A + along * share));
}

// the distance of a point from a triangle, 0 within it
double triangle_distance(glm::dvec2 const &Point, water_map::triangle const &Triangle) {
	auto const side = [&Point](glm::dvec2 const &A, glm::dvec2 const &B) { return (B.x - A.x) * (Point.y - A.y) - (B.y - A.y) * (Point.x - A.x); };
	auto const ab{side(Triangle.a, Triangle.b)};
	auto const bc{side(Triangle.b, Triangle.c)};
	if (auto const ca{side(Triangle.c, Triangle.a)}; ((ab > 0.0) && (bc > 0.0) && (ca > 0.0)) || ((ab < 0.0) && (bc < 0.0) && (ca < 0.0)))
		return 0.0;
	return std::min({segment_distance(Point, Triangle.a, Triangle.b), segment_distance(Point, Triangle.b, Triangle.c), segment_distance(Point, Triangle.c, Triangle.a)});
}

// counts the cells of a row of the map the triangle is to mark, and those marked otherwise
void countRow(water_map const &map, water_map::triangle const &sliver, int const z, int &expected, int &wrong) {
	for (int x = 0; x < map.side(); ++x) {
		auto const middle{map.corner() + glm::dvec2{x + 0.5, z + 0.5} * 8.0};
		auto const distance{triangle_distance(middle, sliver)};
		// the cells right at the half of a cell go either way with the rounding
		if (std::abs(distance - 4.0) < 0.01)
			continue;
		auto const water{map.cells()[static_cast<std::size_t>(z) * 64 + static_cast<std::size_t>(x)].distance == 0.f};
		expected += (distance < 4.0 ? 1 : 0);
		wrong += (water != (distance < 4.0) ? 1 : 0);
	}
}

} // namespace

TEST_CASE("water map: long thin triangles lying askew mark the cells within half a cell of them, and no others") {
	// a sliver across the whole map, one reaching out of it, a line with no area, one along a row and one along a column
	std::vector<water_map::triangle> const slivers{
	    {{-250.3, -247.1}, {251.7, 249.4}, {247.9, 252.6}, 10.f},
	    {{-900.5, 430.2}, {40.6, -200.9}, {46.1, -194.3}, 20.f},
	    {{-201.3, 55.7}, {13.9, -88.2}, {229.1, -232.1}, 30.f},
	    {{-190.4, 101.3}, {203.8, 101.3}, {203.8, 103.9}, 40.f},
	    {{77.7, -160.2}, {79.9, -160.2}, {77.7, 213.6}, 50.f},
	};
	for (auto const &sliver : slivers) {
		water_map map{64, 8.f, 300.f};
		map.build({0.0, 0.0}, {sliver});
		auto expected{0};
		auto wrong{0};
		for (int z = 0; z < map.side(); ++z)
			countRow(map, sliver, z, expected, wrong);
		CAPTURE(sliver.level);
		CHECK(expected > 20);
		CHECK(wrong == 0);
	}
}
