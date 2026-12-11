#include "stdafx.h"
#include "doctest.h"
#include "world/WayCrossing.h"

#include <cmath>
#include <numbers>
#include <vector>

namespace {

// a straight axis from From, Length metres along the plan direction of Angle [rad] off +z towards +x, a point each metre
std::vector<glm::dvec3> line(glm::dvec3 const &from, double const angle, double const length) {
	std::vector<glm::dvec3> points;
	auto const metres{static_cast<int>(std::floor(length + 1e-9))};
	for (int metre = 0; metre <= metres; ++metre) {
		auto const s{static_cast<double>(metre)};
		points.emplace_back(from.x + s * std::sin(angle), from.y, from.z + s * std::cos(angle));
	}
	return points;
}

waycrossing::Way way(std::vector<glm::dvec3> points, double const halfWidth) {
	return waycrossing::Way{std::move(points), halfWidth};
}

// a quarter of a circle of the radius from From, along +z at first, turning towards +x
std::vector<glm::dvec3> quarter(glm::dvec3 const &from, double const radius) {
	std::vector<glm::dvec3> points;
	auto const metres{static_cast<int>(std::floor(0.5 * std::numbers::pi * radius))};
	for (int metre = 0; metre <= metres; ++metre) {
		auto const turn{static_cast<double>(metre) / radius};
		points.emplace_back(from.x + radius * (1.0 - std::cos(turn)), from.y, from.z + radius * std::sin(turn));
	}
	return points;
}

} // namespace

TEST_CASE("a road across the rails at a right angle overlaps them over the width of both, with a point to spare at each side") {
	// the rails along z through the origin, the room of a train 1.70 m to each side; the road along x, 7 m wide
	auto const rails{way(line({0.0, 0.0, -50.0}, 0.0, 100.0), 1.7)};
	auto const road{way(line({-50.0, 0.0, 0.0}, 0.5 * std::numbers::pi, 100.0), 3.5)};
	auto const overlaps{waycrossing::FindOverlaps(rails, road, {})};
	REQUIRE(overlaps.size() == 1);
	auto const &overlap{overlaps.front()};
	// 5.2 m to each side of the crossing, rounded out to the points a metre apart
	CHECK(overlap.fromFirst == doctest::Approx(50.0 - 6.0));
	CHECK(overlap.toFirst == doctest::Approx(50.0 + 6.0));
	CHECK(overlap.fromSecond == doctest::Approx(50.0 - 6.0));
	CHECK(overlap.toSecond == doctest::Approx(50.0 + 6.0));
	CHECK(overlap.angle == doctest::Approx(0.5 * std::numbers::pi));
	CHECK(glm::length(overlap.point) < 1e-6);
	// the same seen from the road
	auto const turned{waycrossing::FindOverlaps(road, rails, {})};
	REQUIRE(turned.size() == 1);
	CHECK(turned.front().fromFirst == doctest::Approx(overlap.fromSecond));
}

TEST_CASE("a crossing at an acute angle overlaps longer, by the half widths over the sine of the angle") {
	auto const angle{std::numbers::pi / 6.0};
	auto const rails{way(line({0.0, 0.0, -50.0}, 0.0, 100.0), 1.7)};
	auto const road{way(line({-50.0 * std::sin(angle), 0.0, -50.0 * std::cos(angle)}, angle, 100.0), 3.0)};
	auto const overlaps{waycrossing::FindOverlaps(rails, road, {})};
	REQUIRE(overlaps.size() == 1);
	auto const reach{(1.7 + 3.0) / std::sin(angle)};
	CHECK(overlaps.front().fromFirst >= 50.0 - reach - 1.0);
	CHECK(overlaps.front().fromFirst <= 50.0 - reach + 1.0);
	CHECK(overlaps.front().toFirst >= 50.0 + reach - 1.0);
	CHECK(overlaps.front().toFirst <= 50.0 + reach + 1.0);
	CHECK(overlaps.front().angle == doctest::Approx(angle).epsilon(0.01));
}

TEST_CASE("ways side by side don't cross: near they run along each other, far they don't meet") {
	auto const rails{way(line({0.0, 0.0, 0.0}, 0.0, 100.0), 1.7)};
	// a tram track down the middle of a street: the rooms overlap all along, at no angle
	CHECK(waycrossing::FindOverlaps(rails, way(line({2.0, 0.0, 0.0}, 0.0, 100.0), 3.5), {}).empty());
	CHECK(waycrossing::FindOverlaps(rails, way(line({20.0, 0.0, 0.0}, 0.0, 100.0), 3.5), {}).empty());
	// nor a road running into the line at a shallower angle than the rules take
	CHECK(waycrossing::FindOverlaps(rails, way(line({-5.0, 0.0, 0.0}, 0.1, 100.0), 3.5), {}).empty());
}

TEST_CASE("a road ending at the side of another one, or short of it within the room of both, meets it there") {
	auto const main{way(line({0.0, 0.0, -50.0}, 0.0, 100.0), 3.5)};
	waycrossing::Rules rules;
	rules.sharedEnds = true;
	// a T junction: the side road ends on the axis of the main one
	auto const side{way(line({-30.0, 0.0, 0.0}, 0.5 * std::numbers::pi, 30.0), 3.0)};
	auto const touching{waycrossing::FindOverlaps(main, side, rules)};
	REQUIRE(touching.size() == 1);
	CHECK(touching.front().fromFirst == doctest::Approx(50.0 - 7.0));
	CHECK(touching.front().toFirst == doctest::Approx(50.0 + 7.0));
	CHECK(touching.front().toSecond == doctest::Approx(30.0));
	// ending 2 m short of the axis, the rooms still overlap
	auto const shorter{way(line({-30.0, 0.0, 0.0}, 0.5 * std::numbers::pi, 28.0), 3.0)};
	CHECK(waycrossing::FindOverlaps(main, shorter, rules).size() == 1);
	// ending 10 m short, they don't
	auto const away{way(line({-30.0, 0.0, 0.0}, 0.5 * std::numbers::pi, 20.0), 3.0)};
	CHECK(waycrossing::FindOverlaps(main, away, rules).empty());
}

TEST_CASE("lanes meeting end to end don't cross there, unless the rules take the ends in") {
	// two lanes going out of the same place, 20 degrees apart: a fork at a junction
	auto const straight{way(line({0.0, 0.0, 0.0}, 0.0, 60.0), 1.75)};
	auto const turning{way(line({0.0, 0.0, 0.0}, 0.35, 60.0), 1.75)};
	waycrossing::Rules rules;
	rules.sharedEnds = true;
	CHECK(waycrossing::FindOverlaps(straight, turning, rules).empty());
	// a road and the rails don't go on from each other: the overlap at the ends is a crossing
	CHECK(waycrossing::FindOverlaps(straight, turning, {}).size() == 1);
}

TEST_CASE("the ways of one crossroads cross each other where they don't share an end") {
	// a crossroads 20 m across, the ends of its ways in the middles of its sides
	auto const northsouth{way(line({0.0, 0.0, -10.0}, 0.0, 20.0), 1.75)};
	auto const eastwest{way(line({-10.0, 0.0, 0.0}, 0.5 * std::numbers::pi, 20.0), 1.75)};
	auto const diagonal{way(line({-10.0, 0.0, -10.0}, 0.25 * std::numbers::pi, 28.0), 1.75)};
	waycrossing::Rules rules;
	rules.sharedEnds = true;
	auto const across{waycrossing::FindOverlaps(northsouth, eastwest, rules)};
	REQUIRE(across.size() == 1);
	CHECK(across.front().angle == doctest::Approx(0.5 * std::numbers::pi));
	// the turn from the south side to the east one shares its ends with both: no crossing within the crossroads
	CHECK(waycrossing::FindOverlaps(northsouth, way(quarter({0.0, 0.0, -10.0}, 10.0), 1.75), rules).empty());
	// a way from the south-west corner to the north-east one crosses both in the middle
	auto const diagonally{waycrossing::FindOverlaps(eastwest, diagonal, rules)};
	REQUIRE(diagonally.size() == 1);
	CHECK(diagonally.front().angle == doctest::Approx(0.25 * std::numbers::pi).epsilon(0.01));
}

TEST_CASE("a road over the rails on a bridge doesn't cross them") {
	auto const rails{way(line({0.0, 0.0, -50.0}, 0.0, 100.0), 1.7)};
	auto const bridge{way(line({-50.0, 6.5, 0.0}, 0.5 * std::numbers::pi, 100.0), 3.5)};
	CHECK(waycrossing::FindOverlaps(rails, bridge, {}).empty());
	// a level crossing on a grade: the rails and the road a little apart in height still meet
	auto const level{way(line({-50.0, 0.4, 0.0}, 0.5 * std::numbers::pi, 100.0), 3.5)};
	CHECK(waycrossing::FindOverlaps(rails, level, {}).size() == 1);
}

TEST_CASE("the distances along a polyline are those in the plan") {
	std::vector<glm::dvec3> const points{{0.0, 0.0, 0.0}, {3.0, 5.0, 4.0}, {3.0, 0.0, 10.0}};
	auto const along{waycrossing::Distances(points)};
	REQUIRE(along.size() == 3);
	CHECK(along[1] == doctest::Approx(5.0));
	CHECK(along[2] == doctest::Approx(11.0));
}
