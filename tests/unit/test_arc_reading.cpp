#include "stdafx.h"
#include "doctest.h"
#include "editor/editorArcReading.hpp"

#include <cmath>
#include <numbers>

// the radius of a curve read from the plan of its tracks (editor/editorArcReading.hpp), for the inspector of the editor

namespace {

// the points of an arc of Radius, Length long, a point every Step m, from From heading along +x and turning left
std::vector<glm::dvec2> arc(double const Radius, double const Length, glm::dvec2 const From = {0.0, 0.0}, double const Step = 1.0) {
	std::vector<glm::dvec2> points;
	for (int step = 0; step * Step <= Length + 1e-9; ++step) {
		auto const along{step * Step};
		auto const angle{along / Radius};
		points.emplace_back(From.x + Radius * std::sin(angle), From.y + Radius * (1.0 - std::cos(angle)));
	}
	return points;
}

std::vector<glm::dvec2> straight(double const Length, glm::dvec2 const From = {0.0, 0.0}, double const Heading = 0.0) {
	std::vector<glm::dvec2> points;
	for (int along = 0; along <= Length + 1e-9; ++along)
		points.emplace_back(From.x + along * std::cos(Heading), From.y + along * std::sin(Heading));
	return points;
}

} // namespace

TEST_CASE("arc reading: the radius and the turn of an arc") {
	auto const reading{arc_reading::Read({arc(300.0, 100.0)})};
	CHECK_FALSE(reading.Straight());
	CHECK(reading.sharpest == doctest::Approx(300.0).epsilon(0.005));
	CHECK(reading.length == doctest::Approx(100.0).epsilon(0.001));
	CHECK(reading.turn == doctest::Approx(100.0 / 300.0).epsilon(0.005));
	CHECK(reading.MeanRadius() == doctest::Approx(300.0).epsilon(0.005));
}

TEST_CASE("arc reading: a straight, and two straights meeting at a kink of a piece, are a straight") {
	CHECK(arc_reading::Read({straight(50.0)}).Straight());
	auto const kink{0.0002}; // [rad] where two pieces meet a little off each other
	CHECK(arc_reading::Read({straight(30.0), straight(30.0, {30.0, 0.0}, kink)}).Straight());
	std::vector<glm::dvec2> joined{straight(30.0)};
	for (auto const &point : straight(30.0, {30.0, 0.0}, kink))
		joined.push_back(point);
	CHECK(arc_reading::Read({joined}).Straight());
}

TEST_CASE("arc reading: the tracks of a run, the sharpest radius of them") {
	auto const reading{arc_reading::Read({straight(40.0), arc(1200.0, 200.0), arc(600.0, 150.0, {500.0, 0.0})})};
	CHECK(reading.sharpest == doctest::Approx(600.0).epsilon(0.005));
	CHECK(reading.length == doctest::Approx(390.0).epsilon(0.001));
	CHECK(reading.turn == doctest::Approx(200.0 / 1200.0 + 150.0 / 600.0).epsilon(0.005));
}

TEST_CASE("arc reading: the points of a path, of each of its pieces") {
	segment_data path;
	path.points[segment_data::point::start] = {0.0, 0.0, 0.0};
	path.points[segment_data::point::end] = {10.0, 0.0, 0.0};
	CHECK(arc_reading::PlanPoints(path, 4).size() == 5);
	path.pieces = {path, path};
	path.pieces[1].points[segment_data::point::start] = {10.0, 0.0, 0.0};
	path.pieces[1].points[segment_data::point::end] = {20.0, 0.0, 0.0};
	auto const points{arc_reading::PlanPoints(path, 4)};
	REQUIRE(points.size() == 9);
	CHECK(points.back().x == doctest::Approx(20.0));
}
