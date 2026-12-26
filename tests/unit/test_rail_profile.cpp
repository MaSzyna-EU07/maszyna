#include "stdafx.h"
#include "doctest.h"

#include "world/GaugeLine.h"
#include "world/Segment.h"
#include "world/Track.h"

// the files under test stand on the segments of the tracks alone. the tests link neither of them, so they're taken in here
#include "../../world/GaugeLine.cpp" // NOSONAR(cpp:S5536) see above
#include "../../world/RailProfile.cpp" // NOSONAR(cpp:S5536) see above

#include <algorithm>
#include <cmath>
#include <numbers>
#include <utility>
#include <vector>

// what the rails are cut by at the switches, as it's worked out today: the measures taken of a rail profile (world/RailProfile.cpp) and
// the gauge lines of the rails (world/GaugeLine.cpp)

namespace {

using outline = std::vector<std::pair<float, float>>;

// a profile as the tracks have it: its outline at the start of the track, then the one at its end
gfx::vertex_array profile_of(outline const &Points) {
	gfx::vertex_array result;
	for (auto const half : {0, 1}) {
		for (auto const &[side, height] : Points) {
			result.emplace_back(glm::vec3{side, height, 0.f}, glm::vec3{0.f, 1.f, 0.f}, glm::vec2{static_cast<float>(half), 0.f});
		}
	}
	return result;
}

// a plain rail: a foot 14 cm wide, a web 2 cm thick, a head 7 cm wide with its top rounded off 1 cm in, 17 cm high
outline plain_rail() {
	return {{-0.07f, 0.f},   {-0.07f, 0.01f}, {-0.01f, 0.03f},  {-0.01f, 0.13f}, {-0.035f, 0.135f}, {-0.035f, 0.16f}, {-0.025f, 0.17f},
	        {0.025f, 0.17f}, {0.035f, 0.16f}, {0.035f, 0.135f}, {0.01f, 0.13f},  {0.01f, 0.03f},    {0.07f, 0.01f},   {0.07f, 0.f}};
}

// a tram rail as high: a head from 0 to 5 cm, a groove 4 cm deep beside it and a lip half a centimetre lower than the head
outline grooved_rail() {
	return {{-0.07f, 0.f},   {-0.07f, 0.01f},  {-0.01f, 0.03f}, {-0.01f, 0.09f}, {-0.05f, 0.11f}, {-0.05f, 0.165f}, {-0.035f, 0.165f}, {-0.03f, 0.13f},
	        {-0.005f, 0.13f}, {0.f, 0.17f}, {0.05f, 0.17f},  {0.05f, 0.11f},  {0.01f, 0.09f},  {0.01f, 0.03f},   {0.07f, 0.01f},    {0.07f, 0.f}};
}

void check_point(glm::dvec3 const &Point, glm::dvec3 const &Expected, double const Tolerance = 1e-4) {
	CAPTURE(Point.x);
	CAPTURE(Point.y);
	CAPTURE(Point.z);
	CHECK(glm::length(Point - Expected) < Tolerance);
}

} // namespace

TEST_CASE("rail profile: the measures of a plain rail") {
	auto outline{plain_rail()};
	// whichever side the outline is drawn from
	for (auto const reversed : {false, true}) {
		CAPTURE(reversed);
		auto const size{track_rails::measure_rail(profile_of(outline))};
		CHECK(size.low == doctest::Approx(-0.07));
		CHECK(size.high == doctest::Approx(0.07));
		CHECK(size.height == doctest::Approx(0.17));
		CHECK(size.crest == doctest::Approx(0.17));
		// the middle of the web, and where the head begins over it
		CHECK(size.web == doctest::Approx(0.0));
		CHECK(size.neck == doctest::Approx(0.135));
		CHECK(size.head == doctest::Approx(0.035));
		CHECK(size.tread == doctest::Approx(0.035));
		CHECK(size.shoulder == doctest::Approx(0.01).epsilon(1e-6));
		CHECK_FALSE(size.grooved);
		std::ranges::reverse(outline);
	}
}

TEST_CASE("rail profile: the groove of a tram rail between its head and its lip") {
	auto outline{grooved_rail()};
	for (auto const reversed : {false, true}) {
		CAPTURE(reversed);
		auto const size{track_rails::measure_rail(profile_of(outline))};
		CHECK(size.height == doctest::Approx(0.17));
		CHECK(size.neck == doctest::Approx(0.11));
		CHECK(size.head == doctest::Approx(0.05));
		CHECK(size.shoulder == doctest::Approx(0.0));
		REQUIRE(size.grooved);
		CHECK(size.groove == doctest::Approx(0.13));
		CHECK(size.lip == doctest::Approx(-0.035));
		CHECK(size.liptop == doctest::Approx(0.165));
		CHECK(size.ledge == doctest::Approx(-0.05));
		CHECK(size.tread == doctest::Approx(0.05));
		// above the bottom of the groove, from the outside of the lip to the outside of the head
		CHECK(size.rim == doctest::Approx(-0.05));
		CHECK(size.crown == doctest::Approx(0.05));
		std::ranges::reverse(outline);
	}
}

TEST_CASE("rail profile: one of a single point isn't measured") {
	track_rails::rail_size const none;
	auto const size{track_rails::measure_rail(profile_of({{0.f, 0.17f}}))};
	CHECK(size.height == none.height);
	CHECK(size.head == none.head);
	CHECK_FALSE(size.grooved);
	CHECK(track_rails::measure_rail({}).height == none.height);
}

TEST_CASE("gauge line: along a straight, and on past its ends") {
	TTrack track{scene::node_data{}};
	TSegment path{&track};
	path.Init({0.0, 0.0, 0.0}, {0.0, 0.0, 100.0}, 30.0);
	auto const line{track_rails::make_gauge_line(path, 0.7175, 2.0)};
	// no further than 5 m from one point to the next
	REQUIRE(line.points.size() == 21);
	REQUIRE(line.distances.size() == 21);
	CHECK(line.distances.front() == doctest::Approx(2.0));
	CHECK(line.distances[1] == doctest::Approx(6.9));
	CHECK(line.distances.back() == doctest::Approx(100.0));
	check_point(line.points.front(), {-0.7175, 0.0, 2.0});
	check_point(line.points.back(), {-0.7175, 0.0, 100.0});
	CHECK(line.low.x == doctest::Approx(-0.7175));
	CHECK(line.low.y == doctest::Approx(2.0));
	CHECK(line.high.x == doctest::Approx(-0.7175));
	CHECK(line.high.y == doctest::Approx(100.0));

	glm::dvec3 point;
	glm::dvec3 tangent;
	line.at(50.0, point, tangent);
	check_point(point, {-0.7175, 0.0, 50.0});
	check_point(tangent, {0.0, 0.0, 1.0});
	line.at(-3.0, point, tangent);
	check_point(point, {-0.7175, 0.0, -3.0});
	line.at(105.0, point, tangent);
	check_point(point, {-0.7175, 0.0, 105.0});
	check_point(line.normal(50.0, 1), {1.0, 0.0, 0.0});
	check_point(line.normal(50.0, -1), {-1.0, 0.0, 0.0});
}

TEST_CASE("gauge line: how far a point is along it and to its side") {
	TTrack track{scene::node_data{}};
	TSegment path{&track};
	path.Init({0.0, 0.0, 0.0}, {0.0, 0.0, 100.0}, 30.0);
	auto const line{track_rails::make_gauge_line(path, 0.7175, 2.0)};
	auto distance{10.0};
	CHECK(track_rails::lateral(line, 1, {0.0, 3.0, 30.0}, distance) == doctest::Approx(-0.7175));
	// the distance given is where the search begins, and what it finds; the height has no part in it
	CHECK(distance == doctest::Approx(30.0));
	CHECK(track_rails::lateral(line, -1, {0.0, 0.0, 30.0}, distance) == doctest::Approx(0.7175));
	CHECK(track_rails::lateral(line, 1, {0.0, 0.0, 120.0}, distance) == doctest::Approx(-0.7175));
	CHECK(distance == doctest::Approx(120.0));
	// the nearest one of the points of the line, 4.9 m from each other
	CHECK(track_rails::nearest_distance(line, {0.0, 0.0, 30.0}) == doctest::Approx(31.4));
	CHECK(track_rails::nearest_distance(line, {0.0, 0.0, -30.0}) == doctest::Approx(2.0));
}

TEST_CASE("gauge line: how far a point is to the side of a curve") {
	auto constexpr radius{100.0};
	auto const control{4.0 / 3.0 * std::tan(std::numbers::pi / 8.0) * radius};
	TTrack track{scene::node_data{}};
	TSegment path{&track};
	path.Init({0.0, 0.0, 0.0}, {0.0, 0.0, control}, {radius - control, 0.0, radius}, {radius, 0.0, radius}, 10.0);
	auto const line{track_rails::make_gauge_line(path, 0.0, 0.0)};
	// 2 m from the middle of the curve towards the middle of its circle, and as far out of it
	auto const share{std::sqrt(0.5)};
	for (auto const &[reach, expected] : {std::pair{98.0, -2.0}, std::pair{102.0, 2.0}}) {
		CAPTURE(reach);
		auto distance{50.0};
		CHECK(track_rails::lateral(line, 1, {radius - reach * share, 0.0, reach * share}, distance) == doctest::Approx(expected).epsilon(1e-2));
		CHECK(distance == doctest::Approx(path.GetLength() / 2.0).epsilon(1e-3));
	}
}

TEST_CASE("gauge line: where two lines in the plan meet, as shares of each") {
	auto first{0.0};
	auto second{0.0};
	REQUIRE(track_rails::meet({0.0, 0.0}, {10.0, 0.0}, {4.0, -2.0}, {0.0, 4.0}, 1e-9, first, second));
	CHECK(first == doctest::Approx(0.4));
	CHECK(second == doctest::Approx(0.5));
	CHECK_FALSE(track_rails::meet({0.0, 0.0}, {10.0, 0.0}, {4.0, -2.0}, {5.0, 0.0}, 1e-9, first, second));
}
