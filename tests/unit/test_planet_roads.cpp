#include "stdafx.h"
#include "doctest.h"

#include "vehicle/crossingyield.h"
#include "world/RoadBarrier.h"
#include "world/WayCrossing.h"
#include "world/levelgeometry.h"
#include "world/worldgeometry.h"

#include <cmath>
#include <numbers>
#include <vector>

// the roads, their junctions and barriers, the level crossings and the cars yielding at them with the scenery on a curved body
// (world.planet), where the y of the world is far from the vertical: on the plane each computes exactly what the code that took y
// for up did, on the planet it goes along the vertical of the body (world/levelgeometry.h, world_geometry::level_vector).
// world/Road.cpp and world/RoadPoint.cpp aren't in the tests: they build on the same helpers, checked here on their own

namespace {

// the scenery put on the fictional planet with its zero at 52 N, 19 E, the default anchor, where the y of the world is some 78
// degrees off the vertical; the plane again at the end of the scope
struct planet_scope {
	planet_scope() {
		using namespace world_geometry;
		set_current_body(body::fictional_planet());
		anchor = to_cartesian(current_body(), {52.0 * std::numbers::pi / 180.0, 19.0 * std::numbers::pi / 180.0, 0.0});
		set_plan_anchor(anchor);
	}
	~planet_scope() {
		world_geometry::clear_plan_anchor();
		world_geometry::set_current_body(world_geometry::body::plane());
	}
	planet_scope(planet_scope const &) = delete;
	planet_scope &operator=(planet_scope const &) = delete;

	// a point of the scenery, in its axes (x west, y up, z north), on the body: y above its surface there
	glm::dvec3 place(glm::dvec3 const &Local) const { return world_geometry::plan_on_body(Local); }
	// a direction of the scenery at its zero in the world
	glm::dvec3 turn(glm::dvec3 const &Local) const { return world_geometry::plan_world_vector(Local); }

	glm::dvec3 anchor{0.0};
};

// the point in the local axes of the scenery at the point Origin: its offset along the west, the vertical and the north there
glm::dvec3 local_offset(glm::dvec3 const &Origin, glm::dvec3 const &Point) {
	return world_geometry::local_frame(world_geometry::current_body(), Origin) * (Point - Origin);
}

} // namespace

TEST_CASE("planet roads: on the plane the vertical and the ground are those of the code that took y for up, bit for bit") {
	using namespace world_geometry;
	REQUIRE(current_body() == body::plane());
	glm::dvec3 const point{1234.5678, 0.125, -987.654321};
	glm::dvec3 const vector{0.3, -0.7, 0.61};
	CHECK(up_at(point) == glm::dvec3{0.0, 1.0, 0.0});
	CHECK(level_vector(point, vector) == glm::dvec3{vector.x, 0.0, vector.z});
	CHECK(rise_at(point, vector) == vector.y);
	CHECK(level_left(point, vector) == glm::dvec3{vector.z, 0.0, -vector.x});
	CHECK(plan_xz(point) == glm::dvec2{point.x, point.z});
	CHECK(plan_xz_vector(vector) == glm::dvec2{vector.x, vector.z});
	CHECK(plan_level(point, glm::dvec2{0.6, -0.8}) == glm::dvec3{0.6, 0.0, -0.8});
	auto raised{point};
	raise_at(raised, vector, -0.375);
	auto expected{point};
	expected.y -= 0.375;
	CHECK(raised == expected);
	// a point raised along its own vertical: its y alone, as raise_at at the point itself had it
	auto raisedhere{point};
	world_geometry::raise(raisedhere, -0.375);
	CHECK(raisedhere == expected);
	// what the cars yielding at a crossing take, as the plane had it
	glm::dvec3 const crossing{10.0, 2.0, 30.0};
	glm::dvec3 const train{-40.0, 1.5, 70.0};
	glm::dvec3 const velocity{3.0, 0.2, -4.0};
	glm::dvec3 apart{crossing - train};
	apart.y = 0.0;
	auto const distance{glm::length(apart)};
	auto const result{crossing_yield::TrainAt(crossing, 3.5, train, 20.0, velocity)};
	CHECK(result.distance == distance - 0.5 * 20.0 - 3.5);
	CHECK(result.closing == glm::dot(velocity, apart / distance));
	glm::dvec3 const heading{0.6, 0.0, 0.8};
	CHECK(crossing_yield::Ahead(train, heading, crossing) == (crossing.x - train.x) * heading.x + (crossing.z - train.z) * heading.z);
}

TEST_CASE("planet roads: on a curved body the vertical and the ground are those of the body at the point") {
	using namespace world_geometry;
	planet_scope const planet;
	auto const at{planet.place({120.0, 3.0, -250.0})};
	auto const up{current_body().up(at)};
	// far from the y of the world here
	CHECK(up.y < 0.5);
	CHECK(up_at(at) == up);
	auto const frame{local_frame(current_body(), at)};
	auto const west{glm::dvec3{frame[0][0], frame[1][0], frame[2][0]}};
	auto const north{glm::dvec3{frame[0][2], frame[1][2], frame[2][2]}};
	CHECK(glm::length(level_vector(at, 3.0 * west + 5.0 * up) - 3.0 * west) < 1e-12);
	CHECK(rise_at(at, 3.0 * west + 5.0 * up) == doctest::Approx(5.0));
	// left of the way north is the west, as +x is left of +z in the axes of the scenery
	CHECK(glm::length(level_left(at, north) - west) < 1e-12);
	auto raised{at};
	raise_at(raised, at, 2.0);
	CHECK(height_above_body(raised) == doctest::Approx(5.0).epsilon(1e-9));
	// bit for bit what the roads computed before: raise_at at the point itself, and the level share taken as level_at took it
	auto raisedhere{at};
	world_geometry::raise(raisedhere, 2.0);
	CHECK(raisedhere == raised);
	auto const slanted{3.0 * west + 5.0 * up};
	CHECK(level_vector(at, slanted) == slanted - up * glm::dot(up, slanted));
	// the north of the plan lies level here, so near the zero of the scenery it is the north there
	auto const level{plan_level(at, glm::dvec2{0.0, 2.0})};
	CHECK(std::abs(glm::dot(level, up)) < 1e-12);
	CHECK(glm::length(level) == doctest::Approx(2.0));
	CHECK(glm::length(level - 2.0 * north) < 1e-3);
	CHECK(glm::length(plan_xz(at) - glm::dvec2{120.0, -250.0}) < 1e-3);
}

TEST_CASE("planet roads: a car yielding at a crossing measures the train level, along the ground of the body") {
	planet_scope const planet;
	// a train 100 m east of the crossing (-x in the axes of the scenery), coming at 20 m/s, its middle 1.5 m higher than the crossing
	auto const crossing{planet.place({0.0, 0.0, 0.0})};
	auto const train{planet.place({-100.0, 1.5, 0.0})};
	auto const velocity{planet.turn({20.0, 0.0, 0.0})};
	auto const result{crossing_yield::TrainAt(crossing, 3.5, train, 20.0, velocity)};
	CHECK(result.distance == doctest::Approx(100.0 - 10.0 - 3.5).epsilon(1e-6));
	CHECK(result.closing == doctest::Approx(20.0).epsilon(1e-6));
	// a point of the road 30 m ahead of the end of a car going north, 2 m up a hill
	auto const end{planet.place({50.0, 0.0, 10.0})};
	auto const heading{glm::normalize(world_geometry::level_vector(end, planet.place({50.0, 0.0, 11.0}) - end))};
	auto const point{planet.place({50.0, 2.0, 40.0})};
	CHECK(crossing_yield::Ahead(end, heading, point) == doctest::Approx(30.0).epsilon(1e-4));
}

TEST_CASE("planet roads: the level crossings are found in the plan of the scenery, a bridge over the rails isn't one") {
	planet_scope const planet;
	// the rails north, a road west across them, each a point a metre, as the crossing zones sample them (vehicle/dynamic/roadzones.cpp)
	auto const axis = [&planet](glm::dvec3 const &From, glm::dvec3 const &Step) {
		std::vector<glm::dvec3> points;
		for (int metre = 0; metre <= 100; ++metre)
			points.emplace_back(world_geometry::plan_point(planet.place(From + static_cast<double>(metre) * Step)));
		return points;
	};
	waycrossing::Way const rails{axis({0.0, 0.0, -50.0}, {0.0, 0.0, 1.0}), 1.7};
	waycrossing::Way const road{axis({-50.0, 0.0, 0.0}, {1.0, 0.0, 0.0}), 3.5};
	auto const overlaps{waycrossing::FindOverlaps(rails, road, {})};
	REQUIRE(overlaps.size() == 1);
	CHECK(overlaps.front().angle == doctest::Approx(0.5 * std::numbers::pi).epsilon(1e-3));
	// 5.2 m to each side of the crossing, rounded out to the points a metre apart, as on the plane (test_way_crossing.cpp)
	CHECK(overlaps.front().fromFirst == doctest::Approx(44.0).epsilon(1e-4));
	CHECK(overlaps.front().toFirst == doctest::Approx(56.0).epsilon(1e-4));
	CHECK(overlaps.front().fromSecond == doctest::Approx(44.0).epsilon(1e-4));
	CHECK(overlaps.front().toSecond == doctest::Approx(56.0).epsilon(1e-4));
	CHECK(glm::length(world_geometry::plan_world_point(overlaps.front().point) - planet.place({0.0, 0.0, 0.0})) < 1e-3);
	waycrossing::Way const bridge{axis({-50.0, 6.0, 0.0}, {1.0, 0.0, 0.0}), 3.5};
	CHECK(waycrossing::FindOverlaps(rails, bridge, {}).empty());
}

TEST_CASE("planet roads: a safety barrier stands up along the vertical of the body, as it does on the plane") {
	road_barrier::layout layout;
	layout.from = 0.0;
	layout.to = 60.0;
	layout.ends[0].distant = true;
	layout.ends[1].distant = true;
	layout.edge = [](double) { return 3.5; };
	// on the plane along +z
	layout.at = [](double const Station) { return road_barrier::frame{glm::dvec3{0.0, 0.0, Station}, glm::dvec3{0.0, 0.0, 1.0}, glm::dvec3{1.0, 0.0, 0.0}}; };
	road_barrier::mesh flat;
	road_barrier::build(layout, flat);
	REQUIRE_FALSE(flat.rail.empty());
	planet_scope const planet;
	// on the planet the same road going north from the zero of the scenery
	auto const origin{planet.place(glm::dvec3{0.0})};
	layout.at = [&planet](double const Station) {
		auto const position{planet.place({0.0, 0.0, Station})};
		auto const ahead{planet.place({0.0, 0.0, Station + 0.01})};
		auto const tangent{glm::normalize(ahead - position)};
		return road_barrier::frame{position, tangent, world_geometry::level_left(position, tangent)};
	};
	road_barrier::mesh curved;
	road_barrier::build(layout, curved);
	REQUIRE(curved.rail.size() == flat.rail.size());
	REQUIRE(curved.posts.size() == flat.posts.size());
	// seen in the local axes at the zero the two are the same, but for the drop of the body over 60 m, under a millimetre
	auto worst{0.0};
	for (std::size_t index = 0; index < flat.rail.size(); ++index)
		worst = std::max(worst, glm::length(local_offset(origin, curved.rail[index].position) - flat.rail[index].position));
	for (std::size_t index = 0; index < flat.posts.size(); ++index)
		worst = std::max(worst, glm::length(local_offset(origin, curved.posts[index].position) - flat.posts[index].position));
	CHECK(worst < 1e-3);
}
