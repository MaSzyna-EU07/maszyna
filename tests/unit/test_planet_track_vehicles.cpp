#include "stdafx.h"
#include "doctest.h"
#include "physics/bufferstop.h"
#include "world/worldgeometry.h"

#include <bit>
#include <cmath>
#include <cstdint>
#include <numbers>

// the tracks and the vehicles with the scenery on a curved body (world.planet): what they took from y of the world as up, or from x and
// z of the world as the plan, taken along the vertical of the body and in the plan of the scenery. on the plane each of them is what
// it was, bit for bit

using namespace world_geometry;

namespace {

// the default anchor of a scenery on the fictional planet, 52 N 19 E, where y of the world is about 78 degrees off the vertical
double constexpr latitude{52.0 * std::numbers::pi / 180.0};
double constexpr longitude{19.0 * std::numbers::pi / 180.0};

// the fictional planet for the life of the guard, with the plan anchored at the point; the plane again after it
struct planet {
	explicit planet(geodetic const &Anchor) {
		set_current_body(body::fictional_planet());
		at = to_cartesian(current_body(), Anchor);
		frame = local_frame(current_body(), at);
		set_plan_anchor(at);
	}
	~planet() {
		clear_plan_anchor();
		set_current_body(body::plane());
	}
	planet(planet const &) = delete;
	planet &operator=(planet const &) = delete;

	// a vector of the local axes at the anchor (x west, y up, z north) in the world
	glm::dvec3 world(glm::dvec3 const &Local) const { return glm::transpose(frame) * Local; }

	glm::dvec3 at{0.0};
	glm::dmat3 frame{1.0};
};

bool same_bits(glm::dvec3 const &Left, glm::dvec3 const &Right) {
	return std::bit_cast<std::uint64_t>(Left.x) == std::bit_cast<std::uint64_t>(Right.x) && std::bit_cast<std::uint64_t>(Left.y) == std::bit_cast<std::uint64_t>(Right.y) &&
	       std::bit_cast<std::uint64_t>(Left.z) == std::bit_cast<std::uint64_t>(Right.z);
}

// the heading of a vehicle as TDynamicObject::place_by_axles() takes it from its front, in the plan
double heading_of(glm::dvec3 const &Front) {
	auto const plan{plan_vector(Front)};
	return std::atan2(-plan.x, plan.z);
}

} // namespace

TEST_SUITE("planet: tracks and vehicles") {

TEST_CASE("the level share of a vector: x and z with y zero on the plane, bit for bit, as the buffer stops and the track points had it") {
	REQUIRE(current_body() == body::plane());
	for (auto const &vector : {glm::dvec3{0.6, -0.008, 0.8}, glm::dvec3{-0.0, 0.25, 1.0}, glm::dvec3{-3.5, 0.0123456789, -0.0}}) {
		auto old{vector};
		old.y = 0.0;
		CHECK(same_bits(level_vector({1234.5, 6.0, -789.0}, vector), old));
	}
}

TEST_CASE("the level share of a vector on the planet: across the vertical there, so the gap to a buffer stop is the one along the track") {
	planet const anchor{{latitude, longitude, 100.0}};
	// the free end of a track running east and climbing 10 per mille, and the point a metre inside it
	auto const &end{anchor.at};
	auto const inner{end - anchor.world({-1.0, 0.01, 0.0})};
	auto const level{level_vector(end, end - inner)};
	CHECK(std::abs(glm::dot(level, current_body().up(end))) < 1e-12);
	auto const outward{glm::normalize(level)};
	CHECK(glm::length(outward - anchor.world({-1.0, 0.0, 0.0})) < 1e-7);
	// the buffer face of a vehicle 5 m short of the end along the track, its couplers a metre over the rails
	auto const coupler{end + anchor.world({5.0, -0.05 + 1.0, 0.0})};
	CHECK(glm::dot(end - coupler, outward) == doctest::Approx(5.0).epsilon(1e-7));
	// y of the world taken out, as the stops had it, read a gap of well under half of it there
	auto old{end - inner};
	old.y = 0.0;
	CHECK(glm::dot(end - coupler, glm::normalize(old)) < 2.5);
	// in a view the vectors are in its local axes: y is up there, as on the plane
	{
		view_scope const view{end};
		auto const seen{view_vector(end - inner)};
		CHECK(same_bits(level_vector(view_point(end), seen), glm::dvec3{seen.x, 0.0, seen.z}));
	}
}

TEST_CASE("a model of a buffer stop on the planet: its place at the end is taken in the plan") {
	planet const anchor{{latitude, longitude, 100.0}};
	auto const &end{anchor.at};
	auto const outward{glm::normalize(level_vector(end, anchor.world({-1.0, 0.01, 0.0})))};
	// a model 2 m past the end and 0.3 m to the north of the track, on the ground a metre under the rails
	auto const model{end + anchor.world({-2.0, -1.0, 0.3})};
	CHECK(std::abs(height_above_body(model) - height_above_body(end) + 1.0) < 1e-5);
	auto const point{plan_point(end)};
	auto const way{plan_vector(outward)};
	auto const seen{plan_point(model)};
	auto const placement{bufferstop::place(point.x, point.z, way.x, way.z, seen.x, seen.z)};
	CHECK(placement.along == doctest::Approx(2.0).epsilon(1e-6));
	CHECK(placement.distance == doctest::Approx(std::hypot(2.0, 0.3)).epsilon(1e-6));
	CHECK(bufferstop::at_end(placement));
	// in x and z of the world, as it was, the height of the model goes into the distance
	auto const old{bufferstop::place(end.x, end.z, outward.x, outward.z, model.x, model.z)};
	CHECK(std::abs(old.distance - placement.distance) > 0.3);
}

TEST_CASE("the gradient the ETCS reads off a track: the rise along the vertical of the body, y of the world on the plane") {
	REQUIRE(current_body() == body::plane());
	for (auto const &point : {glm::dvec3{1234.5, 6.0, -789.0}, glm::dvec3{-0.0, -0.0, 0.0}, glm::dvec3{1e5, 312.25, 4e4}}) {
		CHECK(std::bit_cast<std::uint64_t>(height_above_body(point)) == std::bit_cast<std::uint64_t>(point.y));
	}
	planet const anchor{{latitude, longitude, 100.0}};
	auto const &ellipsoid{current_body()};
	// 200 m east of the anchor on a level track, and on one climbing 10 per mille
	auto const e2{ellipsoid.eccentricity_squared()};
	auto const n{ellipsoid.a / std::sqrt(1.0 - e2 * std::sin(latitude) * std::sin(latitude))};
	auto const step{200.0 / (n * std::cos(latitude))};
	auto const level{to_cartesian(ellipsoid, {latitude, longitude + step, 100.0})};
	auto const climbing{to_cartesian(ellipsoid, {latitude, longitude + step, 102.0})};
	auto const gradient = [&anchor](glm::dvec3 const &To) { return std::round((height_above_body(To) - height_above_body(anchor.at)) / 200.0 * 1000.0); };
	CHECK(gradient(level) == 0.0);
	CHECK(gradient(climbing) == 10.0);
	// y of the world read the level track as a climb of over 900 per mille
	CHECK(std::round((level.y - anchor.at.y) / 200.0 * 1000.0) > 900.0);
}

TEST_CASE("the heading of a vehicle and of a track: in the plan of the scenery, so a turn is the turn and a grade no turn") {
	REQUIRE(current_body() == body::plane());
	// on the plane the plan is the world: the heading is the one of x and z, bit for bit
	for (auto const &front : {glm::dvec3{0.6, -0.008, 0.8}, glm::dvec3{-0.0, 0.0, -1.0}, glm::dvec3{0.1, 0.0123, -0.99}}) {
		CHECK(std::bit_cast<std::uint64_t>(heading_of(front)) == std::bit_cast<std::uint64_t>(std::atan2(-front.x, front.z)));
	}
	planet const anchor{{latitude, longitude, 100.0}};
	// running east, then turned by 0.01 rad to the north, and climbing 10 per mille
	auto const east{anchor.world({-1.0, 0.0, 0.0})};
	auto const turned{anchor.world({-std::cos(0.01), 0.0, std::sin(0.01)})};
	auto const climbing{glm::normalize(anchor.world({-1.0, 0.01, 0.0}))};
	CHECK(std::abs(heading_of(east)) == doctest::Approx(0.5 * std::numbers::pi).epsilon(1e-9));
	CHECK(std::abs(std::remainder(heading_of(turned) - heading_of(east), 2.0 * std::numbers::pi)) == doctest::Approx(0.01).epsilon(1e-6));
	CHECK(std::abs(heading_of(climbing) - heading_of(east)) < 1e-9);
	// from x and z of the world the turn reads nearly twice as large, and the grade as a turn too
	auto const old = [](glm::dvec3 const &Front) { return std::atan2(-Front.x, Front.z); };
	CHECK(std::abs(std::remainder(old(turned) - old(east), 2.0 * std::numbers::pi)) > 0.015);
	CHECK(std::abs(old(climbing) - old(east)) > 0.01);
}

} // TEST_SUITE
