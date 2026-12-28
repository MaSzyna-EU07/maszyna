#include "stdafx.h"
#include "doctest.h"
#include "model/partmotion.h"

// where a part of a model comes to in the time its model wasn't drawn (TAnimContainer::catchUp()), against the way there in frames

namespace {

part_motion turning(glm::vec3 const &From, glm::vec3 const &To, double const Speed) {
	part_motion motion;
	motion.kinds = 1;
	motion.angles = From;
	motion.angles_to = To;
	motion.turn_speed = Speed;
	return motion;
}

part_motion shifting(glm::dvec3 const &From, glm::dvec3 const &To, double const Speed) {
	part_motion motion;
	motion.kinds = 2;
	motion.shift = From;
	motion.shift_to = To;
	motion.shift_speed = Speed;
	return motion;
}

} // namespace

TEST_CASE("part motion: a turn goes on for the time gone by and stops where it was to") {
	// the arm of a barrier, 90 degrees in 9 seconds
	auto const closing{turning({0.f, 0.f, 0.f}, {0.f, 0.f, -90.f}, 10.0)};
	CHECK(MovedOn(closing, 0.0) == closing);
	CHECK(MovedOn(closing, 3.0).angles.z == doctest::Approx(-30.f));
	CHECK(MovedOn(closing, 9.0).angles == glm::vec3{0.f, 0.f, -90.f});
	CHECK(MovedOn(closing, 1000.0).angles == glm::vec3{0.f, 0.f, -90.f});
	// the speed stays: the step of the next frame ends the turn
	CHECK(MovedOn(closing, 1000.0).turn_speed == 10.0);
	// each axis gets to its own end
	auto const both{MovedOn(turning({10.f, 5.f, 0.f}, {0.f, 45.f, 0.f}, 10.0), 2.0)};
	CHECK(both.angles.x == 0.f);
	CHECK(both.angles.y == doctest::Approx(25.f));
	CHECK(both.angles.z == 0.f);
}

TEST_CASE("part motion: a turn without an end doesn't stop") {
	// to more than a whole turn with a positive speed: a windmill, a fan
	auto const windmill{turning({0.f, 0.f, 350.f}, {0.f, 0.f, 720.f}, 30.0)};
	CHECK(MovedOn(windmill, 1.0).angles.z == doctest::Approx(20.f));
	CHECK(MovedOn(windmill, 3600.0).angles.z == doctest::Approx(350.f));
	CHECK(MovedOn(turning({0.f, 0.f, 10.f}, {0.f, 0.f, -720.f}, 30.0), 12.5).angles.z == doctest::Approx(-5.f));
	// a negative speed keeps the whole turns and gets there
	CHECK(MovedOn(turning({0.f, 0.f, 0.f}, {0.f, 0.f, 720.f}, -30.0), 20.0).angles.z == doctest::Approx(600.f));
	CHECK(MovedOn(turning({0.f, 0.f, 0.f}, {0.f, 0.f, 720.f}, -30.0), 30.0).angles.z == 720.f);
}

TEST_CASE("part motion: a shift goes on in a straight line") {
	auto const gate{shifting({0.0, 0.0, 0.0}, {3.0, 0.0, 4.0}, 0.5)};
	auto const halfway{MovedOn(gate, 5.0)};
	CHECK(halfway.shift.x == doctest::Approx(1.5));
	CHECK(halfway.shift.z == doctest::Approx(2.0));
	CHECK(MovedOn(gate, 60.0).shift == glm::dvec3{3.0, 0.0, 4.0});
	// one which stands stays
	CHECK(MovedOn(shifting({1.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, 0.5), 5.0).shift == glm::dvec3{1.0, 0.0, 0.0});
	CHECK(MovedOn(shifting({1.0, 0.0, 0.0}, {3.0, 0.0, 0.0}, 0.0), 5.0).shift == glm::dvec3{1.0, 0.0, 0.0});
}
