#include "stdafx.h"
#include "doctest.h"

#include "world/Spring.h"

// the tests don't link it
#include "../../world/Spring.cpp" // NOSONAR(cpp:S5536) see above

// the spring the bodies of the vehicles shake on, as it pulls today (world/Spring.cpp)

namespace {

void check_force(glm::dvec3 const &Force, glm::dvec3 const &Expected) {
	CAPTURE(Force.x);
	CAPTURE(Force.y);
	CAPTURE(Force.z);
	CHECK(glm::length(Force - Expected) < 1e-5);
}

} // namespace

TEST_CASE("spring: pulls the first end toward the second one") {
	TSpring spring;
	spring.Init();
	// half of the length past the 1 cm it rests at, and 0.002 of the whole length
	check_force(spring.ComputateForces({2.01, 0.0, 0.0}, {0.0, 0.0, 0.0}), {-1.00402, 0.0, 0.0});
	check_force(spring.ComputateForces({0.0, 0.0, 0.0}, {2.01, 0.0, 0.0}), {1.00402, 0.0, 0.0});
	check_force(spring.ComputateForces({4.0, 5.0, 1.0}, {1.0, 1.0, 1.0}), {-1.503, -2.004, 0.0});

	spring.Init(2.0, 0.0);
	check_force(spring.ComputateForces({0.0, 0.0, 1.01}, {0.0, 0.0, 0.0}), {0.0, 0.0, -2.0});
}

TEST_CASE("spring: at rest it doesn't pull, nor does it push when shorter") {
	TSpring spring;
	spring.Init();
	check_force(spring.ComputateForces({1.0, 1.0, 1.0}, {1.0, 1.0, 1.0}), {0.0, 0.0, 0.0});
	check_force(spring.ComputateForces({0.009, 0.0, 0.0}, {0.0, 0.0, 0.0}), {0.0, 0.0, 0.0});
	// one not set up has no force at any length
	check_force(TSpring{}.ComputateForces({5.0, 0.0, 0.0}, {0.0, 0.0, 0.0}), {0.0, 0.0, 0.0});
}
