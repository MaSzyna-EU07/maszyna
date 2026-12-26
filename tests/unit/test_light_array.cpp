#include "stdafx.h"
#include "doctest.h"

#include "rendering/lightarray.h"

// the lamps of a light set the renderer lights the scene with: the left, the upper and the right one, each lit by its
// headlight or its high beam, and by nothing else of the set
TEST_CASE("light array: the lamps of a light set lit by its lights") {
	struct lit {
		int lights;
		glm::vec3 lamps;
	};
	for (auto const &[lights, lamps] : {
	         lit{0, {0.f, 0.f, 0.f}},
	         lit{light::headlight_left, {1.f, 0.f, 0.f}},
	         lit{light::headlight_upper, {0.f, 1.f, 0.f}},
	         lit{light::headlight_right, {0.f, 0.f, 1.f}},
	         lit{light::highbeamlight_left, {1.f, 0.f, 0.f}},
	         lit{light::highbeamlight_upper, {0.f, 1.f, 0.f}},
	         lit{light::highbeamlight_right, {0.f, 0.f, 1.f}},
	         lit{light::headlight_left | light::headlight_upper | light::headlight_right, {1.f, 1.f, 1.f}},
	         lit{light::highbeamlight_left | light::highbeamlight_right, {1.f, 0.f, 1.f}},
	         // the red markers and the auxiliary lights aren't lamps of the set
	         lit{light::redmarker_left | light::redmarker_right | light::auxiliary_left | light::auxiliary_right | light::headlight_upper, {0.f, 1.f, 0.f}},
	     }) {
		CAPTURE(lights);
		CHECK(light_array::LampsLit(lights) == lamps);
	}
}

// the more lamps lit, the stronger the light of the set: the headlights and the high beams count, the rest doesn't
TEST_CASE("light array: the number of the lamps lit") {
	struct counted {
		int lights;
		int count;
	};
	for (auto const &[lights, count] : {
	         counted{0, 0},
	         counted{light::headlight_left, 1},
	         counted{light::headlight_upper, 1},
	         counted{light::headlight_right, 1},
	         counted{light::highbeamlight_left, 1},
	         counted{light::highbeamlight_upper, 1},
	         counted{light::highbeamlight_right, 1},
	         counted{light::headlight_left | light::headlight_upper | light::headlight_right, 3},
	         counted{light::headlight_left | light::highbeamlight_left | light::highbeamlight_upper, 3},
	         counted{light::redmarker_left | light::redmarker_right | light::rearendsignals | light::auxiliary_left | light::auxiliary_right, 0},
	     }) {
		CAPTURE(lights);
		CHECK(light_array::LampCount(lights) == count);
	}
}

// the light sets shine along the vehicle, on a gradient as well: a vehicle climbing shines up the hill ahead and down it behind
TEST_CASE("light array: the light sets shine along the vehicle on a gradient") {
	auto const front{glm::normalize(glm::dvec3{3.0, 0.1, -4.0})};
	auto const ahead{light_array::Facing(VehicleEnd::front, front)};
	auto const behind{light_array::Facing(VehicleEnd::rear, front)};
	CHECK(ahead.y > 0.f);
	CHECK(behind.y < 0.f);
	CHECK(glm::dot(ahead, glm::vec3{front}) == doctest::Approx(1.0));
	CHECK(glm::dot(behind, glm::vec3{front}) == doctest::Approx(-1.0));
}

// the lights share one number, which the black box keeps in 16 bits
TEST_CASE("light array: the upper high beam has a bit of its own within 16 bits") {
	auto const others{light::headlight_left | light::redmarker_left | light::headlight_upper | light::headlight_right | light::redmarker_right | light::rearendsignals | light::auxiliary_left |
	                  light::auxiliary_right | light::highbeamlight_left | light::highbeamlight_right};
	CHECK((others & light::highbeamlight_upper) == 0);
	CHECK(static_cast<int>(static_cast<std::uint16_t>(light::highbeamlight_upper)) == light::highbeamlight_upper);
}
