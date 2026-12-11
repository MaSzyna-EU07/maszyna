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
	         lit{light::highbeamlight_right, {0.f, 0.f, 1.f}},
	         lit{light::headlight_left | light::headlight_upper | light::headlight_right, {1.f, 1.f, 1.f}},
	         lit{light::highbeamlight_left | light::highbeamlight_right, {1.f, 0.f, 1.f}},
	         // the red markers and the auxiliary lights aren't lamps of the set
	         lit{light::redmarker_left | light::redmarker_right | light::auxiliary_left | light::auxiliary_right | light::headlight_upper, {0.f, 1.f, 0.f}},
	     }) {
		CAPTURE(lights);
		CHECK(light_array::lamps_lit(lights) == lamps);
	}
}
