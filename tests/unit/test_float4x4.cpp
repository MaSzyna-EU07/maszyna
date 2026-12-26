#include "stdafx.h"

#include "doctest.h"

#include "utilities/Float3d.h"

#include <glm/gtc/type_ptr.hpp>

#include <algorithm>

TEST_CASE("float4x4: made of a glm matrix it keeps the order of its elements") {
	glm::mat4 const source{0.f, 1.f, 2.f, 3.f, 4.f, 5.f, 6.f, 7.f, 8.f, 9.f, 10.f, 11.f, 12.f, 13.f, 14.f, 15.f};
	float4x4 const made{source};
	CHECK(std::equal(made.e.begin(), made.e.end(), glm::value_ptr(source)));
	// the columns, the last of them the translation
	CHECK(made[0][1] == 1.f);
	CHECK(made[3][0] == 12.f);
}
