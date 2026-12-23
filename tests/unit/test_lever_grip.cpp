#include "stdafx.h"
#include "doctest.h"
#include "vehicle/levergrip.h"

#include <glm/gtc/matrix_transform.hpp>

#include <array>
#include <cmath>

namespace
{

glm::vec3 around(float const Turns, float const Radius)
{
	auto const angle{glm::radians(360.f * Turns)};
	return {Radius * std::sin(angle), 0.1f, Radius * std::cos(angle)};
}

glm::mat3 turned(float const Turns)
{
	return glm::mat3{glm::rotate(glm::mat4{1.f}, glm::radians(360.f * Turns), glm::vec3{0.f, 1.f, 0.f})};
}

} // namespace

TEST_CASE("lever grip: a lever goes around its axis with the hand, the way its gauge turns it")
{
	lever_grip::drag drag{true, around(0.f, 0.2f), glm::mat3{1.f}, 1.f};
	CHECK(drag.Move(around(0.1f, 0.2f), glm::mat3{1.f}) == doctest::Approx(0.1f));
	CHECK(drag.Move(around(-0.05f, 0.25f), glm::mat3{1.f}) == doctest::Approx(-0.05f));
	// the gauge turns a point at rest by a rotation about y: the same way
	auto const point{glm::rotate(glm::mat4{1.f}, glm::radians(36.f), glm::vec3{0.f, 1.f, 0.f}) * glm::vec4{around(0.f, 0.2f), 1.f}};
	CHECK(glm::distance(glm::vec3{point}, around(0.1f, 0.2f)) < 1e-5f);
}

TEST_CASE("lever grip: a wheel is turned more than all the way round")
{
	lever_grip::drag drag{true, around(0.f, 0.15f), glm::mat3{1.f}, 1.f};
	auto travel{0.f};
	for (auto i{1}; i <= 25; ++i)
	{
		travel = drag.Move(around(0.1f * static_cast<float>(i), 0.15f), glm::mat3{1.f});
	}
	CHECK(travel == doctest::Approx(2.5f));
}

TEST_CASE("lever grip: a knob held on its axis turns with the hand")
{
	lever_grip::drag drag{true, glm::vec3{0.f}, turned(0.f), 1.f};
	CHECK(drag.Move(glm::vec3{0.003f, 0.f, -0.002f}, turned(0.2f)) == doctest::Approx(0.2f));
}

TEST_CASE("lever grip: a short arm goes with the hand which pushes it from the side, or with the wrist")
{
	lever_grip::drag pushed{true, around(0.f, 0.03f), glm::mat3{1.f}, 1.f};
	CHECK(pushed.Move(around(0.15f, 0.03f), glm::mat3{1.f}) == doctest::Approx(0.15f));
	lever_grip::drag turnedByWrist{true, around(0.f, 0.03f), turned(0.f), 1.f};
	CHECK(turnedByWrist.Move(around(0.02f, 0.03f), turned(-0.2f)) == doctest::Approx(-0.2f));
	turnedByWrist.Restart();
	CHECK(turnedByWrist.Move(around(0.02f, 0.03f), turned(-0.1f)) == doctest::Approx(0.1f));
}

TEST_CASE("lever grip: a pull takes a control to its next position")
{
	// a blind which goes half a metre down, and a programmer with positions a fifth of a turn apart
	auto const blind = [](int const Position) { return -0.5f * static_cast<float>(Position); };
	CHECK(lever_grip::Pulled(blind, 0, 0, 1, -0.05f, 0.06f) == 0);
	CHECK(lever_grip::Pulled(blind, 0, 0, 1, -0.07f, 0.06f) == 1);
	CHECK(lever_grip::Pulled(blind, 0, 0, 1, 0.2f, 0.06f) == 0);
	CHECK(lever_grip::Pulled(blind, 1, 0, 1, 0.07f, 0.06f) == 0);
	auto const programmer = [](int const Position) { return 0.2f * static_cast<float>(Position); };
	CHECK(lever_grip::Pulled(programmer, 2, 1, 3, 0.06f, 0.05f) == 3);
	CHECK(lever_grip::Pulled(programmer, 2, 1, 3, -0.06f, 0.05f) == 1);
	// one which doesn't move isn't pulled anywhere
	CHECK(lever_grip::Pulled([](int const) { return 0.f; }, 0, 0, 1, 1.f, 0.05f) == 0);
}

TEST_CASE("lever grip: a slide follows the hand along its axis only, and comes back at once from its end")
{
	lever_grip::drag drag{false, glm::vec3{0.f}, glm::mat3{1.f}, 1.f};
	CHECK(drag.Move(glm::vec3{0.4f, 0.3f, 0.1f}, turned(0.3f)) == doctest::Approx(0.1f));
	drag.Move(glm::vec3{0.f, 0.f, 0.5f}, glm::mat3{1.f});
	drag.Limit(0.2f, 0.f);
	CHECK(drag.Move(glm::vec3{0.f, 0.f, 0.45f}, glm::mat3{1.f}) == doctest::Approx(0.15f));
}

TEST_CASE("lever grip: the steps hold until the hand is well past the middle")
{
	auto const scale = [](int const Position) { return 0.05f * static_cast<float>(Position); };
	CHECK(lever_grip::Step(scale, 2, 0, 5, 0.127f) == 2);
	CHECK(lever_grip::Step(scale, 2, 0, 5, 0.135f) == 3);
	CHECK(lever_grip::Step(scale, 2, 0, 5, 0.073f) == 2);
	CHECK(lever_grip::Step(scale, 2, 0, 5, 0.06f) == 1);
	// far away, past the ends, and a scale which falls
	CHECK(lever_grip::Step(scale, 0, 0, 5, 0.2f) == 4);
	CHECK(lever_grip::Step(scale, 4, 0, 5, 9.f) == 5);
	CHECK(lever_grip::Step([](int const Position) { return -0.1f * static_cast<float>(Position); }, 0, -1, 1, 0.1f) == -1);
}

TEST_CASE("lever grip: the value of a lever without steps")
{
	CHECK(lever_grip::Value([](float const Value) { return 0.25f * Value + 0.1f; }, 0.f, 1.f, 0.2f) == doctest::Approx(0.4f));
	CHECK(lever_grip::Value([](float const Value) { return -0.25f * Value; }, -1.f, 6.f, -1.f) == doctest::Approx(4.f));
	CHECK(lever_grip::Value([](float const Value) { return Value; }, 0.f, 1.f, 3.f) == doctest::Approx(1.f));
}

TEST_CASE("lever grip: the nearest point of a triangle")
{
	std::array const corners{glm::vec3{0.f}, glm::vec3{1.f, 0.f, 0.f}, glm::vec3{0.f, 1.f, 0.f}};
	auto const nearest = [&corners](glm::vec3 const &Point) { return lever_grip::Nearest(Point, corners[0], corners[1], corners[2]); };
	CHECK(glm::distance(nearest({0.2f, 0.2f, 0.7f}), glm::vec3{0.2f, 0.2f, 0.f}) < 1e-6f);
	CHECK(glm::distance(nearest({0.5f, -1.f, 0.f}), glm::vec3{0.5f, 0.f, 0.f}) < 1e-6f);
	CHECK(glm::distance(nearest({1.f, 1.f, 0.3f}), glm::vec3{0.5f, 0.5f, 0.f}) < 1e-6f);
	CHECK(glm::distance(nearest({3.f, -1.f, 0.f}), corners[1]) < 1e-6f);
	// no area
	CHECK(glm::distance(lever_grip::Nearest({0.5f, 1.f, 0.f}, corners[0], corners[1], corners[1]), glm::vec3{0.5f, 0.f, 0.f}) < 1e-6f);
}
