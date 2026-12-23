#include "stdafx.h"
#include "doctest.h"
#include "vehicle/handpush.h"

TEST_CASE("hand push: what a push does to a control")
{
	using enum hand_push::outcome;
	// a button pushed in, one which stays in (pushed again it comes out), and a switch thrown over
	constexpr hand_push::control button{true, false, true, false};
	constexpr hand_push::control latched{false, false, true, true};
	constexpr hand_push::control switchOff{false, false, false, false};
	constexpr hand_push::control switchOn{false, false, false, true};
	CHECK(hand_push::Push(button, true) == first);
	CHECK(hand_push::Push(button, false) == first);
	CHECK(hand_push::Push(latched, false) == first);
	CHECK(hand_push::Push(switchOff, true) == first);
	CHECK(hand_push::Push(switchOff, false) == nothing);
	CHECK(hand_push::Push(switchOn, true) == nothing);
	CHECK(hand_push::Push(switchOn, false) == first);
	// a switch with a way back of its own
	constexpr hand_push::control selector{false, true, false, false};
	CHECK(hand_push::Push(selector, true) == first);
	CHECK(hand_push::Push(selector, false) == second);
}

TEST_CASE("hand push: a finger works a control once it goes along its axis, not across it")
{
	glm::vec3 const down{0.f, -1.f, 0.f};
	hand_push::way way{glm::vec3{0.f}, down, false, 0.004f};
	CHECK_FALSE(way.Move({0.02f, -0.002f, 0.01f}));
	CHECK(way.Pushed() == 0);
	CHECK(way.Move({0.f, -0.005f, 0.f}));
	CHECK(way.Pushed() == 1);
	// it stays pushed, the hand drawn stops at it
	CHECK_FALSE(way.Move({0.f, -0.014f, 0.f}));
	CHECK(glm::distance(way.Stop(), glm::vec3{0.f, 0.01f, 0.f}) < 1e-6f);
	CHECK_FALSE(way.Move({0.f, -0.003f, 0.f}));
	CHECK(way.Move({0.f, -0.001f, 0.f}));
	CHECK(way.Pushed() == 0);
	CHECK_FALSE(way.Away());
	way.Move({0.f, 0.006f, 0.f});
	CHECK(way.Away());
}

TEST_CASE("hand push: a finger is stopped by the drawn side of a face only")
{
	// a face turned to +z, which is where its corners go counter-clockwise
	glm::vec3 const a{0.f, 0.f, 0.f};
	glm::vec3 const b{0.1f, 0.f, 0.f};
	glm::vec3 const c{0.f, 0.1f, 0.f};
	CHECK(hand_push::Outwards(a, b, c).z > 0.f);
	glm::vec3 const before{0.03f, 0.03f, 0.005f};
	glm::vec3 const behind{0.03f, 0.03f, -0.005f};
	CHECK(hand_push::InFront(before, a, b, c));
	CHECK_FALSE(hand_push::InFront(behind, a, b, c));
	// mirrored, it's drawn from the other side
	glm::vec3 const mirror{-1.f, 1.f, 1.f};
	CHECK_FALSE(hand_push::InFront(before * mirror, a * mirror, b * mirror, c * mirror));
	CHECK(hand_push::InFront(behind * mirror, a * mirror, b * mirror, c * mirror));
}

TEST_CASE("hand push: a switch is thrown over either way")
{
	hand_push::way way{glm::vec3{0.f}, {0.f, 0.f, 1.f}, true, 0.006f};
	CHECK(way.Move({0.f, 0.f, -0.007f}));
	CHECK(way.Pushed() == -1);
	CHECK_FALSE(way.Away());
	CHECK(way.Move({0.f, 0.f, 0.f}));
	CHECK(way.Move({0.f, 0.f, 0.008f}));
	CHECK(way.Pushed() == 1);
}
