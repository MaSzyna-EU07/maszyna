#include "stdafx.h"
#include "doctest.h"
#include "vr/handpose.h"

#include <glm/gtc/constants.hpp>

#include <cmath>
#include <vector>

namespace
{

// a bar along the axis the closed fingers go around (z), of the radius given (m)
std::vector<glm::vec3> bar(float const Radius)
{
	std::vector<glm::vec3> triangles;
	constexpr int sides{16};
	auto const corner = [Radius](int const Side, float const Along) {
		auto const turn{glm::two_pi<float>() * static_cast<float>(Side) / static_cast<float>(sides)};
		return glm::vec3{Radius * std::cos(turn), Radius * std::sin(turn), Along};
	};
	for (auto side{0}; side < sides; ++side)
	{
		triangles.insert(triangles.end(), {corner(side, -0.1f), corner(side + 1, -0.1f), corner(side, 0.1f), corner(side + 1, -0.1f), corner(side + 1, 0.1f), corner(side, 0.1f)});
	}
	return triangles;
}

} // namespace

TEST_CASE("hand pose: the fingers of both hands close towards the palm")
{
	for (auto const left : {false, true})
	{
		auto const open{PoseHand(left, {})};
		auto const closed{PoseHand(left, {1.f, 1.f, 1.f, 1.f, 1.f})};
		CHECK(HandClosed(open) < 0.1f);
		CHECK(HandClosed(closed) > 0.9f);
		// x goes out of the back of a right hand
		auto const inwards{left ? 1.f : -1.f};
		for (std::size_t finger = 1; finger < hand_joint::fingers.size(); ++finger)
		{
			auto const tip{hand_joint::fingers[finger].tip};
			CHECK((closed[tip].x - open[tip].x) * inwards > 0.f);
		}
	}
}

TEST_CASE("hand pose: the fingers wrap around a bar, closer around a thinner one")
{
	glm::mat4 const here{1.f};
	auto const thin{WrapFingers(false, here, 1.f, bar(0.01f))};
	auto const thick{WrapFingers(false, here, 1.f, bar(0.02f))};
	for (std::size_t finger = 1; finger < thin.size(); ++finger)
	{
		CHECK(thick[finger] > 0.05f);
		CHECK(thick[finger] < 1.f);
		CHECK(thin[finger] >= thick[finger]);
	}
	CHECK(WrapFingers(true, here, 1.f, bar(0.02f))[1] == doctest::Approx(thick[1]));
	// a frame of its own scale changes nothing, a bar out of reach isn't there
	auto distant{bar(0.02f)};
	auto scaled{distant};
	for (auto &corner : scaled)
	{
		corner *= 10.f;
	}
	glm::mat4 tenfold{10.f};
	tenfold[3][3] = 1.f;
	CHECK(WrapFingers(false, tenfold, 0.1f, scaled)[2] == doctest::Approx(thick[2]));
	for (auto &corner : distant)
	{
		corner.x += 1.f;
	}
	CHECK(WrapFingers(false, here, 1.f, distant)[2] == doctest::Approx(1.f));
}

TEST_CASE("hand pose: the shapes of a hand")
{
	using enum hand_shape;
	CHECK(ShapeOf(PoseHand(false, {}), other) == open);
	CHECK(ShapeOf(PoseHand(true, {1.f, 1.f, 1.f, 1.f, 1.f}), other) == fist);
	CHECK(ShapeOf(PoseHand(true, {1.f, 0.f, 1.f, 1.f, 1.f}), other) == pointing);
	CHECK(ShapeOf(PoseHand(false, {0.f, 0.6f, 0.6f, 0.6f, 0.6f}), other) == other);
	// a finger bent a little doesn't end the pointing
	auto const bent{PoseHand(false, {1.f, 0.45f, 1.f, 1.f, 1.f})};
	CHECK(ShapeOf(bent, pointing) == pointing);
	CHECK(ShapeOf(bent, other) == other);
}

TEST_CASE("hand pose: the thumb comes down on the fingers")
{
	auto hand{PoseHand(false, {0.f, 0.f, 1.f, 1.f, 1.f})};
	CHECK_FALSE(ThumbDown(hand, false));
	auto &tip{hand[hand_joint::fingers[0].tip]};
	auto const middle{hand[hand_joint::middleFinger + 2]};
	tip = middle + glm::vec3{-0.02f, 0.f, 0.f};
	CHECK(ThumbDown(hand, false));
	// between the two it stays as it was
	tip = middle + glm::vec3{-0.034f, 0.f, 0.f};
	CHECK_FALSE(ThumbDown(hand, false));
	CHECK(ThumbDown(hand, true));
}
