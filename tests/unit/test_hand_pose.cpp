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

TEST_CASE("hand pose: the grip and the pointer of a hand seen by the headset")
{
	for (auto const left : {false, true})
	{
		auto const joints{PoseHand(left, {0.f, 0.f, 1.f, 1.f, 1.f})};
		auto const grip{GripPose(left, joints)};
		REQUIRE(grip.has_value());
		// the fingers along -y and the thumb at -z, as the joints were made
		CHECK((*grip)[1].y > 0.8f);
		CHECK((*grip)[2].z > 0.8f);
		auto const &[first, tip]{hand_joint::fingers[1]};
		auto const pointer{PointerPose(joints[first + 1], joints[tip], *grip)};
		REQUIRE(pointer.has_value());
		CHECK(glm::distance(-glm::vec3{(*pointer)[2]}, glm::normalize(joints[tip] - joints[first + 1])) < 1e-4f);
	}
}

TEST_CASE("hand pose: joints which don't make a hand give no pose")
{
	auto const hand{PoseHand(false, {})};
	CHECK_FALSE(GripPose(false, hand_joints{}).has_value());
	// the knuckles in line with the wrist
	auto line{hand};
	line[hand_joint::wrist] = {0.f, 0.1f, 0.f};
	line[hand_joint::middleFinger + 1] = glm::vec3{0.f};
	line[hand_joint::indexFinger + 1] = {0.f, 0.02f, 0.f};
	line[hand_joint::littleFinger + 1] = {0.f, -0.02f, 0.f};
	CHECK_FALSE(GripPose(false, line).has_value());
	auto broken{hand};
	broken[hand_joint::palm].x = std::nanf("");
	CHECK_FALSE(GripPose(false, broken).has_value());
	broken = hand;
	broken[hand_joint::wrist].y = std::nanf("");
	CHECK_FALSE(GripPose(false, broken).has_value());

	glm::mat4 const grip{1.f};
	CHECK_FALSE(PointerPose(glm::vec3{0.1f}, glm::vec3{0.1f}, grip).has_value());
	CHECK_FALSE(PointerPose(glm::vec3{std::nanf("")}, glm::vec3{0.1f}, grip).has_value());
	// along the thumb the pose is still a pose
	auto const along{PointerPose(glm::vec3{0.f}, {0.f, 0.f, -0.1f}, grip)};
	REQUIRE(along.has_value());
	for (auto axis{0}; axis < 3; ++axis)
	{
		CHECK(glm::length(glm::vec3{(*along)[axis]}) == doctest::Approx(1.f));
	}
}
