// the ballast of two joined tracks lying at different heights led together over ramps of 30 degrees (world/TrackBedJoint.h)

#include "stdafx.h"
#include "doctest.h"

#include "world/TrackBedJoint.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace
{

float constexpr degrees30{0.5235988f};

track_bed::Section section(float const Up, float const Half = 2.f)
{
	return {{{Half + 0.5f, Up - 0.5f}, {Half, Up}, {0.f, Up + 0.01f}, {-Half, Up}, {-Half - 0.5f, Up - 0.5f}}};
}

// the ballast of a track along z from From in pieces of the given lengths, as TSegment::RenderLoft() makes it. a track running
// the other way (Way -1) has its left on the other side
gfx::vertex_array loft(track_bed::Section const &Section, float const From, std::vector<float> const &Pieces, float const Way = 1.f)
{
	gfx::vertex_array strip;
	auto z{From};
	auto v{0.f};
	for (auto const piece : Pieces)
	{
		for (auto const &point : Section)
		{
			strip.emplace_back(glm::vec3{Way * point.x, point.y, z}, glm::vec3{0.f, 1.f, 0.f}, glm::vec2{point.x, v});
			strip.emplace_back(glm::vec3{Way * point.x, point.y, z + Way * piece}, glm::vec3{0.f, 1.f, 0.f}, glm::vec2{point.x, v - piece});
		}
		z += Way * piece;
		v -= piece;
	}
	return strip;
}

// the ring at the first end of the strip or at the last
std::vector<glm::vec3> ring(gfx::vertex_array const &Strip, bool const Atend)
{
	std::vector<glm::vec3> points;
	for (std::size_t point = 0; point < track_bed::ringSize; ++point)
		points.push_back(Strip[(Atend ? Strip.size() - 2 * track_bed::ringSize + 1 : 0) + 2 * point].position);
	return points;
}

void check_same(std::vector<glm::vec3> const &Left, std::vector<glm::vec3> const &Right)
{
	REQUIRE(Left.size() == Right.size());
	for (std::size_t point = 0; point < Left.size(); ++point)
		CHECK(glm::distance(Left[point], Right[point]) < 1e-4f);
}

// each piece goes on from where the one before ended
void check_whole(gfx::vertex_array const &Strip)
{
	auto constexpr piece{2 * track_bed::ringSize};
	REQUIRE(Strip.size() % piece == 0);
	for (std::size_t start = piece; start < Strip.size(); start += piece)
	{
		for (std::size_t point = 0; point < track_bed::ringSize; ++point)
		{
			CHECK(glm::distance(Strip[start + 2 * point].position, Strip[start - piece + 2 * point + 1].position) < 1e-5f);
			CHECK(std::abs(Strip[start + 2 * point].texture.y - Strip[start - piece + 2 * point + 1].texture.y) < 1e-5f);
		}
	}
}

} // namespace

TEST_CASE("track bed joint: a step of the ballast is climbed at 30 degrees, half of it on each side of the joint")
{
	auto const low{section(-0.08f)};
	auto const high{section(0.f)};
	auto lower{loft(low, 0.f, {5.f, 5.f})};
	auto higher{loft(high, 10.f, {5.f, 5.f})};
	auto const up{track_bed::MeetHalfway(low, high, false, 5.0)};
	auto const down{track_bed::MeetHalfway(high, low, false, 5.0)};
	CHECK(up.length == doctest::Approx(0.04 / std::tan(degrees30)));
	CHECK(down.length == doctest::Approx(up.length));

	track_bed::LayRamp(lower, up, true);
	track_bed::LayRamp(higher, down, false);

	check_whole(lower);
	check_whole(higher);
	check_same(ring(lower, true), ring(higher, false));
	CHECK(ring(lower, true)[1].y == doctest::Approx(-0.04f));
	// the other ends stay, a ring is added where the ramp ends
	check_same(ring(lower, false), ring(loft(low, 0.f, {5.f}), false));
	CHECK(lower.size() == 30);
	CHECK(lower[20].position.z == doctest::Approx(10.0 - up.length));
	CHECK(lower[20].position.y == doctest::Approx(low[0].y));
	// lit as one slope on both sides, leaning back from where it climbs
	auto const &normal{lower.back().normal};
	CHECK(glm::distance(normal, higher.front().normal) < 1e-4f);
	CHECK(normal.z == doctest::Approx(-std::sin(degrees30)));
}

TEST_CASE("track bed joint: no step, no ramp")
{
	auto const ramp{track_bed::MeetHalfway(section(-0.05f), section(-0.05f), false, 5.0)};
	CHECK(ramp.length == 0.0);
	auto strip{loft(section(-0.05f), 0.f, {5.f})};
	track_bed::LayRamp(strip, ramp, true);
	CHECK(strip.size() == 10);
}

TEST_CASE("track bed joint: tracks joined end to end and of another width meet as well")
{
	auto const narrow{section(-0.05f, 1.8f)};
	auto const wide{section(0.02f, 2.2f)};
	auto first{loft(narrow, 0.f, {4.f})};
	// runs back towards the first one, their last ends joined at z = 4
	auto second{loft(wide, 8.f, {1.f, 3.f}, -1.f)};
	track_bed::LayRamp(first, track_bed::MeetHalfway(narrow, wide, true, 2.0), true);
	track_bed::LayRamp(second, track_bed::MeetHalfway(wide, narrow, true, 2.0), true);
	check_whole(first);
	check_whole(second);
	auto met{ring(second, true)};
	std::ranges::reverse(met);
	check_same(ring(first, true), met);
}

TEST_CASE("track bed joint: a ramp runs over several short pieces and no further than its limit")
{
	auto const low{section(0.f)};
	auto const high{section(1.f)};
	auto const ramp{track_bed::MeetHalfway(low, high, false, 10.0)};
	CHECK(ramp.length == doctest::Approx(0.5 / std::tan(degrees30)));
	auto strip{loft(low, 0.f, {0.25f, 0.25f, 0.25f, 0.25f, 0.25f})};
	track_bed::LayRamp(strip, ramp, false);
	check_whole(strip);
	CHECK(strip.size() == 60);
	for (auto const &vertex : strip)
	{
		auto const middle{vertex.texture.x == 0.f ? 0.01f : 0.f};
		auto const design{std::abs(vertex.texture.x) > 2.1f ? -0.5f : middle};
		auto const lift{0.5 * std::max(0.0, 1.0 - vertex.position.z / ramp.length)};
		CHECK(vertex.position.y == doctest::Approx(design + lift).epsilon(0.001));
	}
	CHECK(track_bed::MeetHalfway(low, high, false, 0.3).length == doctest::Approx(0.3));
}
