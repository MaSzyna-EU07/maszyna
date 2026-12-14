#include "stdafx.h"
#include "doctest.h"
#include "simulation/fixedstep.h"

#include <cmath>
#include <numbers>

#include <glm/gtc/matrix_transform.hpp>

// the simulation in frames of a fixed length (simulation/fixedstep.h): how many of them the drawn frames give, and the poses the
// vehicles are drawn in between two of them

namespace fs = simulation::fixed_step;

namespace {

// the frames of the simulation a run of drawn frames of the given length gives, Drawn of them
int frames_of(double const Length, int const Drawn) {
	double accumulator{0.0};
	int frames{0};
	for (int drawn = 0; drawn < Drawn; ++drawn) {
		auto const plan{fs::plan_frames(accumulator, Length)};
		accumulator = plan.leftover;
		frames += plan.frames;
	}
	return frames;
}

fs::pose pose_at(glm::dvec3 const &Position, double const Heading) {
	fs::pose result;
	result.position = Position;
	result.matrix = glm::rotate(glm::dmat4(1.0), Heading, glm::dvec3{0.0, 1.0, 0.0});
	result.front = glm::dvec3(result.matrix * glm::dvec4{0.0, 0.0, 1.0, 0.0});
	result.left = glm::dvec3(result.matrix * glm::dvec4{1.0, 0.0, 0.0, 0.0});
	return result;
}

} // namespace

TEST_CASE("the drawn frames give the same frames of the simulation whatever their rate") {
	// ten seconds at 30, 60, 144 and 13 frames a second, and at drawn frames of exactly a frame of the simulation
	CHECK(frames_of(1.0 / 30.0, 300) == 500);
	CHECK(frames_of(1.0 / 60.0, 600) == 500);
	CHECK(std::abs(frames_of(1.0 / 144.0, 1440) - 500) <= 1);
	CHECK(std::abs(frames_of(1.0 / 13.0, 130) - 500) <= 1);
	CHECK(frames_of(fs::frame, 500) == 500);
}

TEST_CASE("a long drawn frame runs at most so many frames of the simulation, and the drawn frames after it catch up") {
	auto const plan{fs::plan_frames(0.0, 0.5)};
	CHECK(plan.frames == fs::most_frames);
	CHECK(plan.leftover == doctest::Approx(0.5 - fs::most_frames * fs::frame));
	auto const next{fs::plan_frames(plan.leftover, 1.0 / 60.0)};
	CHECK(next.frames == fs::most_frames);
	// the accumulator keeps a second at most: beyond it the simulation slows down
	CHECK(fs::plan_frames(0.9, 0.9).leftover <= fs::most_lag);
	CHECK(fs::plan_frames(0.0, 0.0).frames == 0);
	CHECK(fs::plan_frames(0.0, -1.0).frames == 0);
}

TEST_CASE("with the time sped up the simulation keeps up with it, and back at its own speed keeps no more lag than before") {
	// sixty times: a drawn frame of 1/60 s brings a second of the simulation, all of it run in that frame
	auto const fast{fs::plan_frames(0.0, 1.0, 60.0)};
	CHECK(fast.frames == 50);
	CHECK(fast.leftover == doctest::Approx(0.0));
	// a hitch at that speed is still capped, sixty times higher
	CHECK(fs::plan_frames(0.0, 120.0, 60.0).frames == 60 * fs::most_frames);
	CHECK(fs::plan_frames(0.0, 120.0, 60.0).leftover <= 60.0 * fs::most_lag);
	// back at its own speed with much left in the accumulator: no more than a second of it is kept
	auto const back{fs::plan_frames(30.0, 1.0 / 60.0, 1.0)};
	CHECK(back.frames == fs::most_frames);
	CHECK(back.leftover <= fs::most_lag);
	// slower than its own speed the limits stay as they are
	CHECK(fs::plan_frames(0.0, 0.5, 0.5).frames == fs::most_frames);
}

TEST_CASE("a vehicle is drawn one frame of the simulation behind, between its poses before and after the last one") {
	CHECK(fs::drawn_fraction(0.0) == doctest::Approx(0.0));
	CHECK(fs::drawn_fraction(0.5 * fs::frame) == doctest::Approx(0.5));
	CHECK(fs::drawn_fraction(0.99 * fs::frame) == doctest::Approx(0.99));
	CHECK(fs::drawn_fraction(2.0 * fs::frame) == doctest::Approx(1.0));
}

TEST_CASE("a frame drawn later than its time was taken shows the vehicles that much further on") {
	// 2 ms waiting in the accumulator, and the frames of the simulation took 6 ms of the drawn frame before it's drawn
	CHECK(fs::drawn_leftover(0.002, 0.006, 1.0) == doctest::Approx(0.008));
	CHECK(fs::drawn_fraction(fs::drawn_leftover(0.002, 0.006, 1.0)) == doctest::Approx(0.4));
	// the time sped up goes that much faster meanwhile, the paused time doesn't go at all
	CHECK(fs::drawn_leftover(0.002, 0.006, 2.0) == doctest::Approx(0.014));
	CHECK(fs::drawn_leftover(0.002, 0.006, 0.0) == doctest::Approx(0.002));
	// a clock read before the time of the frame adds nothing
	CHECK(fs::drawn_leftover(0.002, -0.001, 1.0) == doctest::Approx(0.002));
}

TEST_CASE("the poses are blended along the line and the arc, and a jump isn't") {
	auto const before{pose_at({0.0, 0.0, 0.0}, 0.0)};
	auto const after{pose_at({0.0, 0.0, 0.4}, 0.02)};
	auto const half{fs::blend(before, after, 0.5)};
	CHECK(half.position.z == doctest::Approx(0.2));
	// the heading halfway: the front turned by half the angle
	CHECK(std::atan2(half.front.x, half.front.z) == doctest::Approx(0.01));
	CHECK(glm::length(half.front) == doctest::Approx(1.0));
	auto const halfmatrixfront{glm::dvec3(half.matrix * glm::dvec4{0.0, 0.0, 1.0, 0.0})};
	CHECK(std::atan2(halfmatrixfront.x, halfmatrixfront.z) == doctest::Approx(0.01));
	// the ends
	CHECK(fs::blend(before, after, 0.0).position.z == doctest::Approx(0.0));
	CHECK(fs::blend(before, after, 1.0).position.z == doctest::Approx(0.4));
	// a vehicle put elsewhere is drawn where it is now
	auto const moved{pose_at({100.0, 0.0, 0.0}, 0.0)};
	CHECK(fs::blend(before, moved, 0.5).position.x == doctest::Approx(100.0));
}

TEST_CASE("the velocities of a frame are the way the vehicle was drawn to go since the frame before") {
	// 0.42 m further on, as the drawn poses go and not as the speed of the physics times the frame would
	auto const movement{fs::drawn_movement({10.0, 0.0, 20.0}, {10.0, 0.0, 20.42})};
	CHECK(movement.x == doctest::Approx(0.0));
	CHECK(movement.z == doctest::Approx(0.42));
	// standing, no movement
	CHECK(glm::length(fs::drawn_movement({10.0, 0.0, 20.0}, {10.0, 0.0, 20.0})) == doctest::Approx(0.0));
	// a vehicle put somewhere else isn't blurred across the way
	CHECK(glm::length(fs::drawn_movement({10.0, 0.0, 20.0}, {500.0, 0.0, 20.0})) == doctest::Approx(0.0));
}

TEST_CASE("the camera in a cab goes with the drawn pose of its vehicle") {
	auto const physics{pose_at({10.0, 0.0, 20.0}, std::numbers::pi / 2.0)};
	auto const drawn{pose_at({10.0, 0.0, 19.6}, std::numbers::pi / 2.0)};
	// a seat 5 m ahead of the middle of the vehicle, which faces +x
	glm::dvec3 const seat{15.0, 3.0, 20.0};
	auto const carried{fs::carry(seat, physics, drawn)};
	CHECK(carried.x == doctest::Approx(15.0));
	CHECK(carried.y == doctest::Approx(3.0));
	CHECK(carried.z == doctest::Approx(19.6));
	// the same pose leaves the point where it was
	auto const same{fs::carry(seat, physics, physics)};
	CHECK(glm::length(same - seat) == doctest::Approx(0.0));
}
