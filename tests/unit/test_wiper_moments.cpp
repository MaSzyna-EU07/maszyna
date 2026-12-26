#include "stdafx.h"
#include "doctest.h"

#include <array>
#include <vector>

#include "gl/ubo.h"

// the moments the blades of the wipers left their ends, which give the glass under them its insects (gl::wiper_moments,
// mat_bugs_windscreen). They were taken anew in every frame a blade rested at an end, and a place of the glass which took
// such a moment got a new set of insects in every frame: they flickered where the blades go (#681). Kept while a blade rests,
// they missed the moment a blade left the park in one step past its band (below 50 fps for a WiperSpeed of 0.8 s), and the
// first stroke swapped the insects met during the rest for another set instead of wiping them.

namespace {

// a scene block as the renderers start it: no moments, no insects met
gl::scene_ubs fresh_scene()
{
	gl::scene_ubs scene{};
	scene.wiper_timer_out = glm::vec4{-1000.f};
	scene.wiper_timer_return = glm::vec4{-1000.f};
	scene.wiper_bugs_out = glm::vec4{-1.f};
	scene.wiper_bugs_return = glm::vec4{-1.f};
	scene.wiper_bugs_out_rear = glm::vec4{-1.f};
	scene.wiper_bugs_return_rear = glm::vec4{-1.f};
	return scene;
}

// one frame of blade 0: the clock at Time, the blade from Last (-1 for the first frame) to Position, the insects met Bugs by the
// glasses at the front end (none at the rear one).
// Gives back the place, the Last of the next frame
double frame(gl::scene_ubs &Scene, double const Last, double const Position, float const Time, float const Bugs)
{
	Scene.time = Time;
	gl::wiper_moments(Scene, 0, Position, Last, glm::vec2{Bugs, 0.f});
	return Position;
}

} // namespace

TEST_CASE("wiper moments: a blade resting in the park keeps the moment it came to rest")
{
	auto scene{fresh_scene()};
	auto last{frame(scene, -1.0, 0.0, 1.f, 10.f)};
	for (int second = 2; second <= 5; ++second)
	{
		last = frame(scene, last, 0.0, static_cast<float>(second), 10.f * static_cast<float>(second));
	}
	CHECK(scene.wiper_timer_out[0] == doctest::Approx(1.0));
	CHECK(scene.wiper_bugs_out[0] == doctest::Approx(10.0));
	CHECK(scene.wiper_timer_return[0] == doctest::Approx(-1000.0));
}

TEST_CASE("wiper moments: a blade leaving the park in one step past its band takes the moment of that step")
{
	auto scene{fresh_scene()};
	auto last{frame(scene, -1.0, 0.0, 1.f, 10.f)};
	last = frame(scene, last, 0.0, 2.f, 20.f);
	// a frame of 1/40 s with a WiperSpeed of 0.8 s: the blade goes from 0 to past .025 at once
	frame(scene, last, 0.03125, 3.f, 30.f);
	CHECK(scene.wiper_timer_out[0] == doctest::Approx(3.0));
	CHECK(scene.wiper_bugs_out[0] == doctest::Approx(30.0));
}

TEST_CASE("wiper moments: the far end, reached, rested at and left")
{
	auto scene{fresh_scene()};
	auto last{frame(scene, -1.0, 0.5, 1.f, 10.f)};
	CHECK(scene.wiper_timer_return[0] == doctest::Approx(-1000.0));
	last = frame(scene, last, 1.0, 2.f, 20.f);
	CHECK(scene.wiper_timer_return[0] == doctest::Approx(2.0));
	last = frame(scene, last, 1.0, 3.f, 30.f);
	CHECK(scene.wiper_timer_return[0] == doctest::Approx(2.0));
	// back from the end in one step past its band
	frame(scene, last, 0.96, 4.f, 40.f);
	CHECK(scene.wiper_timer_return[0] == doctest::Approx(4.0));
	CHECK(scene.wiper_bugs_return[0] == doctest::Approx(40.0));
	CHECK(scene.wiper_timer_out[0] == doctest::Approx(-1000.0));
}

TEST_CASE("wiper moments: a change below a millionth counts as rest")
{
	auto scene{fresh_scene()};
	auto last{frame(scene, -1.0, 0.0, 1.f, 10.f)};
	frame(scene, last, 1e-7, 2.f, 20.f);
	CHECK(scene.wiper_timer_out[0] == doctest::Approx(1.0));
}

TEST_CASE("wiper blades: the channels of the vehicle's blades, the other way round from the rear cab, and the empty ones")
{
	std::vector const positions{0.25, 0.75};
	std::vector<bool> const directions{false, true};

	auto forward{fresh_scene()};
	std::array<double, 4> last{-1.0, -1.0, 0.5, 0.5};
	gl::wiper_blades(forward, last, positions, directions, {0, 1, -1, -1}, 0.f, glm::vec2{0.f});
	CHECK(forward.wiper_pos[0] == doctest::Approx(0.25));
	CHECK(forward.wiper_pos[1] == doctest::Approx(1.75)); // on its way back
	CHECK(last[0] == doctest::Approx(0.25));
	CHECK(last[1] == doctest::Approx(0.75));
	// no blade in channels 2 and 3: not wiped, no moments
	CHECK(forward.wiper_pos[2] == doctest::Approx(0.0));
	CHECK(forward.wiper_timer_out[3] == doctest::Approx(-1000.0));
	CHECK(forward.wiper_bugs_return[3] == doctest::Approx(-1.0));
	CHECK(last[2] == doctest::Approx(-1.0));
	CHECK(last[3] == doctest::Approx(-1.0));

	auto reversed{fresh_scene()};
	std::array<double, 4> lastreversed{-1.0, -1.0, -1.0, -1.0};
	gl::wiper_blades(reversed, lastreversed, positions, directions, {1, 0, -1, -1}, 0.f, glm::vec2{0.f});
	CHECK(reversed.wiper_pos[0] == doctest::Approx(1.75));
	CHECK(reversed.wiper_pos[1] == doctest::Approx(0.25));
}
