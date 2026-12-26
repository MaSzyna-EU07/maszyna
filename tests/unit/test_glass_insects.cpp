#include "stdafx.h"
#include "doctest.h"

#include <array>
#include <vector>

#include "gl/ubo.h"
#include "rendering/common/glassinsects.h"

// the insects on the glasses of a vehicle (gl::MeetInsects, gfx::GlassInsects, mat_bugs_windscreen). One count for the whole
// vehicle, from the speed without its sign, gave the windscreen of the rear cab new insects while the vehicle went back, and the
// side windows as many as the windscreens (#938). Each end now counts its own, only while the vehicle goes towards it, and each
// cab keeps the memory of its own blades

namespace {

// Seconds of driving at Speed (m/s along the vehicle, forward positive), a frame of 0.1 s at a time
void drive(std::array<double, 2> &Bugs, double const Speed, double const Seconds)
{
	for (auto step{0}; step < static_cast<int>(Seconds * 10.0 + 0.5); ++step)
		gl::MeetInsects(Bugs, Speed, 0.1);
}

// the same with the glasses of a vehicle
void drive(gfx::GlassInsects &Glasses, gl::scene_ubs &Scene, double const Speed, double const Seconds)
{
	for (auto step{0}; step < static_cast<int>(Seconds * 10.0 + 0.5); ++step)
		Glasses.Meet(Scene, true, Speed, 0.1);
}

// a frame of one blade of a vehicle seen from Cab at the clock Time, at Position (dWiperPos)
void blade(gfx::GlassInsects &Glasses, gl::scene_ubs &Scene, int const Cab, float const Time, double const Position)
{
	Scene.time = Time;
	std::vector const positions{Position};
	std::vector<bool> const directions{false};
	// the one blade of the vehicle in channel R, from either cab
	Glasses.Blades(Scene, positions, directions, Cab, {0, -1, -1, -1}, 0.f);
}

} // namespace

TEST_CASE("glass insects: only the end the vehicle goes towards meets them")
{
	std::array<double, 2> bugs{};
	drive(bugs, 100.0 / 3.6, 60.0); // a minute forward at 100 km/h
	CHECK(bugs[0] == doctest::Approx(60.0));
	CHECK(bugs[1] == 0.0);
	drive(bugs, -100.0 / 3.6, 30.0); // half a minute back at 100 km/h
	CHECK(bugs[0] == doctest::Approx(60.0)); // the front keeps what it had
	CHECK(bugs[1] == doctest::Approx(30.0));
}

TEST_CASE("glass insects: none below 20 km/h, either way")
{
	std::array<double, 2> bugs{};
	drive(bugs, 19.0 / 3.6, 60.0);
	drive(bugs, -19.0 / 3.6, 60.0);
	CHECK(bugs[0] == 0.0);
	CHECK(bugs[1] == 0.0);
	drive(bugs, 60.0 / 3.6, 80.0); // at 60 km/h half as many as at 100
	CHECK(bugs[0] == doctest::Approx(40.0));
}

TEST_CASE("glass insects: the glasses get both ends and the front of the vehicle, the others the whole vehicle")
{
	gl::scene_ubs scene{};
	gfx::GlassInsects glasses;
	glasses.Forget(scene);
	drive(glasses, scene, 100.0 / 3.6, 12.0);
	drive(glasses, scene, -100.0 / 3.6, 3.0);
	glasses.Publish(scene, glm::dvec3{0.0, 0.0, 1.0});
	CHECK(scene.bugs_axis == glm::vec4{0.f, 0.f, 1.f, 0.f});
	CHECK(scene.bugs_ends.x == doctest::Approx(12.f));
	CHECK(scene.bugs_ends.y == doctest::Approx(3.f));
	CHECK(scene.rain_wind.w == doctest::Approx(15.f)); // as the one count before
	glasses.Publish(scene, glm::dvec3{0.0});
	CHECK(scene.bugs_axis == glm::vec4{0.f}); // no vehicle: the glasses take rain_wind.w
}

TEST_CASE("glass insects: the cab is the one the crew is in, else the driven one")
{
	CHECK(gfx::GlassInsects::Cab(1, 1) == 1);
	CHECK(gfx::GlassInsects::Cab(-1, -1) == -1);
	CHECK(gfx::GlassInsects::Cab(1, -1) == -1); // walked to the rear cab, the front one left active (no automatic activation)
	CHECK(gfx::GlassInsects::Cab(0, -1) == -1); // in the rear cab, not activated
	CHECK(gfx::GlassInsects::Cab(-1, 0) == -1); // no crew: the driven cab
	CHECK(gfx::GlassInsects::Cab(0, 0) == 0);
}

TEST_CASE("glass insects: the blades keep the insects of both ends at their moments")
{
	gl::scene_ubs scene{};
	gfx::GlassInsects glasses;
	glasses.Forget(scene);
	drive(glasses, scene, 100.0 / 3.6, 12.0);
	drive(glasses, scene, -100.0 / 3.6, 3.0);
	blade(glasses, scene, 1, 5.f, 0.0); // leaves the park
	CHECK(scene.wiper_timer_out[0] == doctest::Approx(5.f));
	CHECK(scene.wiper_bugs_out[0] == doctest::Approx(12.f));
	CHECK(scene.wiper_bugs_out_rear[0] == doctest::Approx(3.f));
}

TEST_CASE("glass insects: each cab keeps the memory of its own blades")
{
	gl::scene_ubs scene{};
	gfx::GlassInsects glasses;
	glasses.Forget(scene);
	drive(glasses, scene, 100.0 / 3.6, 10.0);
	blade(glasses, scene, 1, 5.f, 0.0); // the blade of the front cab wipes
	blade(glasses, scene, 1, 6.f, 0.5); // leaving the park in this frame
	CHECK(scene.wiper_timer_out[0] == doctest::Approx(6.f));

	blade(glasses, scene, -1, 7.f, 0.5); // to the rear cab: its blades never went, nothing known of them
	CHECK(scene.wiper_timer_out[0] == doctest::Approx(-1000.f));
	CHECK(scene.wiper_bugs_out[0] == doctest::Approx(-1.f));
	blade(glasses, scene, -1, 8.f, 0.0); // they wipe there
	CHECK(scene.wiper_timer_out[0] == doctest::Approx(8.f));

	blade(glasses, scene, 1, 9.f, 0.5); // back in the front cab: its glass as its blades left it
	CHECK(scene.wiper_timer_out[0] == doctest::Approx(6.f));
	CHECK(scene.wiper_bugs_out[0] == doctest::Approx(10.f));
	blade(glasses, scene, -1, 10.f, 0.0);
	CHECK(scene.wiper_timer_out[0] == doctest::Approx(8.f));
}

TEST_CASE("glass insects: the rain or the winter washes them off, and what the blades of both cabs knew of them")
{
	gl::scene_ubs scene{};
	gfx::GlassInsects glasses;
	glasses.Forget(scene);
	drive(glasses, scene, 100.0 / 3.6, 10.0);
	blade(glasses, scene, -1, 5.f, 0.0);
	blade(glasses, scene, 1, 6.f, 0.0);
	glasses.Meet(scene, false, 100.0 / 3.6, 0.1);
	CHECK(glasses.Bugs()[0] == 0.0);
	CHECK(scene.wiper_bugs_out[0] == doctest::Approx(-1.f));
	CHECK(scene.wiper_timer_out[0] == doctest::Approx(6.f)); // the moments stay, for the rain
	blade(glasses, scene, -1, 7.f, 0.0);
	CHECK(scene.wiper_bugs_out[0] == doctest::Approx(-1.f));
	CHECK(scene.wiper_bugs_out_rear[0] == doctest::Approx(-1.f));
}
