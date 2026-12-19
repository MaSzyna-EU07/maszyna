#include "stdafx.h"
#include "doctest.h"

#include <array>

#include "gl/ubo.h"

// the insects on the glasses of a vehicle (gl::meet_insects, gl::glass_insects, mat_bugs_windscreen). One count for the whole
// vehicle, from the speed without its sign, gave the windscreen of the rear cab new insects while the vehicle went back, and the
// side windows as many as the windscreens (#938). Each end now counts its own, only while the vehicle goes towards it

namespace {

// Seconds of driving at Speed (m/s along the vehicle, forward positive), a frame of 0.1 s at a time
void drive(std::array<double, 2> &Bugs, double const Speed, double const Seconds)
{
	for (auto step{0}; step < static_cast<int>(Seconds * 10.0 + 0.5); ++step)
		gl::meet_insects(Bugs, Speed, 0.1);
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

TEST_CASE("glass insects: the glasses and the blades take the count of the end of the driven cab")
{
	gl::scene_ubs scene{};
	std::array<double, 2> const bugs{12.0, 3.0};
	glm::dvec3 const front{0.0, 0.0, 1.0};
	glm::dvec3 const middle{100.0, 2.0, -50.0};
	CHECK(gl::glass_insects(scene, bugs, front, middle, false) == doctest::Approx(12.f));
	CHECK(scene.rain_wind.w == doctest::Approx(12.f));
	CHECK(scene.bugs_front == glm::vec4{0.f, 0.f, 1.f, 12.f});
	CHECK(scene.bugs_middle == glm::vec4{100.f, 2.f, -50.f, 3.f});
	CHECK(gl::glass_insects(scene, bugs, front, middle, true) == doctest::Approx(3.f));
	CHECK(scene.rain_wind.w == doctest::Approx(3.f));
}

TEST_CASE("glass insects: no vehicle leaves the front zero, so the glasses take rain_wind.w")
{
	gl::scene_ubs scene{};
	std::array<double, 2> const bugs{};
	CHECK(gl::glass_insects(scene, bugs, glm::dvec3{0.0}, glm::dvec3{0.0}, false) == 0.f);
	CHECK(scene.bugs_front == glm::vec4{0.f});
}
