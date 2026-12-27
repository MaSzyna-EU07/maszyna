/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the lesson of driving in the cab (application/drivinglesson.h): its file, the way through its steps, where the element is pointed at

#include "doctest.h"

#include "application/drivinglesson.h"
#include "model/modelbox.h"

#include <glm/gtc/matrix_transform.hpp>

#include <cmath>
#include <numbers>
#include <string>
#include <vector>

using namespace driving_lesson;

namespace {

std::string error_of(std::string const &Text) {
	std::string error;
	CHECK_FALSE(parse(Text, error).has_value());
	return error;
}

// passes the given time in frames
void pass(progress &Progress, std::vector<bool> const &Met, double const Time) {
	double constexpr frame{0.05};
	auto const frames{static_cast<int>(std::ceil(Time / frame))};
	for (int index{0}; index < frames; ++index)
		Progress.update(Met, frame);
}

double constexpr stepTime{progress::settleTime + progress::tickTime + 0.2};

} // namespace

TEST_CASE("driving lesson: the file next to the scenario") {
	CHECK(file_name("scenery/lekcja.scn") == "scenery/lekcja.lesson.json");
	CHECK(file_name("scenery/v1.2/lekcja") == "scenery/v1.2/lekcja.lesson.json");
}

TEST_CASE("driving lesson: a step with all it can have") {
	std::string error;
	auto const lesson{parse(R"({
	// a comment of the author
	"steps": [
		{ "text": { "pl": "Załącz baterię", "en": "Switch the battery on" }, "command": "batterytoggle", "control": "battery_sw:", "cover": "universal0:", "size": 0.05, "done": { "hint": "batteryon" } },
		{ "text": { "en": "Wait for 5 bar" }, "control": "pipepress:", "part": "needle", "done": { "measure": "brakepipe", "min": 4.8, "max": 5.5 }, "once": true }
	] })", error)};
	REQUIRE(lesson.has_value());
	CHECK(error.empty());
	REQUIRE(lesson->steps.size() == 2);
	auto const &battery{lesson->steps[0]};
	CHECK(text(battery, "pl") == "Załącz baterię");
	CHECK(text(battery, "de") == "Switch the battery on");
	CHECK(battery.command == "batterytoggle");
	CHECK(battery.control == "battery_sw:");
	CHECK(battery.cover == "universal0:");
	CHECK(battery.part.empty());
	CHECK(battery.size == doctest::Approx(0.05f));
	CHECK(battery.done.hint == "batteryon");
	CHECK_FALSE(battery.once);
	auto const &pipe{lesson->steps[1]};
	CHECK(pipe.command.empty());
	CHECK(pipe.cover.empty());
	CHECK(pipe.part == "needle");
	CHECK(pipe.size > 0.f);
	CHECK(pipe.once);
	CHECK_FALSE(in_range(pipe.done, 4.7f));
	CHECK(in_range(pipe.done, 5.f));
	CHECK_FALSE(in_range(pipe.done, 5.6f));
}

TEST_CASE("driving lesson: the author is told what is wrong") {
	CHECK(error_of("{}") == "no steps");
	CHECK(error_of(R"({ "steps": [] })") == "no steps");
	CHECK(error_of(R"({ "steps": [ { "done": { "hint": "batteryon" } } ] })") == "step 1: no text");
	CHECK(error_of(R"({ "steps": [ { "text": { "en": "A" } } ] })") == R"(step 1: "done" needs either "hint" or "measure")");
	CHECK(error_of(R"({ "steps": [ { "text": { "en": "A" }, "done": { "measure": "voltage" } } ] })") == R"(step 1: "measure" needs "min" or "max")");
	CHECK_FALSE(error_of("{ \"steps\": [").empty());
	CHECK_FALSE(error_of(R"({ "steps": [ { "text": { "en": 5 }, "done": { "hint": "batteryon" } } ] })").empty());
}

TEST_CASE("driving lesson: what is done already is passed over at the start") {
	progress lesson{{false, false, false}};
	lesson.update({true, true, false}, 0.05);
	CHECK(lesson.current() == 2);
	CHECK_FALSE(lesson.ticked());
}

TEST_CASE("driving lesson: a step carried out is ticked, then the next one comes") {
	progress lesson{{false, false}};
	pass(lesson, {false, false}, 5.0);
	CHECK(lesson.current() == 0);
	pass(lesson, {true, false}, progress::settleTime + 0.1);
	CHECK(lesson.current() == 0);
	CHECK(lesson.ticked());
	pass(lesson, {true, false}, progress::tickTime + 0.1);
	CHECK(lesson.current() == 1);
	CHECK_FALSE(lesson.finished());
	pass(lesson, {true, true}, stepTime);
	CHECK(lesson.finished());
	// the end is the end, whatever is undone later
	pass(lesson, {false, false}, 5.0);
	CHECK(lesson.finished());
}

TEST_CASE("driving lesson: a flicker of the condition doesn't move it") {
	progress lesson{{false, false}};
	pass(lesson, {false, false}, 1.0);
	for (int count{0}; count < 20; ++count) {
		pass(lesson, {true, false}, 0.1);
		pass(lesson, {false, false}, 0.1);
	}
	CHECK(lesson.current() == 0);
	CHECK_FALSE(lesson.ticked());
}

TEST_CASE("driving lesson: it goes back to a step which came undone") {
	progress lesson{{false, false, false}};
	lesson.update({true, true, false}, 0.05);
	pass(lesson, {true, false, false}, progress::undoneTime * 0.5);
	CHECK(lesson.current() == 2);
	pass(lesson, {true, false, false}, progress::undoneTime);
	CHECK(lesson.current() == 1);
	pass(lesson, {true, true, false}, stepTime);
	CHECK(lesson.current() == 2);
}

TEST_CASE("driving lesson: a step of a single time stays carried out") {
	progress lesson{{true, false}};
	lesson.update({false, false}, 0.05);
	pass(lesson, {true, false}, stepTime);
	REQUIRE(lesson.current() == 1);
	pass(lesson, {false, false}, 5.0);
	CHECK(lesson.current() == 1);
}

TEST_CASE("driving lesson: the halo at the element, the arrow at the edge") {
	auto constexpr fov{std::numbers::pi_v<float> / 2.f};
	glm::vec2 const screen{1600.f, 900.f};
	auto const ahead{place({0.f, 0.f, -1.f}, fov, screen, 40.f)};
	CHECK(ahead.visible);
	CHECK(ahead.position.x == doctest::Approx(800.f));
	CHECK(ahead.position.y == doctest::Approx(450.f));
	CHECK(ahead.scale == doctest::Approx(450.f));

	auto const upright{place({0.5f, 0.5f, -1.f}, fov, screen, 40.f)};
	CHECK(upright.visible);
	CHECK(upright.position.x == doctest::Approx(1025.f));
	CHECK(upright.position.y == doctest::Approx(225.f));

	auto const left{place({-5.f, 0.f, -1.f}, fov, screen, 40.f)};
	CHECK_FALSE(left.visible);
	CHECK(left.position.x == doctest::Approx(40.f));
	CHECK(left.position.y == doctest::Approx(450.f));
	CHECK(left.direction.x == doctest::Approx(-1.f));

	auto const below{place({0.f, -5.f, -1.f}, fov, screen, 40.f)};
	CHECK_FALSE(below.visible);
	CHECK(below.position.y == doctest::Approx(860.f));

	// behind the back: to the nearer side, never up side down
	auto const behindright{place({0.2f, 0.f, 2.f}, fov, screen, 40.f)};
	CHECK_FALSE(behindright.visible);
	CHECK(behindright.position.x == doctest::Approx(1560.f));
	auto const behindleft{place({-0.2f, -0.5f, 2.f}, fov, screen, 40.f)};
	CHECK(behindleft.position.x == doctest::Approx(40.f));
	CHECK(behindleft.position.y > 450.f);
	// at the camera itself
	CHECK_FALSE(place({0.f, 0.f, 0.f}, fov, screen, 40.f).visible);
}

TEST_CASE("the halo goes to the middle of what is seen of the element, not to its pivot")
{
	// the needle of the voltmeter of the EP07: its pivot is 31 cm to the left, under another gauge
	glm::mat4 needle{1.f};
	needle[3] = glm::vec4{0.293f, 6.896f, 2.491f, 1.f};
	std::vector<glm::vec3> const tip{{0.2955f, -0.1385f, 0.032f}, {0.3285f, -0.1375f, 0.032f}, {0.3285f, -0.1385f, 0.036f}};
	model_box box;
	CHECK(box.empty());
	CHECK_FALSE(box.middle().has_value());
	box.add(tip, needle);
	REQUIRE(box.middle().has_value());
	CHECK(box.middle()->x == doctest::Approx(0.605f));
	CHECK(box.middle()->y == doctest::Approx(6.758f));
	CHECK(box.middle()->z == doctest::Approx(2.525f));
	// a vertex more on one side doesn't pull the middle towards it
	box.add(std::vector<glm::vec3>{tip[0], tip[0], tip[0]}, needle);
	CHECK(box.middle()->x == doctest::Approx(0.605f));
	// the transform turns the part as well: a flap hinged at its edge
	auto const turned{glm::rotate(glm::mat4{1.f}, glm::radians(90.f), glm::vec3{0.f, 0.f, 1.f})};
	model_box flap;
	flap.add(std::vector<glm::vec3>{{0.f, 0.f, 0.f}, {0.5f, 0.2f, 0.f}}, turned);
	CHECK(flap.middle()->x == doctest::Approx(-0.1f));
	CHECK(flap.middle()->y == doctest::Approx(0.25f));
}
