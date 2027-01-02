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
#include "rendering/common/highlight.h"

#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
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
		{ "text": { "pl": "Załącz baterię", "en": "Switch the battery on" }, "command": "batterytoggle", "control": "battery_sw:", "cover": "universal0:", "view": [0.1, 0.2, -0.3], "done": { "hint": "batteryon" } },
		{ "text": { "en": "Wait for 5 bar" }, "control": "pipepress:", "parts": ["needle", "glass"], "done": { "measure": "brakepipe", "min": 4.8, "max": 5.5 }, "once": true }
	] })", error)};
	REQUIRE(lesson.has_value());
	CHECK(error.empty());
	REQUIRE(lesson->steps.size() == 2);
	auto const &battery{lesson->steps[0]};
	CHECK(text(battery.texts, "pl") == "Załącz baterię");
	CHECK(text(battery.texts, "de") == "Switch the battery on");
	CHECK(battery.command == "batterytoggle");
	CHECK(battery.control == "battery_sw:");
	CHECK(battery.cover == "universal0:");
	CHECK(battery.parts.empty());
	REQUIRE(battery.view.has_value());
	CHECK(*battery.view == glm::vec3{0.1f, 0.2f, -0.3f});
	REQUIRE(battery.done.size() == 1);
	CHECK(battery.done[0].hint == "batteryon");
	CHECK_FALSE(battery.once);
	CHECK_FALSE(battery.guard);
	CHECK(battery.corrections.empty());
	auto const &pipe{lesson->steps[1]};
	CHECK(pipe.command.empty());
	CHECK(pipe.cover.empty());
	CHECK(pipe.parts == std::vector<std::string>{"needle", "glass"});
	CHECK_FALSE(pipe.view.has_value());
	CHECK(pipe.once);
	REQUIRE(pipe.done.size() == 1);
	CHECK_FALSE(in_range(pipe.done[0], 4.7f));
	CHECK(in_range(pipe.done[0], 5.f));
	CHECK_FALSE(in_range(pipe.done[0], 5.6f));
	CHECK(lesson->ending.empty());
	CHECK(lesson->mistakes.empty());
	CHECK_FALSE(lesson->prepared);
}

TEST_CASE("driving lesson: a stop at a place, what the player is told on the way, and the mistake which ends it") {
	std::string error;
	auto const lesson{parse(R"({
	"prepared": true,
	"steps": [
		{ "text": { "en": "Reset the alerter" }, "done": { "hint": "securitysystemreset" }, "guard": true },
		{ "text": { "en": "Stop at the sign" }, "command": "trainbrakeservice", "once": true,
			"done": [ { "measure": "speed", "max": 0.1 }, { "measure": "distance", "to": [-1.8, 0.5, 1200], "min": 0, "max": 20 } ],
			"corrections": [
				{ "text": { "en": "Too early: let the brakes go" }, "command": "trainbrakerelease", "control": "brakectrl:", "parts": ["handle"], "when": [ { "measure": "speed", "max": 0.1 }, { "measure": "brakecylinder", "min": 0.3 } ] },
				{ "text": { "en": "Too early: go nearer" }, "when": { "measure": "speed", "max": 0.1 } } ] } ],
	"mistakes": [ { "text": { "en": "You passed the sign" }, "when": { "measure": "distance", "to": [-1.8, 0.5, 1200], "max": -1 } } ] })", error)};
	CHECK(error.empty());
	REQUIRE(lesson.has_value());
	CHECK(lesson->prepared);
	REQUIRE(lesson->steps.size() == 2);
	CHECK(lesson->steps[0].guard);
	auto const &stop{lesson->steps[1]};
	REQUIRE(stop.done.size() == 2);
	CHECK_FALSE(stop.done[0].place.has_value());
	REQUIRE(stop.done[1].place.has_value());
	CHECK(*stop.done[1].place == glm::vec3{-1.8f, 0.5f, 1200.f});
	REQUIRE(stop.corrections.size() == 2);
	CHECK(stop.corrections[0].command == "trainbrakerelease");
	CHECK(stop.corrections[0].control == "brakectrl:");
	CHECK(stop.corrections[0].parts == std::vector<std::string>{"handle"});
	CHECK(stop.corrections[0].when.size() == 2);
	CHECK(stop.corrections[1].when.size() == 1);
	REQUIRE(lesson->mistakes.size() == 1);
	CHECK(text(lesson->mistakes[0].texts, "en") == "You passed the sign");
	CHECK(in_range(lesson->mistakes[0].when[0], -1.5f));
	// the guard has no number, and isn't counted
	CHECK(number_of(lesson->steps, 0).empty());
	CHECK(number_of(lesson->steps, 1) == "1/1");
	CHECK(number_of(lesson->steps, 2).empty());
}

TEST_CASE("driving lesson: waiting for a signal") {
	std::string error;
	auto const lesson{parse(R"({ "steps": [ { "text": { "en": "Wait for green" }, "done": { "memcell": "stacja1_a_sem_mem", "max": -1 } } ] })", error)};
	CHECK(error.empty());
	REQUIRE(lesson.has_value());
	auto const &signal{lesson->steps[0].done[0]};
	CHECK(signal.memcell == "stacja1_a_sem_mem");
	CHECK(signal.measure.empty());
	CHECK(in_range(signal, -1.f)); // go
	CHECK_FALSE(in_range(signal, 0.f)); // stop
	CHECK(error_of(R"({ "steps": [ { "text": { "en": "A" }, "done": { "memcell": "a" } } ] })") == R"(step 1: "measure" and "memcell" need "min" or "max")");
	CHECK(error_of(R"({ "steps": [ { "text": { "en": "A" }, "done": { "memcell": "a", "measure": "speed", "min": 1 } } ] })") == R"(step 1: "done" needs either "hint", "measure" or "memcell")");
}

TEST_CASE("driving lesson: how far it is to a place") {
	glm::dvec3 const head{0.4, 2.0, 736.0};
	glm::dvec3 const forward{0.0, 0.0, 1.0};
	CHECK(distance_ahead(head, forward, {0.4, 0.5, 1200.0}) == doctest::Approx(464.f)); // the height doesn't count
	CHECK(distance_ahead(head, forward, {0.4, 0.5, 716.0}) == doctest::Approx(-20.f));
	CHECK(distance_ahead(head, -forward, {0.4, 0.5, 716.0}) == doctest::Approx(20.f));
	CHECK(distance_ahead(head, forward, {300.4, 0.5, 1136.0}) == doctest::Approx(500.f)); // past a curve
	CHECK(distance_ahead(head, forward, head) == 0.f);
}

TEST_CASE("driving lesson: the head of the train stays when the player goes to the other cab") {
	for (int const cab : {1, -1}) {
		train_head head;
		// not in a cab yet: the one the vehicle is driven from tells
		head.update(0);
		CHECK(head.is_rear(0, cab) == (cab < 0));
		CHECK(head.is_rear(cab, 0) == (cab < 0));
		head.update(cab);
		// through the engine room to the other cab, which is then the active one
		for (int const at : {0, -cab, 0, cab}) {
			head.update(at);
			CHECK(head.is_rear(at, at) == (cab < 0));
		}
	}
	// told to go back to the cab of the lesson, also from the engine room on the way
	for (int const cab : {1, -1}) {
		train_head at;
		CHECK(at.way_back(cab).empty());
		at.update(cab);
		CHECK(at.way_back(cab).empty());
		CHECK(at.way_back(0) == (cab > 0 ? "cabchangeforward" : "cabchangebackward"));
		CHECK(at.way_back(-cab) == at.way_back(0));
	}
	// the train stands before the sign: seen from the other cab it is still ahead, so nothing was passed
	train_head head;
	head.update(1);
	head.update(-1);
	glm::dvec3 const forward{0.0, 0.0, head.is_rear(-1, -1) ? -1.0 : 1.0};
	CHECK(distance_ahead({0.0, 0.0, 736.0}, forward, {0.0, 0.0, 1200.0}) == doctest::Approx(464.f));
}

TEST_CASE("driving lesson: a loaded game gets only a lesson which can go on") {
	std::string error;
	auto const plain{parse(R"({ "steps": [ { "text": { "en": "A" }, "done": { "measure": "speed", "min": 5 } } ] })", error)};
	REQUIRE(plain.has_value());
	CHECK(can_go_on(*plain));
	auto const prepared{parse(R"({ "prepared": true, "steps": [ { "text": { "en": "A" }, "done": { "measure": "speed", "min": 5 } } ] })", error)};
	REQUIRE(prepared.has_value());
	CHECK_FALSE(can_go_on(*prepared));
	auto const mistaken{parse(R"({ "steps": [ { "text": { "en": "A" }, "done": { "measure": "speed", "min": 5 } } ],
		"mistakes": [ { "text": { "en": "B" }, "when": { "measure": "speed", "min": 50 } } ] })", error)};
	REQUIRE(mistaken.has_value());
	CHECK_FALSE(can_go_on(*mistaken));
}

TEST_CASE("driving lesson: a mistake ends it for good") {
	progress lesson{{false, false}};
	lesson.update({false, false}, 0.05);
	lesson.check(true, progress::settleTime * 0.6);
	lesson.check(false, 0.05); // only a flicker
	lesson.check(true, progress::settleTime * 0.6);
	CHECK_FALSE(lesson.failed());
	lesson.check(true, progress::settleTime * 0.6);
	CHECK(lesson.failed());
	pass(lesson, {true, true}, 5.0);
	lesson.check(false, 5.0);
	CHECK(lesson.failed());
	CHECK(lesson.current() == 0);
	CHECK_FALSE(lesson.finished());
}

TEST_CASE("driving lesson: no mistake counts once the last step is carried out") {
	progress lesson{{false, false}};
	lesson.update({true, false}, 0.05);
	REQUIRE(lesson.current() == 1);
	pass(lesson, {true, true}, progress::settleTime + 0.1);
	REQUIRE(lesson.ticked());
	lesson.check(true, 1.0);
	CHECK_FALSE(lesson.failed());
	pass(lesson, {true, true}, stepTime);
	REQUIRE(lesson.finished());
	lesson.check(true, 1.0);
	CHECK_FALSE(lesson.failed());
	// the tick of an earlier step doesn't save it
	progress earlier{{false, false}};
	pass(earlier, {false, false}, 0.1);
	pass(earlier, {true, false}, progress::settleTime + 0.1);
	REQUIRE(earlier.ticked());
	earlier.check(true, 1.0);
	CHECK(earlier.failed());
}

TEST_CASE("driving lesson: the text of the end has the keys of the player") {
	std::string error;
	auto const lesson{parse(R"({ "steps": [ { "text": { "en": "A" }, "done": { "hint": "batteryon" } } ], "end": { "en": "Stop: {brake} and {power}." } })", error)};
	REQUIRE(lesson.has_value());
	auto const key = [](std::string_view const Name) { return Name == "brake" ? std::string{"B"} : "<" + std::string{Name} + ">"; };
	CHECK(with_keys(text(lesson->ending, "pl"), key) == "Stop: B and <power>.");
	CHECK(with_keys("no key", key) == "no key");
	CHECK(with_keys("{brake}", key) == "B");
	CHECK(with_keys("a } b { c", key) == "a } b { c");
}

TEST_CASE("driving lesson: the author is told what is wrong") {
	CHECK(error_of("{}") == "no steps");
	CHECK(error_of(R"({ "steps": [] })") == "no steps");
	CHECK(error_of(R"({ "steps": [ { "done": { "hint": "batteryon" } } ] })") == "step 1: no text");
	CHECK(error_of(R"({ "steps": [ { "text": { "en": "A" } } ] })") == R"(step 1: "done" needs either "hint", "measure" or "memcell")");
	CHECK(error_of(R"({ "steps": [ { "text": { "en": "A" }, "done": { "measure": "voltage" } } ] })") == R"(step 1: "measure" and "memcell" need "min" or "max")");
	CHECK(error_of(R"({ "steps": [ { "text": { "en": "A" }, "view": [1, 2], "done": { "hint": "batteryon" } } ] })") == R"(step 1: "view" needs three numbers)");
	CHECK(error_of(R"({ "steps": [ { "text": { "en": "A" }, "done": [] } ] })") == R"(step 1: "done" is empty)");
	CHECK(error_of(R"({ "steps": [ { "text": { "en": "A" }, "done": { "measure": "distance", "max": 5 } } ] })") == R"(step 1: "distance" needs "to", and nothing else has it)");
	CHECK(error_of(R"({ "steps": [ { "text": { "en": "A" }, "done": { "measure": "speed", "to": [1, 2, 3], "max": 5 } } ] })") == R"(step 1: "distance" needs "to", and nothing else has it)");
	CHECK(error_of(R"({ "steps": [ { "text": { "en": "A" }, "done": { "measure": "distance", "to": [1, 2], "max": 5 } } ] })") == R"(step 1: "to" needs three numbers)");
	CHECK(error_of(R"({ "steps": [ { "text": { "en": "A" }, "done": { "hint": "batteryon" }, "corrections": [ { "text": { "en": "B" } } ] } ] })") == R"(step 1: "when" needs either "hint", "measure" or "memcell")");
	CHECK(error_of(R"({ "steps": [ { "text": { "en": "A" }, "done": { "hint": "batteryon" } } ], "mistakes": [ { "when": { "hint": "batteryon" } } ] })") == "mistake 1: no text");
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

TEST_CASE("driving lesson: the element on the screen, the arrow at the edge") {
	auto constexpr fov{std::numbers::pi_v<float> / 2.f};
	glm::vec2 const screen{1600.f, 900.f};
	auto const ahead{place({0.f, 0.f, -1.f}, fov, screen, 40.f)};
	CHECK(ahead.visible);
	CHECK(ahead.position.x == doctest::Approx(800.f));
	CHECK(ahead.position.y == doctest::Approx(450.f));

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

TEST_CASE("the element is where it is seen, not at its pivot")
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

TEST_CASE("driving lesson: the view of the driver in the axes of the vehicle") {
	// the first cab looks along the z axis, with the x axis to the left; the second one the other way
	CHECK(vehicle_way({1.f, 2.f, 3.f}, 1) == glm::vec3{-1.f, 2.f, 3.f});
	CHECK(vehicle_way({1.f, 2.f, 3.f}, -1) == glm::vec3{1.f, 2.f, -3.f});
	for (int const cab : {1, -1}) {
		auto const ahead{view_angles(vehicle_way({0.f, 0.f, 1.f}, cab), cab)};
		CHECK(ahead.x == doctest::Approx(0.f));
		CHECK(ahead.y == doctest::Approx(0.f));
		// to the left is a positive yaw, down a negative pitch
		auto const leftdown{view_angles(vehicle_way({-1.f, -std::numbers::sqrt2_v<float>, 1.f}, cab), cab)};
		CHECK(leftdown.x == doctest::Approx(-std::numbers::pi_v<float> / 4.f));
		CHECK(leftdown.y == doctest::Approx(std::numbers::pi_v<float> / 4.f));
	}
	CHECK(view_angles({0.f, 0.f, 0.f}, 1) == glm::vec2{0.f});
}

TEST_CASE("driving lesson: the view glides all of its way and then stays") {
	glide view{{0.f, 0.2f, 0.4f}, {-0.5f, 0.1f}};
	glm::vec3 way{0.f};
	glm::vec2 turn{0.f};
	auto largest{0.f};
	for (int frame{0}; frame < 100; ++frame) {
		auto const change{view.update(0.03)};
		way += change.way;
		turn += change.turn;
		largest = std::max(largest, change.way.z);
	}
	CHECK(way.y == doctest::Approx(0.2f));
	CHECK(way.z == doctest::Approx(0.4f));
	CHECK(turn.x == doctest::Approx(-0.5f));
	CHECK(largest < 0.4f * 0.05f);
	CHECK(view.update(1.0).way == glm::vec3{0.f});
	CHECK(glide{}.update(1.0).turn == glm::vec2{0.f});
}

TEST_CASE("the glow of an element: the part of the screen it may reach") {
	auto const projection{glm::perspective(std::numbers::pi_v<float> / 2.f, 2.f, 0.1f, 100.f)};
	auto const area{gfx::highlight_area(projection, {-0.2f, -0.1f, -1.f}, {0.2f, 0.1f, -1.f}, 2.f)};
	REQUIRE(area.has_value());
	auto constexpr margin{gfx::highlight::reach * 1.1f};
	CHECK(area->x == doctest::Approx(0.45f - margin / 2.f));
	CHECK(area->y == doctest::Approx(0.45f - margin));
	CHECK(area->z == doctest::Approx(0.55f + margin / 2.f));
	CHECK(area->w == doctest::Approx(0.55f + margin));
	// out of the view, behind the camera, and around it
	CHECK_FALSE(gfx::highlight_area(projection, {5.f, 0.f, -1.f}, {5.1f, 0.1f, -1.f}, 2.f).has_value());
	CHECK_FALSE(gfx::highlight_area(projection, {-0.1f, -0.1f, 1.f}, {0.1f, 0.1f, 2.f}, 2.f).has_value());
	CHECK(gfx::highlight_area(projection, glm::vec3{-1.f}, glm::vec3{1.f}, 2.f) == glm::vec4{0.f, 0.f, 1.f, 1.f});
	// the glow reaches as far on each screen, and never goes out
	auto const params{gfx::highlight_params({3840, 2160}, *area, 0.5f)};
	CHECK(params[0].z == doctest::Approx(72.f));
	CHECK(params[0].w == doctest::Approx(0.5f));
	for (int tenth{0}; tenth < 40; ++tenth) {
		auto const time{tenth * 0.1};
		CHECK(gfx::highlight_pulse(time) >= 0.59f);
		CHECK(gfx::highlight_pulse(time) <= 1.f);
	}
}
