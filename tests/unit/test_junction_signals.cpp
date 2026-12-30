#include "stdafx.h"
#include "doctest.h"

#include "world/JunctionLightsModel.h"
#include "world/JunctionSignals.h"
#include "world/JunctionWays.h"

#include <algorithm>
#include <array>
#include <numbers>
#include <string>
#include <string_view>
#include <vector>

// the program of the traffic lights of a junction of roads (world/JunctionSignals.h)

using junction_signals::Arm;
using junction_signals::Aspect;

namespace {

Arm const north{{0.0, 1.0}, 1, 1};
Arm const south{{0.0, -1.0}, 1, 1};
Arm const east{{1.0, 0.0}, 1, 1};
Arm const west{{-1.0, 0.0}, 1, 1};

bool stops(Aspect const Value) {
	return Value == Aspect::red || Value == Aspect::redYellow;
}

} // namespace

TEST_CASE("junction signals: the roads facing each other share a phase") {
	std::array const arms{north, east, south, west};
	auto const program{junction_signals::MakeProgram(arms, 20.0)};
	CHECK(program.greens.size() == 2);
	CHECK(program.phases == std::vector<int>{0, 1, 0, 1});
}

TEST_CASE("junction signals: roads at 135 degrees still face each other") {
	auto const diagonal{0.5 * std::numbers::sqrt2};
	std::array const arms{east, Arm{{-diagonal, diagonal}, 1, 1}, north};
	auto const phases{junction_signals::MakeProgram(arms, 20.0).phases};
	CHECK(phases[0] == phases[1]);
	CHECK(phases[2] != phases[0]);
}

TEST_CASE("junction signals: the side road of a T junction has a phase of its own") {
	std::array const arms{north, east, south};
	auto const program{junction_signals::MakeProgram(arms, 20.0)};
	CHECK(program.greens.size() == 2);
	CHECK(program.phases == std::vector<int>{0, 1, 0});
}

TEST_CASE("junction signals: three roads evenly spread go one by one") {
	std::array const arms{Arm{{0.0, 1.0}, 1, 1}, Arm{{0.866, -0.5}, 1, 1}, Arm{{-0.866, -0.5}, 1, 1}};
	CHECK(junction_signals::MakeProgram(arms, 20.0).greens.size() == 3);
}

TEST_CASE("junction signals: a road nobody comes in by gets no phase and shows red") {
	std::array const arms{north, Arm{{1.0, 0.0}, 0, 1}, south};
	auto const program{junction_signals::MakeProgram(arms, 20.0)};
	CHECK(program.greens.size() == 1);
	CHECK(program.phases == std::vector<int>{0, -1, 0});
	CHECK(junction_signals::AspectOf(program, 1, 5.0) == Aspect::red);
	// nobody to stop the traffic for
	CHECK(junction_signals::AspectOf(program, 0, 1000.0) == Aspect::green);
}

TEST_CASE("junction signals: the green light is kept within its limits") {
	std::array const arms{north, east, south};
	CHECK(junction_signals::MakeProgram(arms, 0.0).greens.front() == junction_signals::shortestGreen);
	CHECK(junction_signals::MakeProgram(arms, 1e6).greens.front() == junction_signals::longestGreen);
}

TEST_CASE("junction signals: the lights go through red and yellow, green, yellow and red") {
	std::array const arms{north, east, south, west};
	auto const program{junction_signals::MakeProgram(arms, 20.0)};
	CHECK(junction_signals::CycleOf(program) == doctest::Approx(52.0));
	CHECK(junction_signals::AspectOf(program, 0, 0.5) == Aspect::redYellow);
	CHECK(junction_signals::AspectOf(program, 0, 1.5) == Aspect::green);
	CHECK(junction_signals::AspectOf(program, 0, 20.5) == Aspect::green);
	CHECK(junction_signals::AspectOf(program, 0, 22.0) == Aspect::yellow);
	CHECK(junction_signals::AspectOf(program, 0, 24.5) == Aspect::red);
	CHECK(junction_signals::AspectOf(program, 1, 24.5) == Aspect::red);
	CHECK(junction_signals::AspectOf(program, 1, 26.5) == Aspect::redYellow);
	CHECK(junction_signals::AspectOf(program, 0, 52.0 + 1.5) == Aspect::green);
}

TEST_CASE("junction signals: roads of different phases never go together") {
	std::array const arms{north, east, south, west};
	auto const program{junction_signals::MakeProgram(arms, 7.0)};
	for (int tick = 0; tick < 2000; ++tick) {
		auto const time{0.1 * tick};
		CAPTURE(time);
		CHECK((stops(junction_signals::AspectOf(program, 0, time)) || stops(junction_signals::AspectOf(program, 1, time))));
		CHECK(junction_signals::AspectOf(program, 0, time) == junction_signals::AspectOf(program, 2, time));
	}
}

TEST_CASE("junction signals: who is too close to stop at the yellow light") {
	CHECK_FALSE(junction_signals::TooCloseToStop(0.0, 0.0));
	CHECK_FALSE(junction_signals::TooCloseToStop(90.0, 50.0 / 3.6));
	CHECK(junction_signals::TooCloseToStop(20.0, 50.0 / 3.6));
}

TEST_CASE("junction signals: the main road is the one going straight on, of two such the wider one") {
	std::array const branch{north, east, south};
	CHECK(junction_signals::MainArms(branch) == std::vector<bool>{true, false, true});
	std::array const crossing{north, Arm{{1.0, 0.0}, 2, 2}, south, Arm{{-1.0, 0.0}, 2, 2}};
	CHECK(junction_signals::MainArms(crossing) == std::vector<bool>{false, true, false, true});
}

TEST_CASE("junction signals: the yellow light flashes from 22 to 6") {
	CHECK_FALSE(junction_signals::AtNight(21));
	CHECK(junction_signals::AtNight(22));
	CHECK(junction_signals::AtNight(0));
	CHECK(junction_signals::AtNight(5));
	CHECK_FALSE(junction_signals::AtNight(6));
	std::array const arms{north, Arm{{1.0, 0.0}, 0, 1}, south};
	auto const program{junction_signals::MakeProgram(arms, 20.0)};
	CHECK(junction_signals::AspectOf(program, 0, 5.0, true) == Aspect::flashingYellow);
	CHECK(junction_signals::AspectOf(program, 0, 5.0, false) == Aspect::green);
	// nobody comes in by this one
	CHECK(junction_signals::AspectOf(program, 1, 5.0, true) == Aspect::red);
}

TEST_CASE("junction signals: the program starts in the morning after yellow and red on all the roads") {
	std::array const arms{north, east, south, west};
	auto const program{junction_signals::MakeProgram(arms, 20.0)};
	for (std::size_t arm = 0; arm < arms.size(); ++arm) {
		CHECK(junction_signals::AspectOf(program, arm, -junction_signals::openingTime) == Aspect::yellow);
		CHECK(junction_signals::AspectOf(program, arm, -1.0) == Aspect::red);
	}
	CHECK(junction_signals::AspectOf(program, 0, 0.0) == Aspect::redYellow);
}

TEST_CASE("junction signals: the lamps of the model light without a glare, no farther than their reach") {
	std::string text;
	SUBCASE("on a post") { text = junction_furniture::LightsModel(false); }
	SUBCASE("on the pole of a mast") { text = junction_furniture::HeadModel(false, false); }
	SUBCASE("over a lane") { text = junction_furniture::HeadModel(true, false); }
	SUBCASE("with an arrow") { text = junction_furniture::HeadModel(true, true); }
	auto const count = [&text](std::string_view const Word) {
		std::size_t result{0};
		for (auto at{text.find(Word)}; at != std::string::npos; at = text.find(Word, at + 1)) {
			++result;
		}
		return result;
	};
	CHECK(count("Type: FreeSpotLight") == 3);
	CHECK(count("LightOnly: true") == 3);
	CHECK(count("CastShadows: false") == 3);
	CHECK(count("HotspotPower: 40.0000\n") == 3);
	CHECK(count("Name: light_on0") + count("Name: Light_On0") == 3);
	CHECK(count("Name: light_off0") + count("Name: Light_Off0") == 3);
	CHECK(count("nan") == 0);
}

TEST_CASE("junction signals: the arm of the mast reaches the middle of the farthest lane, high over the road") {
	CHECK(junction_furniture::LaneReach(0, 3.5) == doctest::Approx(junction_furniture::besideMast + 1.75));
	CHECK(junction_furniture::LaneReach(2, 3.5) == doctest::Approx(junction_furniture::besideMast + 8.75));
	CHECK(junction_furniture::laneHeadBottom > 5.0);
	auto const text{junction_furniture::MastModel(3, 3.5)};
	CHECK(text.find("FreeSpotLight") == std::string::npos);
	CHECK(text.find("nan") == std::string::npos);
	CHECK(junction_furniture::MastModel(2, 3.5) != text);
}

TEST_CASE("junction signals: lanes only for the left turn have a phase of their own after the other lanes") {
	std::array const arms{Arm{{0.0, 1.0}, 3, 2, 1}, east, Arm{{0.0, -1.0}, 3, 2, 1}, west};
	auto const program{junction_signals::MakeProgram(arms, 20.0)};
	CHECK(program.greens.size() == 3);
	CHECK(program.phases == std::vector<int>{0, 2, 0, 2});
	CHECK(program.leftPhases == std::vector<int>{1, 2, 1, 2});
	CHECK(program.greens == std::vector<double>{20.0, 10.0, 20.0});
	CHECK(junction_signals::CycleOf(program) == doctest::Approx(68.0));
	CHECK(junction_signals::AspectOf(program, 0, 5.0, false) == Aspect::green);
	CHECK(junction_signals::LeftAspectOf(program, 0, 5.0, false) == Aspect::red);
	CHECK(junction_signals::AspectOf(program, 0, 28.0, false) == Aspect::red);
	CHECK(junction_signals::LeftAspectOf(program, 0, 28.0, false) == Aspect::green);
	CHECK(junction_signals::LeftAspectOf(program, 2, 28.0, false) == Aspect::green);
	CHECK(junction_signals::LeftAspectOf(program, 0, 38.0, false) == Aspect::yellow);
	CHECK(junction_signals::AspectOf(program, 1, 28.0, false) == Aspect::red);
	CHECK(junction_signals::AspectOf(program, 1, 48.0, false) == Aspect::green);
	CHECK(junction_signals::LeftAspectOf(program, 0, 28.0, true) == Aspect::flashingYellow);
	// the left turn is never open together with the road it crosses
	for (double time = 0.0; time < junction_signals::CycleOf(program); time += 0.25) { // NOSONAR: the steps of 0.25 are exact
		auto const left{junction_signals::LeftAspectOf(program, 0, time, false)};
		CHECK((stops(left) || stops(junction_signals::AspectOf(program, 2, time, false))));
		CHECK((stops(left) || stops(junction_signals::AspectOf(program, 1, time, false))));
	}
}

TEST_CASE("junction signals: a left turn which crosses nobody goes with the rest of its road") {
	// the side road of a T junction
	std::array const arms{north, Arm{{1.0, 0.0}, 2, 1, 1}, south};
	auto const program{junction_signals::MakeProgram(arms, 20.0)};
	CHECK(program.greens.size() == 2);
	CHECK(program.leftPhases == program.phases);
}

TEST_CASE("junction signals: the program goes by the clock of the day") {
	CHECK(junction_signals::ProgramTime(6 * 3600.0) == doctest::Approx(-junction_signals::openingTime));
	CHECK(junction_signals::ProgramTime(6 * 3600.0 + 65.0) == doctest::Approx(60.0));
}

namespace {

struct Drive {
	bool stopped{false};
	double crossing{-1.0}; // [s] after the light turned yellow
};

// a car which brakes evenly to the line when it's held and keeps its speed otherwise. the yellow light, then the red one for a minute
Drive driveAtYellow(double distance, double speed) {
	constexpr double step{0.2};
	junction_signals::Watch light;
	light.Look(Aspect::green, step, distance, speed, false);
	for (int tick = 0; tick < 300; ++tick) {
		auto const time{tick * step};
		light.Look(time < junction_signals::yellowTime ? Aspect::yellow : Aspect::red, step, distance, speed, false);
		if (light.Closed()) {
			speed = std::max(0.0, speed - speed * speed / (2.0 * std::max(distance, 0.1)) * step);
			if (speed < 0.3) {
				speed = 0.0;
			}
		}
		distance -= speed * step;
		if (distance <= 0.0) {
			return {false, time + step};
		}
	}
	return {speed < 0.5, -1.0};
}

} // namespace

TEST_CASE("junction signals: a car which brakes for the yellow light isn't let go on by it later") {
	for (int metres = 26; metres <= 60; metres += 2) {
		CAPTURE(metres);
		auto const drive{driveAtYellow(metres, 10.0)};
		CHECK(drive.stopped != junction_signals::TooCloseToStop(metres, 10.0));
		// before the other roads are let in
		CHECK((drive.stopped || drive.crossing <= junction_signals::yellowTime + junction_signals::clearanceTime));
	}
	CHECK(driveAtYellow(50.0, 10.0).stopped);
	CHECK(driveAtYellow(60.0, 10.0).stopped);
	auto const close{driveAtYellow(15.0, 10.0)};
	CHECK_FALSE(close.stopped);
	CHECK(close.crossing <= junction_signals::yellowTime);
}

TEST_CASE("junction signals: a fast car stops for the yellow light or goes on, and the others are told of the one which goes on") {
	for (auto const speed : std::array{14.0, 17.0, 19.0, 25.0}) {
		for (int metres = 20; metres <= 240; metres += 5) {
			CAPTURE(speed);
			CAPTURE(metres);
			auto const drive{driveAtYellow(metres, speed)};
			CHECK(drive.stopped != junction_signals::TooCloseToStop(metres, speed));
			junction_signals::Watch light;
			light.Look(Aspect::yellow, 0.2, metres, speed, false);
			CHECK(light.Passing() != light.Closed());
			CHECK(light.Passing() == junction_signals::TooCloseToStop(metres, speed));
			// it may still be on its way under the red light
			light.Look(Aspect::red, 5.0, metres, speed, false);
			CHECK(light.Passing() == junction_signals::TooCloseToStop(metres, speed));
		}
	}
	junction_signals::Watch light;
	light.Look(Aspect::green, 0.2, 20.0, 14.0, false);
	CHECK_FALSE(light.Passing());
}

TEST_CASE("junction signals: one which waited to turn left goes behind the others, till the next roads are let in") {
	using enum Aspect;
	junction_signals::Watch light;
	light.Look(yellow, 0.2, 1.0, 0.0, true);
	CHECK_FALSE(light.Closed());
	light.Look(red, 1.0, 1.0, 0.0, false);
	CHECK_FALSE(light.Closed());
	light.Look(red, 1.2, 1.0, 0.0, false);
	CHECK(light.Closed());
	// the one behind it isn't let go with it
	junction_signals::Watch next;
	next.Look(yellow, 0.2, 1.0, 0.0, true);
	next.NewVehicle();
	next.Look(red, 0.2, 5.0, 2.0, false);
	CHECK(next.Closed());
	next.Look(green, 0.2, 1.0, 0.0, false);
	CHECK_FALSE(next.Closed());
}

TEST_CASE("junction signals: a car found under the red light goes on when it's too close to stop") {
	for (auto const shown : std::array{Aspect::red, Aspect::redYellow}) {
		CAPTURE(static_cast<int>(shown));
		junction_signals::Watch close;
		close.Look(shown, 0.2, 5.0, 10.0, false);
		CHECK(close.Passing());
		CHECK_FALSE(close.Closed());
		// also as its own light goes on to the next one
		close.Look(Aspect::redYellow, 0.2, 3.0, 10.0, false);
		CHECK_FALSE(close.Closed());
		junction_signals::Watch distant;
		distant.Look(shown, 0.2, 60.0, 10.0, false);
		CHECK(distant.Closed());
		// it brakes, and isn't let go on near the line
		distant.Look(shown, 0.2, 5.0, 5.0, false);
		CHECK(distant.Closed());
		junction_signals::Watch standing;
		standing.Look(shown, 0.2, 1.0, 0.0, false);
		CHECK(standing.Closed());
	}
	// the lane was empty as the light turned red: the one which comes later is to stop
	junction_signals::Watch empty;
	empty.Look(Aspect::red, 0.2, 1000.0, 0.0, false);
	empty.NewVehicle();
	empty.Look(Aspect::red, 0.2, 5.0, 10.0, false);
	CHECK(empty.Closed());
}

TEST_CASE("junction signals: a watch put back from a saved game lets the same vehicles go on") {
	// too close to stop as the light turned yellow, let go on, and braking for another car by the time the game is saved
	junction_signals::Watch light;
	light.Look(Aspect::yellow, 0.2, 10.0, 14.0, false);
	light.Look(Aspect::red, 0.6, 6.0, 5.0, false);
	REQUIRE(light.Passing());
	junction_signals::Watch loaded;
	loaded.Restore(light.Kept());
	junction_signals::Watch anew;
	for (auto *watch : {&light, &loaded, &anew}) {
		watch->Look(Aspect::red, 0.2, 5.5, 2.0, false);
	}
	CHECK(loaded.Passing());
	CHECK(loaded.Kept() == light.Kept());
	// one which knows nothing of the look at the yellow light holds it
	CHECK(anew.Closed());
	// the time of the red light goes on too: standing, it's held once the other roads are let in
	light.Look(Aspect::red, 1.3, 5.5, 0.0, false);
	loaded.Look(Aspect::red, 1.3, 5.5, 0.0, false);
	CHECK(light.Closed());
	CHECK(loaded.Closed());
}

TEST_CASE("junction ways: the ways out are told apart from the leftmost one") {
	using enum junction_ways::Kind;
	using Kinds = std::vector<junction_ways::Kind>;
	CHECK(junction_ways::KindsOf(std::array{1.5, 0.0, -1.5}) == Kinds{left, straight, right});
	CHECK(junction_ways::KindsOf(std::array{1.5, 0.0}) == Kinds{left, straight});
	CHECK(junction_ways::KindsOf(std::array{1.5, -1.5}) == Kinds{left, right});
	// a fork
	CHECK(junction_ways::KindsOf(std::array{0.5, -0.5}) == Kinds{left, right});
	CHECK(junction_ways::KindsOf(std::array{2.0, 1.2}) == Kinds{left, straight});
	CHECK(junction_ways::KindsOf(std::array{-1.2, -2.0}) == Kinds{straight, right});
	CHECK(junction_ways::KindsOf(std::array<double, 0>{}).empty());
}
