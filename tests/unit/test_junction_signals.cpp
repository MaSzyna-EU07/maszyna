#include "stdafx.h"
#include "doctest.h"

#include "world/JunctionLightsModel.h"
#include "world/JunctionSignals.h"

#include <array>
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
	CHECK(program.count == 2);
	CHECK(program.phases == std::vector<int>{0, 1, 0, 1});
}

TEST_CASE("junction signals: the side road of a T junction has a phase of its own") {
	std::array const arms{north, east, south};
	auto const program{junction_signals::MakeProgram(arms, 20.0)};
	CHECK(program.count == 2);
	CHECK(program.phases == std::vector<int>{0, 1, 0});
}

TEST_CASE("junction signals: three roads evenly spread go one by one") {
	std::array const arms{Arm{{0.0, 1.0}, 1, 1}, Arm{{0.866, -0.5}, 1, 1}, Arm{{-0.866, -0.5}, 1, 1}};
	CHECK(junction_signals::MakeProgram(arms, 20.0).count == 3);
}

TEST_CASE("junction signals: a road nobody comes in by gets no phase and shows red") {
	std::array const arms{north, Arm{{1.0, 0.0}, 0, 1}, south};
	auto const program{junction_signals::MakeProgram(arms, 20.0)};
	CHECK(program.count == 1);
	CHECK(program.phases == std::vector<int>{0, -1, 0});
	CHECK(junction_signals::AspectOf(program, 1, 5.0) == Aspect::red);
	// nobody to stop the traffic for
	CHECK(junction_signals::AspectOf(program, 0, 1000.0) == Aspect::green);
}

TEST_CASE("junction signals: the green light is kept within its limits") {
	std::array const arms{north, east, south};
	CHECK(junction_signals::MakeProgram(arms, 0.0).green == junction_signals::shortestGreen);
	CHECK(junction_signals::MakeProgram(arms, 1e6).green == junction_signals::longestGreen);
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
	CHECK_FALSE(junction_signals::TooCloseToStop(60.0, 50.0 / 3.6));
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
	CHECK(program.count == 3);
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
	CHECK(program.count == 2);
	CHECK(program.leftPhases == program.phases);
}
