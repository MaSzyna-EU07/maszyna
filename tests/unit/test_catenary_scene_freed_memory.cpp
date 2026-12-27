// the parts of a cantilever are kept in a vector the scene of the catenary (world/catenary_scene.cpp) adds to while it works them out: what
// it reads of the parts already there has to be right after the vector moved to a larger block too. The catalogue is the one of
// test_catenary_scene_characterisation.cpp
#include "stdafx.h"

#include "catenary_scene_world.h"
#include "doctest.h"
#include "freed_memory.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "world/catenary_network.h"
#include "world/catenary_scene.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <sstream>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

namespace {

// the scene of the entries, all of it as text
std::string sceneOf(std::string const &entries, test::catenary_world::fittings const fittings = test::catenary_world::fittings::none) {
	auto const catalogue{std::string{EU07_UNIT_TESTS_DATA} + "/catenary_scene/catalogue/"};
	catenary_scene_data(catalogue);
	catenary::types().directory(catalogue);
	catenary::types().on_error = [](std::string const &message) { ErrorLog(message); };
	auto const traction{Global.bLoadTraction};
	Global.bLoadTraction = true;
	test::catenary_world::session const session{fittings};
	std::string scene;
	{
		test::freed_memory_filled const filled;
		cParser parser{entries, cParser::buffer_TEXT, "", true};
		while (parser.getToken<std::string>() == "node") {
			auto const rangeMax{parser.getToken<double>()};
			auto const rangeMin{parser.getToken<double>()};
			auto const name{parser.getToken<std::string>(false)};
			auto const type{parser.getToken<std::string>()};
			catenary_scene_node(parser, type, rangeMax, rangeMin, name, "net.txt", nullptr);
		}
		catenary_scene_resolve();
		scene = test::catenary_world::dump(true);
	}
	Global.bLoadTraction = traction;
	return scene;
}

std::ptrdiff_t linesWith(std::string const &text, std::string_view const what) {
	std::istringstream lines{text};
	std::ptrdiff_t count{0};
	for (std::string line; std::getline(lines, line);) {
		count += line.find(what) != std::string::npos ? 1 : 0;
	}
	return count;
}

// the largest number of the text, whatever its sign
double largestIn(std::string const &text) {
	std::istringstream words{text};
	double largest{0.0};
	for (std::string word; words >> word;) {
		double value{0.0};
		if (auto const [end, error]{std::from_chars(word.data(), word.data() + word.size(), value)}; error == std::errc{} && end == word.data() + word.size()) {
			largest = std::max(largest, std::abs(value));
		}
	}
	return largest;
}

// the angles each copy of the model is turned by, in degrees
std::vector<std::array<double, 3>> turnsOf(std::string const &text, std::string_view const model) {
	constexpr std::string_view word{"angles "};
	std::istringstream lines{text};
	std::vector<std::array<double, 3>> result;
	for (std::string line; std::getline(lines, line);) {
		auto const at{line.find(word)};
		if (at == std::string::npos || line.find(model) == std::string::npos) {
			continue;
		}
		std::istringstream numbers{line.substr(at + word.size())};
		auto &turn{result.emplace_back()};
		numbers >> turn[0] >> turn[1] >> turn[2];
	}
	return result;
}

double sineOf(double const degrees) {
	return std::sin(degrees * std::numbers::pi / 180.0);
}

} // namespace

TEST_CASE("catenary scene: the slack of the cord of a tied up steady arm, with the parts moved in the memory") {
	auto const scene{sceneOf("node 1000 0 t0 suspension scheme 1115 1 at 30 5.5 10 rope 30 7.2 10 pole 1701-01 33.1 0 10 dismantled construction endsuspension\n")};
	CAPTURE(scene);
	// the cord itself, a turn and a half round the tube in 12 pieces with one to it, and the end hanging down
	CHECK(linesWith(scene, "/4490-00.t3d") == 1 + 13 + 1);
	// a part without its name
	CHECK(linesWith(scene, "/.t3d") == 0);
	CHECK(largestIn(scene) < 2000.0);
}

TEST_CASE("catenary scene: the back and the leads of a lightning arrester, with the parts moved in the memory") {
	auto const scene{sceneOf("node 1000 0 t0 suspension scheme 1115 1 at 30 5.5 10 rope 30 7.2 10 pole 1701-01 33.1 0 10 arrester 0 arrester_earth_at 0.3 endsuspension\n"
		"node 1000 0 t1 suspension scheme 1115 1 at 30 5.5 60 rope 30 7.2 60 pole 1701-01 33.1 0 60 arrester 0 endsuspension\n"
		"node 1000 0 c chain power zas1 voltage 3000 current 2500 resistivity 0.01 material cu thickness 3 state 0 type YC120-2C suspensions t0 t1 endchain\n")};
	CAPTURE(scene);
	CHECK(linesWith(scene, "/7310-03.t3d") == 2);
	auto const backs{turnsOf(scene, "/7310-00.t3d")};
	CHECK(backs.size() == 2);
	for (auto const &turn : backs) {
		// upright, as the pole is
		CHECK(std::abs(sineOf(turn[0])) < 0.001);
		CHECK(std::abs(sineOf(turn[2])) < 0.001);
	}
	// the leads are solids of the span: the points of a lead from a wrong place are far away. The voltage and the current are the largest
	CHECK(largestIn(scene) < 4000.0);
}

TEST_CASE("catenary scene: the clamp of an arrester lead is a model from the loading of the scenery on") {
	auto const scene{sceneOf("node 1000 0 t0 suspension scheme 1115 1 at 30 5.5 10 rope 30 7.2 10 pole 1701-01 33.1 0 10 arrester 0 endsuspension\n"
		"node 1000 0 t1 suspension scheme 1115 1 at 30 5.5 60 rope 30 7.2 60 pole 1701-01 33.1 0 60 endsuspension\n"
		"node 1000 0 c chain power zas1 voltage 3000 current 2500 resistivity 0.01 material cu thickness 3 state 0 type YC120-2C suspensions t0 t1 endchain\n",
		test::catenary_world::fittings::registered)};
	CAPTURE(scene);
	// the messenger is 120 mm2: 5570-02
	CHECK(linesWith(scene, "/5570-02.t3d") == 1);
}
