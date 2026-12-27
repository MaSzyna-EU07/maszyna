#include "stdafx.h"
#include "doctest.h"

#include "catenary_scene_world.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "world/catenary_network.h"
#include "world/catenary_scene.h"

#include <cstddef>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

// a messenger only cantilever over a pull-off, both listed in the chain on one pole: the spans end at the pole, and none is made between
// the two, where the wires are in one place (its two ends would be one point, which no span could be joined to rightly)

namespace {

std::string sceneOf(std::string const &entries) {
	auto const catalogue{std::string{EU07_UNIT_TESTS_DATA} + "/catenary_scene/catalogue/"};
	catenary_scene_data(catalogue);
	catenary::types().directory(catalogue);
	catenary::types().on_error = [](std::string const &message) { ErrorLog(message); };
	auto const traction{Global.bLoadTraction};
	Global.bLoadTraction = true;
	test::catenary_world::session const session{test::catenary_world::fittings::none};
	cParser parser{entries, cParser::buffer_TEXT, "", true};
	while (parser.getToken<std::string>() == "node") {
		auto const rangeMax{parser.getToken<double>()};
		auto const rangeMin{parser.getToken<double>()};
		auto const name{parser.getToken<std::string>(false)};
		auto const type{parser.getToken<std::string>()};
		catenary_scene_node(parser, type, rangeMax, rangeMin, name, "net.txt", nullptr);
	}
	catenary_scene_resolve();
	auto scene{test::catenary_world::dump(false)};
	Global.bLoadTraction = traction;
	return scene;
}

// the spans of the dump, each its four points as written
std::vector<std::vector<std::string>> spansOf(std::string const &scene) {
	std::vector<std::vector<std::string>> spans;
	std::istringstream lines{scene};
	for (std::string line; std::getline(lines, line);) {
		if (false == line.starts_with("span ")) {
			continue;
		}
		auto &points{spans.emplace_back()};
		for (std::size_t point = 0; point < 4 && std::getline(lines, line); ++point) {
			points.push_back(line);
		}
	}
	return spans;
}

} // namespace

TEST_CASE("catenary scene: a messenger only cantilever over a pull-off splits the span without one of no length between them") {
	std::string const before{"node 1000 0 s0 suspension scheme 1115 1 at 0 5.5 0 rope 0 7.2 0 pole 1665 3.1 0 0 endsuspension\n"
	                         "node 1000 0 s1 suspension scheme 1115 1 at 0 5.5 120 rope 0 7.2 120 pole 1665 3.1 0 120 endsuspension\n"
	                         "node 1000 0 pull suspension scheme 313 1 at 0 5.5 60 rope 0 6.9 60 pole 1665 3.1 0 60 endsuspension\n"
	                         "node 1000 0 hold suspension scheme 1293 1 at 0 5.5 60 rope 0 7.2 60 pole 1665 3.1 0 60 endsuspension\n"
	                         "node -1 0 c chain power zas1 voltage 3000 current 2500 resistivity 0.01 material cu thickness 3 state 0 type YC120-2C suspensions "};
	for (std::string_view const order : {"s0 hold pull s1", "s0 pull hold s1"}) {
		INFO(order);
		auto const spans{spansOf(sceneOf(before + std::string{order} + " endchain\n"))};
		REQUIRE(spans.size() == 2);
		// the messenger is held at the pole, and the two spans meet there
		CHECK(spans[0][1] == "0.000 5.500 60.000");
		CHECK(spans[0][3] == "0.000 7.200 60.000");
		CHECK(spans[1][0] == spans[0][1]);
		CHECK(spans[1][2] == spans[0][3]);
		CHECK(spans[1][1] == "0.000 5.500 120.000");
	}
}
