// a cantilever of a chain with a middle anchor turns on its hinges with the temperature, in its place (world/catenary_scene.cpp): the guys
// of its pole stand in the ground and stay. The catalogue is the one of test_catenary_scene_characterisation.cpp
#include "stdafx.h"

#include "catenary_scene_world.h"
#include "doctest.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "world/catenary_network.h"
#include "world/catenary_scene.h"

#include <algorithm>
#include <iterator>
#include <sstream>
#include <string>
#include <vector>

namespace {

// the catalogue of the tests read, the catenary on and 10 degrees; all as it was before once the object goes
class catalogue {
  public:
	catalogue() {
		auto const folder{std::string{EU07_UNIT_TESTS_DATA} + "/catenary_scene/catalogue/"};
		catenary_scene_data(folder);
		catenary::types().directory(folder);
		catenary::types().on_error = [](std::string const &message) { ErrorLog(message); };
		Global.bLoadTraction = true;
		Global.AirTemperature = 10.0;
	}
	~catalogue() {
		Global.bLoadTraction = m_traction;
		Global.AirTemperature = m_temperature;
	}
	catalogue(catalogue const &) = delete;
	catalogue &operator=(catalogue const &) = delete;

  private:
	bool m_traction{Global.bLoadTraction};
	decltype(Global.AirTemperature) m_temperature{Global.AirTemperature};
};

// the entries of the catenary, as a scenery has them
void load_entries(std::string const &entries) {
	cParser parser{entries, cParser::buffer_TEXT, "", true};
	while (parser.getToken<std::string>() == "node") {
		auto const rangeMax{parser.getToken<double>()};
		auto const rangeMin{parser.getToken<double>()};
		auto const name{parser.getToken<std::string>(false)};
		auto const type{parser.getToken<std::string>()};
		catenary_scene_node(parser, type, rangeMax, rangeMin, name, "net.txt", nullptr);
	}
	catenary_scene_resolve();
}

// a chain on four poles, 60 m apart, its middle anchor on the second one; Guy: the guys of the last pole
void load(std::string const &guy) {
	load_entries(
		"node 1000 0 t0 suspension scheme 1115 1 at 0 5.5 0 rope 0 7.2 0 pole 1665 3.1 0 0 endsuspension\n"
		"node 1000 0 t1 suspension scheme 1115 1 at 0 5.5 60 rope 0 7.2 60 pole 1665 3.1 0 60 endsuspension\n"
		"node 1000 0 t2 suspension scheme 1115 1 at 0 5.5 120 rope 0 7.2 120 pole 1665 3.1 0 120 endsuspension\n"
		"node 1000 0 t3 suspension scheme 1115 1 at 0 5.5 180 rope 0 7.2 180 pole 1665 3.1 0 180 " + guy + "endsuspension\n"
		"node 1000 0 c chain power zas1 voltage 3000 current 2500 resistivity 0.01 material cu thickness 3 state 0 type YC120-2C middle t1 suspensions t0 t1 t2 t3 endchain\n");
}

// the lines of the world as it stands, in order
std::vector<std::string> world() {
	std::istringstream text{test::catenary_world::dump(true)};
	std::vector<std::string> lines;
	for (std::string line; std::getline(text, line);) {
		lines.push_back(line);
	}
	std::ranges::sort(lines);
	return lines;
}

} // namespace

TEST_CASE("catenary scene: the guys of a pole stay where they are when the temperature turns its cantilever") {
	catalogue const read;
	std::vector<std::string> bare;
	{
		test::catenary_world::session const session{test::catenary_world::fittings::none};
		load("");
		bare = world();
	}
	test::catenary_world::session const session{test::catenary_world::fittings::none};
	load("guy 90 8 0 22 0 1 ");
	auto const before{world()};
	// what the guy alone puts into the world
	std::vector<std::string> guy;
	std::ranges::set_difference(before, bare, std::back_inserter(guy));
	REQUIRE_FALSE(guy.empty());

	Global.AirTemperature = 40.0;
	catenary_scene_temperature();

	auto const after{world()};
	CHECK(after != before);
	std::vector<std::string> lost;
	std::ranges::set_difference(guy, after, std::back_inserter(lost));
	CHECK(lost.empty());
}

TEST_CASE("catenary scene: an anchor whose pole isn't there is tried once for a new temperature, not in every frame") {
	catalogue const read;
	test::catenary_world::session const session{test::catenary_world::fittings::none};
	load_entries("node 1000 0 k anchor device 0461 pole 1665 3.1 0 -24 on gone toward 0 5.5 0 endanchor\n");
	REQUIRE(catenary_anchor_size() == 1);
	REQUIRE(catenary_anchor_pole_state(0) == catenary_anchor_pole::missing);

	Global.AirTemperature = 25.0;
	catenary_scene_temperature_later();
	CHECK(catenary_scene_frame({0.0, 0.0, 0.0}) == 1);
	catenary_scene_temperature_later();
	CHECK(catenary_scene_frame({0.0, 0.0, 0.0}) == 0);
}
