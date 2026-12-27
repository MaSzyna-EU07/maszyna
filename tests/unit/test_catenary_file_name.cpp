// a file of the catenary typed in the editor another way than the scenery has it (world/catenary_scene.cpp, catenary_scene_file_name).
// The catalogue is the one of test_catenary_scene_characterisation.cpp
#include "stdafx.h"

#include "catenary_scene_world.h"
#include "doctest.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "world/catenary_network.h"
#include "world/catenary_scene.h"

#include <cstddef>
#include <format>
#include <string>
#include <string_view>
#include <vector>

namespace {

// the catalogue of the tests read and the catenary on, as it was before once the object goes
class catalogue {
  public:
	catalogue() {
		auto const folder{std::string{EU07_UNIT_TESTS_DATA} + "/catenary_scene/catalogue/"};
		catenary_scene_data(folder);
		catenary::types().directory(folder);
		catenary::types().on_error = [](std::string const &message) { ErrorLog(message); };
		Global.bLoadTraction = true;
	}
	~catalogue() { Global.bLoadTraction = m_traction; }
	catalogue(catalogue const &) = delete;
	catalogue &operator=(catalogue const &) = delete;

  private:
	bool m_traction{Global.bLoadTraction};
};

void load(std::string_view const entries, std::string const &file) {
	cParser parser{std::string{entries}, cParser::buffer_TEXT, "", true};
	while (parser.getToken<std::string>() == "node") {
		auto const rangeMax{parser.getToken<double>()};
		auto const rangeMin{parser.getToken<double>()};
		auto const name{parser.getToken<std::string>(false)};
		auto const type{parser.getToken<std::string>()};
		catenary_scene_node(parser, type, rangeMax, rangeMin, name, file, nullptr);
	}
}

std::string line(std::string_view const Pole, std::string_view const Chain, double const X) {
	return std::format("node 1000 0 {0}0 suspension scheme 1115 1 at {2} 5.5 0 rope {2} 7.2 0 pole 1665 {3} 0 0 endsuspension\n"
	                   "node 1000 0 {0}1 suspension scheme 1115 1 at {2} 5.5 50 rope {2} 7.2 50 pole 1665 {3} 0 50 endsuspension\n"
	                   "node 1000 0 {1} chain power zas1 voltage 3000 current 2500 resistivity 0.01 material cu thickness 3 state 0 type YC120-2C suspensions {0}0 {0}1 endchain\n",
	                   Pole, Chain, X, X + 3.1);
}

} // namespace

TEST_CASE("catenary scene: a file the scenery has, typed another way, is the same file") {
	catalogue const read;
	test::catenary_world::session const session{test::catenary_world::fittings::none};
	load(line("t", "c", 0.0), "net.txt");
	load(line("w", "d", 200.0), "sub/other.txt");
	catenary_scene_resolve();
	REQUIRE(catenary_chain_size() == 2);

	CHECK(catenary_scene_file_name("net.txt") == "net.txt");
	CHECK(catenary_scene_file_name("NET.txt") == "net.txt");
	CHECK(catenary_scene_file_name("./net.txt") == "net.txt");
	CHECK(catenary_scene_file_name("Sub\\Other.txt") == "sub/other.txt");
	CHECK(catenary_scene_file_name("New.txt") == "New.txt");
	CHECK(catenary_scene_file_name("").empty());

	SUBCASE("its own file") {
		CHECK(catenary_scene_move(0, "NET.txt", true).total() == 0);
		CHECK(catenary_chain_file(0) == "net.txt");
	}
	SUBCASE("another file") {
		CHECK(catenary_scene_move(0, "Sub\\Other.txt", true).chains == 1);
		CHECK(catenary_chain_file(0) == "sub/other.txt");
		CHECK(catenary_chain_file(1) == "sub/other.txt");
		CHECK(catenary_scene_file_entries("sub/other.txt") == 6);
	}
	CHECK(catenary_scene_files().size() == 2);
}
