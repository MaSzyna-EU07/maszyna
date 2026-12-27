// a chain moved to another catenary file (world/catenary_scene.cpp, catenary_scene_move): what looks for it, for its poles or for its
// feeder by a name in its own file goes with it, under the new names. The catalogue is the one of test_catenary_scene_characterisation.cpp
#include "stdafx.h"

#include "catenary_scene_world.h"
#include "doctest.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "world/catenary_network.h"
#include "world/catenary_scene.h"

#include <cstddef>
#include <filesystem>
#include <fstream>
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

// two chains with no pole in common, 4 m apart: an electrical connection joins them, a disconnector stands on each, one of them with
// an outlet of the substation
constexpr std::string_view line{
	"node 1000 0 t0 suspension scheme 1115 1 at 0 5.5 0 rope 0 7.2 0 pole 1665 3.1 0 0 endsuspension\n"
	"node 1000 0 t1 suspension scheme 1115 1 at 0 5.5 50 rope 0 7.2 50 pole 1665 3.1 0 50 endsuspension\n"
	"node 1000 0 t2 suspension scheme 1115 1 at 0 5.5 100 rope 0 7.2 100 pole 1665 3.1 0 100 endsuspension\n"
	"node 1000 0 u0 suspension scheme 1115 1 at -4 5.5 0 rope -4 7.2 0 pole 1665 -7.1 0 0 endsuspension\n"
	"node 1000 0 u1 suspension scheme 1115 1 at -4 5.5 50 rope -4 7.2 50 pole 1665 -7.1 0 50 endsuspension\n"
	"node 1000 0 u2 suspension scheme 1115 1 at -4 5.5 100 rope -4 7.2 100 pole 1665 -7.1 0 100 endsuspension\n"
	"node 1000 0 c chain power zas1 voltage 3000 current 2500 resistivity 0.01 material cu thickness 3 state 0 type YC120-2C connection t1 0642 d at 8 suspensions t0 t1 t2 endchain\n"
	"node 1000 0 d chain power zas1 voltage 3000 current 2500 resistivity 0.01 material cu thickness 3 state 0 type YC120-2C suspensions u0 u1 u2 endchain\n"
	"node 1000 0 sw disconnector number 1 state closed from c t1 to cable - enddisconnector\n"
	"node 1000 0 sx disconnector number 2 state open from d u1 to c t2 enddisconnector\n"
	"node 1000 0 zas1 substation at 30 0 0 voltage 3300 internal 0.2 outlet o1 disconnector sw trip 2500 endsubstation\n"};

// the other file has a chain, a pole and a disconnector of those names already
constexpr std::string_view taken{
	"node 1000 0 t1 suspension scheme 1115 1 at 200 5.5 0 rope 200 7.2 0 pole 1665 203.1 0 0 endsuspension\n"
	"node 1000 0 w1 suspension scheme 1115 1 at 200 5.5 50 rope 200 7.2 50 pole 1665 203.1 0 50 endsuspension\n"
	"node 1000 0 C chain power zas2 voltage 3000 current 2500 resistivity 0.01 material cu thickness 3 state 0 type YC120-2C suspensions t1 w1 endchain\n"
	"node 1000 0 sw disconnector number 1 state closed from C t1 to cable - enddisconnector\n"};

} // namespace

TEST_CASE("catenary scene: a chain goes to another file with its disconnectors and connections") {
	catalogue const read;
	test::catenary_world::session const session{test::catenary_world::fittings::none};
	load(line, "net.txt");
	catenary_scene_resolve();
	REQUIRE(catenary_chain_size() == 2);
	REQUIRE(catenary_disconnector_size() == 2);
	REQUIRE(catenary_connection_links().size() == 1);

	SUBCASE("to an empty file") {
		auto const moved{catenary_scene_move(0, "other.txt", true)};
		CHECK(moved.suspensions == 6);
		CHECK(moved.chains == 2);
		CHECK(moved.disconnectors == 2);
		CHECK(moved.renamed == 0);
		CHECK(catenary_chain_file(0) == "other.txt");
		CHECK(catenary_chain_file(1) == "other.txt");
		CHECK(catenary_disconnector_file(0) == "other.txt");
		CHECK(catenary_disconnector_file(1) == "other.txt");
	}
	SUBCASE("to a file with the same names") {
		load(taken, "other.txt");
		catenary_scene_resolve();
		REQUIRE(catenary_chain_size() == 3);

		auto const moved{catenary_scene_move(0, "other.txt", true)};
		CHECK(moved.renamed == 3);
		auto const *chain{catenary_chain_get(0)};
		REQUIRE(chain != nullptr);
		CHECK(chain->name == "c_2");
		REQUIRE(chain->connections.size() == 1);
		CHECK(chain->connections.front().after == "t1_2");
		CHECK(chain->connections.front().other == "d");
		auto const *cable{catenary_disconnector_get(0)};
		REQUIRE(cable != nullptr);
		CHECK(cable->name == "sw_2");
		CHECK(cable->from_chain == "c_2");
		CHECK(cable->from_point == "t1_2");
		CHECK(cable->to_chain == "cable");
		auto const *between{catenary_disconnector_get(1)};
		REQUIRE(between != nullptr);
		CHECK(between->from_chain == "d");
		CHECK(between->to_chain == "c_2");
		CHECK(between->to_point == "t2");
		auto const *station{catenary_substation_get(0)};
		REQUIRE(station != nullptr);
		REQUIRE(station->outlets.size() == 1);
		CHECK(station->outlets.front().disconnector == "sw_2");
	}
	// the electrical network finds all of them as before the move
	CHECK(catenary_connection_links().size() == 1);
	TTraction *from{nullptr};
	TTraction *to{nullptr};
	int fromEnd{0};
	int toEnd{0};
	CHECK(catenary_disconnector_feed(0, from, fromEnd));
	CHECK(catenary_disconnector_ends(1, from, fromEnd, to, toEnd));
}

TEST_CASE("catenary scene: a new name of a moved pole isn't the one of another pole moved with it") {
	catalogue const read;
	test::catenary_world::session const session{test::catenary_world::fittings::none};
	load("node 1000 0 t1 suspension scheme 1115 1 at 0 5.5 0 rope 0 7.2 0 pole 1665 3.1 0 0 endsuspension\n"
	     "node 1000 0 t1_2 suspension scheme 1115 1 at 0 5.5 50 rope 0 7.2 50 pole 1665 3.1 0 50 endsuspension\n"
	     "node 1000 0 e chain power zas1 voltage 3000 current 2500 resistivity 0.01 material cu thickness 3 state 0 type YC120-2C suspensions t1 t1_2 endchain\n",
	     "net.txt");
	load(taken, "other.txt");
	catenary_scene_resolve();

	CHECK(catenary_scene_move(0, "other.txt", true).renamed == 1);

	REQUIRE(catenary_chain_get(0) != nullptr);
	CHECK(catenary_chain_get(0)->suspensions == std::vector<std::string>{"t1_3", "t1_2"});
}

TEST_CASE("catenary scene: the outlet of a substation follows its disconnector through another file") {
	catalogue const read;
	test::catenary_world::session const session{test::catenary_world::fittings::none};
	load(line, "net.txt");
	load(taken, "third.txt");
	catenary_scene_resolve();
	auto const outlet = [] { return catenary_substation_get(0)->outlets.front().disconnector; };
	REQUIRE(catenary_substation_get(0) != nullptr);

	// nothing of those names there: the substation stays in net.txt, its disconnector goes
	CHECK(catenary_scene_move(0, "other.txt", true).renamed == 0);
	CHECK(outlet() == "sw");

	SUBCASE("moved again, to a file with a disconnector of that name") {
		CHECK(catenary_scene_move(0, "third.txt", true).renamed == 3);
		CHECK(catenary_disconnector_get(0)->name == "sw_2");
		CHECK(outlet() == "sw_2");
		CHECK(catenary_scene_file_changed("net.txt"));
	}
	SUBCASE("given another name") {
		CHECK(catenary_disconnector_rename(0, "swa"));
		CHECK(outlet() == "swa");
	}
	SUBCASE("the disconnector of another substation given another name") {
		// the one of third.txt, on a chain supplied from zas2
		CHECK(catenary_disconnector_rename(2, "swb"));
		CHECK(outlet() == "sw");
	}
}

namespace {

// a chain of two poles in another file, with its feeder disconnector "sw"
constexpr std::string_view feeder{
	"node 1000 0 v0 suspension scheme 1115 1 at 100 5.5 0 rope 100 7.2 0 pole 1665 103.1 0 0 endsuspension\n"
	"node 1000 0 v1 suspension scheme 1115 1 at 100 5.5 50 rope 100 7.2 50 pole 1665 103.1 0 50 endsuspension\n"
	"node 1000 0 e chain power zas2 voltage 3000 current 2500 resistivity 0.01 material cu thickness 3 state 0 type YC120-2C suspensions v0 v1 endchain\n"
	"node 1000 0 sw disconnector number 3 state closed from e v0 to cable - enddisconnector\n"};

} // namespace

TEST_CASE("catenary scene: an outlet means the disconnector on a chain of its substation, not another one which came to its file") {
	catalogue const read;
	test::catenary_world::session const session{test::catenary_world::fittings::none};
	load(line, "net.txt");
	load(feeder, "third.txt");
	catenary_scene_resolve();
	REQUIRE(catenary_disconnector_size() == 3);
	auto const outlet = [] { return catenary_substation_get(0)->outlets.front().disconnector; };
	// "sw" of zas1 leaves the file of zas1, then the one of zas2 comes there under the name left free
	CHECK(catenary_scene_move(0, "other.txt", true).renamed == 0);
	CHECK(catenary_scene_move(6, "net.txt", true).renamed == 0);
	CHECK(catenary_disconnector_file(2) == "net.txt");

	SUBCASE("the other one given a new name") {
		CHECK(catenary_disconnector_rename(2, "swb"));
		CHECK(outlet() == "sw");
	}
	SUBCASE("its own given a new name") {
		CHECK(catenary_disconnector_rename(0, "swa"));
		CHECK(outlet() == "swa");
	}
}

TEST_CASE("catenary scene: an outlet doesn't mean a disconnector between two chains") {
	catalogue const read;
	test::catenary_world::session const session{test::catenary_world::fittings::none};
	load(line, "net.txt");
	catenary_scene_resolve();
	CHECK(catenary_scene_move(0, "other.txt", true).disconnectors == 2);
	load("node 1000 0 w0 suspension scheme 1115 1 at 200 5.5 0 rope 200 7.2 0 pole 1665 203.1 0 0 endsuspension\n"
	     "node 1000 0 w1 suspension scheme 1115 1 at 200 5.5 50 rope 200 7.2 50 pole 1665 203.1 0 50 endsuspension\n"
	     "node 1000 0 g chain power ZAS1 voltage 3000 current 2500 resistivity 0.01 material cu thickness 3 state 0 type YC120-2C suspensions w0 w1 endchain\n"
	     "node 1000 0 sw disconnector number 4 state open from g w0 to g w1 enddisconnector\n",
	     "net.txt");
	catenary_scene_resolve();
	REQUIRE(catenary_disconnector_size() == 3);

	CHECK(catenary_disconnector_rename(2, "swb"));
	CHECK(catenary_substation_get(0)->outlets.front().disconnector == "sw");
	CHECK(catenary_disconnector_rename(0, "swa"));
	CHECK(catenary_substation_get(0)->outlets.front().disconnector == "swa");
}

TEST_CASE("catenary scene: the two disconnectors of a cable go to another file together") {
	catalogue const read;
	test::catenary_world::session const session{test::catenary_world::fittings::none};
	load("node 1000 0 t0 suspension scheme 1115 1 at 0 5.5 0 rope 0 7.2 0 pole 1665 3.1 0 0 endsuspension\n"
	     "node 1000 0 t1 suspension scheme 1115 1 at 0 5.5 50 rope 0 7.2 50 pole 1665 3.1 0 50 endsuspension\n"
	     "node 1000 0 u0 suspension scheme 1115 1 at -4 5.5 0 rope -4 7.2 0 pole 1665 -7.1 0 0 endsuspension\n"
	     "node 1000 0 u1 suspension scheme 1115 1 at -4 5.5 50 rope -4 7.2 50 pole 1665 -7.1 0 50 endsuspension\n"
	     "node 1000 0 c chain power zas1 voltage 3000 current 2500 resistivity 0.01 material cu thickness 3 state 0 type YC120-2C suspensions t0 t1 endchain\n"
	     "node 1000 0 d chain power zas1 voltage 3000 current 2500 resistivity 0.01 material cu thickness 3 state 0 type YC120-2C suspensions u0 u1 endchain\n"
	     "node 1000 0 sw disconnector number 1 state closed from c t0 to cable - enddisconnector\n"
	     "node 1000 0 sy disconnector number 2 state closed from d u0 to cable sw enddisconnector\n",
	     "net.txt");
	load(feeder, "third.txt");
	catenary_scene_resolve();
	REQUIRE(catenary_disconnector_cable_end(0) == 1);

	auto const moved{catenary_scene_move(0, "third.txt", true)};
	CHECK(moved.chains == 2);
	CHECK(moved.disconnectors == 2);
	CHECK(catenary_disconnector_file(1) == "third.txt");
	CHECK(catenary_disconnector_get(0)->name == "sw_2");
	CHECK(catenary_disconnector_get(1)->to_point == "sw_2");
	CHECK(catenary_disconnector_cable_end(0) == 1);
	CHECK(catenary_disconnector_cable_end(1) == 0);
}

TEST_CASE("catenary scene: a substation is the first entry of a new file") {
	catalogue const read;
	test::catenary_world::session const session{test::catenary_world::fittings::none};
	catenary::substation station;
	station.name = "zas1";
	catenary_substation_add("power.txt", station);
	CHECK(catenary_scene_new_files() == std::vector<std::string>{"power.txt"});
	CHECK(catenary_scene_file_changed("power.txt"));
}

TEST_CASE("catenary scene: a file the scenery has, written another way, is the same file") {
	catalogue const read;
	test::catenary_world::session const session{test::catenary_world::fittings::none};
	load(line, "net.txt");
	load(taken, "sub/other.txt");
	catenary_scene_resolve();

	CHECK(catenary_scene_file_name("NET.txt") == "net.txt");
	CHECK(catenary_scene_file_name("./net.txt") == "net.txt");
	CHECK(catenary_scene_file_name("Sub\\Other.txt") == "sub/other.txt");
	CHECK(catenary_scene_file_name("New.txt") == "New.txt");
	CHECK(catenary_scene_move(0, "NET.txt", true).total() == 0);
	CHECK(catenary_scene_move(0, "Sub\\Other.txt", true).chains == 2);
	CHECK(catenary_chain_file(0) == "sub/other.txt");
	CHECK(catenary_scene_files().size() == 2);
}

TEST_CASE("catenary scene: a chain doesn't go to a file which the scenery doesn't include") {
	catalogue const read;
	test::catenary_world::session const session{test::catenary_world::fittings::none};
	load(line, "net.txt");
	catenary_scene_resolve();
	auto const folder{std::filesystem::temp_directory_path() / "eu07_catenary_scene_move"};
	std::filesystem::create_directories(folder);
	std::ofstream{folder / "foreign.txt"} << "// of another scenery\n";
	std::ofstream{folder / "empty.txt"} << "// all of it moved out\n";
	auto const scenery{Global.asCurrentSceneryPath};
	Global.asCurrentSceneryPath = folder.generic_string() + "/";

	// included by the scenery, though it has no entries
	catenary_scene_load("empty.txt");
	CHECK_FALSE(catenary_scene_file_foreign("empty.txt"));
	CHECK_FALSE(catenary_scene_file_foreign("new.txt"));
	CHECK(catenary_scene_file_foreign("foreign.txt"));
	auto const refused{catenary_scene_move(0, "foreign.txt", true)};
	auto const moved{catenary_scene_move(0, "new.txt", true)};

	Global.asCurrentSceneryPath = scenery;
	std::filesystem::remove_all(folder);
	CHECK(refused.on_disk);
	CHECK(refused.total() == 0);
	CHECK_FALSE(moved.on_disk);
	CHECK(moved.chains == 2);
}
