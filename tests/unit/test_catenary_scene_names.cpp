// the scene of the catenary (world/catenary_scene.cpp) looks its suspensions up by the names it has put aside: these have to go with the
// names of the entries. The catalogue is the one of test_catenary_scene_characterisation.cpp
#include "stdafx.h"

#include "catenary_scene_world.h"
#include "doctest.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "world/catenary_network.h"
#include "world/catenary_scene.h"

#include <cstddef>
#include <string>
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

void load(std::string_view const entries) {
	cParser parser{std::string{entries}, cParser::buffer_TEXT, "", true};
	while (parser.getToken<std::string>() == "node") {
		auto const rangeMax{parser.getToken<double>()};
		auto const rangeMin{parser.getToken<double>()};
		auto const name{parser.getToken<std::string>(false)};
		auto const type{parser.getToken<std::string>()};
		catenary_scene_node(parser, type, rangeMax, rangeMin, name, "net.txt", nullptr);
	}
	catenary_scene_resolve();
}

// a chain on three poles, 50 m apart
constexpr std::string_view line{
	"node 1000 0 t0 suspension scheme 1115 1 at 0 5.5 0 rope 0 7.2 0 pole 1665 3.1 0 0 endsuspension\n"
	"node 1000 0 t1 suspension scheme 1115 1 at 0 5.5 50 rope 0 7.2 50 pole 1665 3.1 0 50 endsuspension\n"
	"node 1000 0 t2 suspension scheme 1115 1 at 0 5.5 100 rope 0 7.2 100 pole 1665 3.1 0 100 endsuspension\n"
	"node 1000 0 c chain power zas1 voltage 3000 current 2500 resistivity 0.01 material cu thickness 3 state 0 type YC120-2C suspensions t0 t1 t2 endchain\n"};

} // namespace

TEST_CASE("catenary scene: the wires of a chain stay when its poles are named after it") {
	catalogue const read;
	test::catenary_world::session const session{test::catenary_world::fittings::none};
	load(line);
	REQUIRE(catenary_chain_rename(0, "moja"));
	auto const before{test::catenary_world::dump(true)};
	REQUIRE(before.find("span ") != std::string::npos);

	REQUIRE(catenary_chain_name_poles(0) == 3);

	REQUIRE(catenary_scene_get(1) != nullptr);
	CHECK(catenary_scene_get(1)->name == "moja_S2");
	CHECK(catenary_chain_members(0) == std::vector<std::size_t>{0, 1, 2});
	CHECK(test::catenary_world::dump(true) == before);
}
