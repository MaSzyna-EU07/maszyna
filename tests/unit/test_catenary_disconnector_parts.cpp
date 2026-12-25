// the scene of the catenary (world/catenary_scene.cpp) knows the disconnector a clicked model belongs to by the address of the model: with
// the scene cleared for the next scenery none of the models of the one before may be taken for a part of a disconnector, as a new model
// can get the address of any of them. The catalogue and the net are those of test_catenary_scene_characterisation.cpp
#include "stdafx.h"

#include "catenary_scene_world.h"
#include "doctest.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "world/catenary_network.h"
#include "world/catenary_scene.h"

#include <algorithm>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

namespace {

std::string const dataFolder{std::string{EU07_UNIT_TESTS_DATA} + "/catenary_scene/"};

// the net of the file put into the scene
void load(std::string const &file) {
	std::ifstream input{dataFolder + "scenes/" + file, std::ios::binary};
	std::string const entries{std::istreambuf_iterator<char>{input}, std::istreambuf_iterator<char>{}};
	REQUIRE_FALSE(entries.empty());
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

bool clickable(TAnimModel const *const model) {
	std::string name;
	std::string card;
	int state{0};
	int next{0};
	return catenary_disconnector_info(model, name, card, state, next);
}

} // namespace

TEST_CASE("catenary scene: no model of the scenery before is a part of a disconnector of the next one") {
	auto const catalogue{dataFolder + "catalogue/"};
	catenary_scene_data(catalogue);
	catenary::types().directory(catalogue);
	catenary::types().on_error = [](std::string const &message) { ErrorLog(message); };
	auto const traction{Global.bLoadTraction};
	Global.bLoadTraction = true;
	{
		test::catenary_world::session const session{test::catenary_world::fittings::none};
		load("gantries.txt");
		auto before{test::catenary_world::models()};
		std::erase_if(before, [](TAnimModel const *const model) { return false == clickable(model); });
		CHECK(before.size() >= 4);

		catenary_scene_clear();
		CHECK(std::ranges::none_of(before, clickable));

		load("gantries.txt");
		// as many as the first time, none of them from then
		CHECK(std::ranges::count_if(test::catenary_world::models(), clickable) == std::ssize(before));
		CHECK(std::ranges::none_of(before, clickable));
	}
	Global.bLoadTraction = traction;
}
