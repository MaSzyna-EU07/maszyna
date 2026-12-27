#include "stdafx.h"
#include "doctest.h"

#include "catenary_scene_world.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "world/catenary_cantilever.h"
#include "world/catenary_network.h"
#include "world/catenary_scene.h"

#include <cstddef>
#include <format>
#include <functional>
#include <set>
#include <sstream>
#include <string>
#include <vector>

// what is tied to the messenger of the spans goes with it when the system height of a cantilever changes: after the change everything
// stands as after recomputing the chains by hand

namespace {

// a chain of poles every 60 m, its wires at X
std::string chainOf(std::string const &name, std::string const &card, double const x, std::string const &rest) {
	std::string text;
	std::string members;
	for (int pole = 0; pole < 5; ++pole) {
		text += std::format("node 1000 0 {0}{1} suspension scheme {2} at {3} 5.5 {4} rope {3} 7.2 {4} pole 1665 {5} 0 {4} endsuspension\n", name, pole, card, x, pole * 60, x + 3.1);
		members += std::format(" {}{}", name, pole);
	}
	return std::format("{}node -1 0 {} chain power zas1 voltage 3000 current 2500 resistivity 0.01 material cu thickness 3 state 0 type YC120-2C {} suspensions{} endchain\n", text, name, rest, members);
}

void load(std::string const &entries) {
	cParser parser{entries, cParser::buffer_TEXT, "", true};
	while (parser.getToken<std::string>() == "node") {
		auto const rangeMax{parser.getToken<double>()};
		auto const rangeMin{parser.getToken<double>()};
		auto const name{parser.getToken<std::string>(false)};
		auto const type{parser.getToken<std::string>()};
		catenary_scene_node(parser, type, rangeMax, rangeMin, name, "net.txt", nullptr);
	}
	catenary_scene_resolve();
	catenary_scene_refresh();
}

// everything that stands, whatever the order it was put up in
std::multiset<std::string, std::less<>> standing() {
	std::multiset<std::string, std::less<>> lines;
	std::istringstream dump{test::catenary_world::dump(true)};
	for (std::string line; std::getline(dump, line);) {
		lines.insert(line);
	}
	return lines;
}

// the messenger of the third pole of the first chain 0.5 m lower, then all the chains recomputed: true when that moved nothing
bool followed(std::string const &entries) {
	auto const catalogue{std::string{EU07_UNIT_TESTS_DATA} + "/catenary_scene/catalogue/"};
	catenary_scene_data(catalogue);
	catenary::types().directory(catalogue);
	catenary::types().on_error = [](std::string const &message) { ErrorLog(message); };
	auto const traction{Global.bLoadTraction};
	Global.bLoadTraction = true;
	test::catenary_world::session const session{test::catenary_world::fittings::none};
	load(entries);
	auto data{*catenary_scene_get(2)};
	data.rope[1] -= 0.5;
	catenary_scene_update(2, data);
	auto const changed{standing()};
	for (std::size_t chain = 0; chain < catenary_chain_size(); ++chain) {
		catenary_chain_refresh(chain);
	}
	Global.bLoadTraction = traction;
	return changed == standing();
}

} // namespace

TEST_CASE("catenary scene: the cords of a cantilever to the messenger go with a change of the system height") {
	CHECK(followed(chainOf("a", "1206 3", 0.0, "")));
}

TEST_CASE("catenary scene: the connection of another chain to the changed one goes with its messenger") {
	CHECK(followed(chainOf("a", "1115 1", 0.0, "") + chainOf("b", "1115 1", -4.0, "connection b1 0642 a at 50")));
}

TEST_CASE("catenary cantilever: the rope to the arms goes to their eye, not along the track") {
	catenary::cantilever_catalog catalogue;
	std::vector<std::string> errors;
	std::vector<std::string> tokens;
	std::istringstream text{"part I kind insulator length 0.32 endpart part C kind cord length 1.0 girth 1.9 solid 0.00375 endpart "
	                        "part A kind arms point holder 0.88 0.03 endpart "
	                        "assembly mounted shift arms_side wire 1 0 setarms ?arms arms_side line rope_line steady_mount toward arms_holder place rope_insulator steady_mount rope_line -y "
	                        "point rope_eye rope_line@rope_insulator.length armropes rope rope_eye roll rope_insulator - roll rope - endassembly "
	                        "registration R tube 0 clamp 0 endregistration "
	                        "scheme 1250 4 reach 1.45 1.75 height 1.3 registration R mount stay 1.27 mount strut 0.27 mount steady 0.07 assembly mounted "
	                        "role rope C role arms A role rope_insulator I endscheme "};
	for (std::string word; text >> word;) {
		tokens.push_back(word);
	}
	catalogue.parse(tokens, "cards", errors);
	CHECK(errors.empty());
	auto const *scheme{catalogue.scheme(1250, 4)};
	REQUIRE(scheme != nullptr);
	catenary::cantilever_result result;
	REQUIRE(catenary::solve_cantilever(catalogue, *scheme, catenary::cantilever_nominal_input(*scheme, 1.6), result));
	auto const *rope{result.find("rope")};
	REQUIRE(rope != nullptr);
	// its length goes by its Z
	CHECK(rope->rotation[2] == doctest::Approx(0.0));
	CHECK(rope->rotation[5] == doctest::Approx(-1.0).epsilon(0.01));
}
