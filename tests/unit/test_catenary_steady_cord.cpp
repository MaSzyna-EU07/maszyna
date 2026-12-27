#include "stdafx.h"
#include "doctest.h"

#include "catenary_scene_world.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "world/catenary_network.h"
#include "world/catenary_scene.h"

#include <algorithm>
#include <cctype>
#include <format>
#include <sstream>
#include <string>
#include <string_view>

// a steady arm by itself (0167) hangs with its cord on the messenger a cantilever of the messenger only holds on the same pole: the cord
// reaches it, whatever the system height the steady arm was given

namespace {

// the top of the highest cord of the scene
double topOfCords() {
	double top{0.0};
	std::istringstream dump{test::catenary_world::dump(true)};
	bool copper{false};
	for (std::string line; std::getline(dump, line);) {
		std::istringstream words{line};
		if (std::string first; line.starts_with("  ") && words >> first && std::isalpha(static_cast<unsigned char>(first.front()))) {
			copper = first == "copper";
			continue;
		}
		if (false == copper) {
			continue;
		}
		std::istringstream numbers{line};
		double x{0.0};
		double y{0.0};
		if (numbers >> x >> y) {
			top = std::max(top, y);
		}
	}
	return top;
}

struct cord_tops {
	double loaded{0.0};
	double raised{0.0}; // the holder 0.4 m higher
};

cord_tops topsOf(double const Own, std::string_view const Order) {
	auto const catalogue{std::string{EU07_UNIT_TESTS_DATA} + "/catenary_scene/catalogue/"};
	catenary_scene_data(catalogue);
	catenary::types().directory(catalogue);
	catenary::types().on_error = [](std::string const &message) { ErrorLog(message); };
	auto const traction{Global.bLoadTraction};
	Global.bLoadTraction = true;
	test::catenary_world::session const session{test::catenary_world::fittings::none};
	auto const entries{std::format("node 1000 0 s0 suspension scheme 1293 1 at 0 5.5 0 rope 0 7.2 0 pole 1665 2.5 0 0 endsuspension\n"
	                               "node 1000 0 s1 suspension scheme 1293 1 at 0 5.5 120 rope 0 7.2 120 pole 1665 2.5 0 120 endsuspension\n"
	                               "node 1000 0 arm suspension scheme 167 3 at 0 5.5 60 rope 0 {} 60 pole 1665 2.5 0 60 endsuspension\n"
	                               "node 1000 0 hold suspension scheme 1293 1 at 0 5.5 60 rope 0 7.2 60 pole 1665 2.5 0 60 endsuspension\n"
	                               "node -1 0 c chain power zas1 voltage 3000 current 2500 resistivity 0.01 material cu thickness 3 state 0 type YC120-2C suspensions {} endchain\n",
	    Own, Order)};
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
	cord_tops tops;
	tops.loaded = topOfCords();
	auto data{*catenary_scene_get(3)};
	data.rope[1] += 0.4;
	catenary_scene_update(3, data);
	tops.raised = topOfCords();
	Global.bLoadTraction = traction;
	return tops;
}

} // namespace

TEST_CASE("catenary scene: the cord of a steady arm by itself reaches the messenger held over it, whatever its own system height") {
	for (std::string_view const order : {"s0 hold arm s1", "s0 arm hold s1"}) {
		for (double const own : {6.2, 6.8, 7.2, 7.5}) {
			INFO(order, " ", own);
			auto const tops{topsOf(own, order)};
			CHECK(tops.loaded == doctest::Approx(7.2).epsilon(0.003));
			CHECK(tops.raised == doctest::Approx(7.6).epsilon(0.003));
		}
	}
}
