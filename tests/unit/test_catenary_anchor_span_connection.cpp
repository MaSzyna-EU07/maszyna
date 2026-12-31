// a connection of two chains (0648) on the span from the last pole of a chain to its anchor (Jan 2026-12-26: at a switch the wires are
// joined there as often as between two poles): where the wire of that span is, and that the current goes over the connection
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

namespace {

std::string const dataFolder{std::string{EU07_UNIT_TESTS_DATA} + "/catenary_scene/"};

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

// a suspension of the wires alone at the place
void addSuspension(std::string const &file, std::string const &name, glm::dvec3 const &place) {
	catenary::suspension data;
	data.name = name;
	data.has_at = true;
	data.at[0] = place.x;
	data.at[1] = place.y;
	data.at[2] = place.z;
	catenary_scene_add(file, data);
}

// the first chain with both of its anchors put together
std::size_t anchoredChain() {
	for (std::size_t index = 0; index < catenary_chain_size(); ++index)
		if (catenary_chain_anchor_span(index, true).has_value() && catenary_chain_anchor_span(index, false).has_value())
			return index;
	return catenary_chain_size();
}

bool linked(TTraction const *const first, TTraction const *const second) {
	return std::ranges::any_of(catenary_connection_links(), [first, second](catenary_span_link const &link) {
		return (link.a == first && link.b == second) || (link.a == second && link.b == first); });
}

// a chain of one span beside the span to the anchor, joined with it: by the connection on the list of the anchored chain, or (at the
// anchor of the start, which has no pole before it) on the list of the chain beside
void joinBeside(std::size_t const anchored, bool const start) {
	auto const ends{*catenary_chain_anchor_span(anchored, start)};
	auto const file{catenary_chain_file(anchored)};
	std::string const mark{start ? "start" : "end"};
	auto const way{glm::normalize(glm::dvec3{ends.second.x - ends.first.x, 0.0, ends.second.z - ends.first.z})};
	glm::dvec3 const aside{-way.z * 2.0, 0.0, way.x * 2.0};
	addSuspension(file, mark + "_a", ends.first + aside);
	addSuspension(file, mark + "_b", ends.second + aside);
	catenary::chain beside;
	beside.name = mark + "_beside";
	beside.power = catenary_chain_get(anchored)->power;
	beside.suspensions = {mark + "_a", mark + "_b"};
	auto const other{catenary_chain_add(file, beside)};
	auto const *const anchorspan{catenary_chain_member_span(anchored, start ? catenary_start_anchor_span : catenary_chain_members(anchored).size() - 1)};
	auto const *const otherspan{catenary_chain_member_span(other, 0)};
	REQUIRE(anchorspan != nullptr);
	REQUIRE(otherspan != nullptr);
	CHECK_FALSE(linked(anchorspan, otherspan));

	auto const keeper{start ? other : anchored};
	auto changed{*catenary_chain_get(keeper)};
	catenary::chain::connection connection;
	connection.after = start ? beside.suspensions.front() : changed.suspensions.back();
	connection.card = "0648";
	connection.other = start ? catenary_chain_get(anchored)->name : beside.name;
	connection.at = 5.0;
	changed.connections.push_back(connection);
	REQUIRE(catenary_chain_update(keeper, changed));
	CHECK(linked(catenary_chain_member_span(anchored, start ? catenary_start_anchor_span : catenary_chain_members(anchored).size() - 1), catenary_chain_member_span(other, 0)));
}

} // namespace

TEST_CASE("catenary scene: the span of a chain to its anchor is joined with another chain") {
	auto const catalogue{dataFolder + "catalogue/"};
	catenary_scene_data(catalogue);
	catenary::types().directory(catalogue);
	catenary::types().on_error = [](std::string const &message) { ErrorLog(message); };
	auto const traction{Global.bLoadTraction};
	Global.bLoadTraction = true;
	{
		test::catenary_world::session const session{test::catenary_world::fittings::none};
		load("mixed-3-bare-nodes.txt");
		auto const anchored{anchoredChain()};
		REQUIRE(anchored < catenary_chain_size());
		CHECK_FALSE(catenary_chain_anchor_span(catenary_chain_size(), false).has_value());
		SUBCASE("at its end") { joinBeside(anchored, false); }
		SUBCASE("at its start") { joinBeside(anchored, true); }
	}
	Global.bLoadTraction = traction;
}
