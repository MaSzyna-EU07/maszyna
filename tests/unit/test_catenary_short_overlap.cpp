// a shortened tension overlap on a curve (Jan 2026-12-26, lk61): the wires of the two chains run beside each other for a few metres
// between the crossing poles and pass askew, so the distances alone don't tell it from a switch
#include "stdafx.h"

#include "catenary_scene_world.h"
#include "doctest.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "world/catenary_network.h"
#include "world/catenary_scene.h"
#include "world/Traction.h"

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

// the first chain with an anchor at its start and at least two spans between its poles
std::size_t anchoredChain() {
	for (std::size_t index = 0; index < catenary_chain_size(); ++index)
		if (catenary_chain_anchor_span(index, true).has_value() && catenary_chain_get(index)->suspensions.size() > 2)
			return index;
	return catenary_chain_size();
}

catenary::anchor const *anchorNamed(std::string const &name) {
	for (std::size_t index = 0; index < catenary_anchor_size(); ++index)
		if (auto const *const data{catenary_anchor_get(index)}; data != nullptr && data->name == name)
			return data;
	return nullptr;
}

void addSuspension(std::string const &file, std::string const &name, glm::dvec3 const &place) {
	catenary::suspension data;
	data.name = name;
	data.has_at = true;
	data.at[0] = place.x;
	data.at[1] = place.y;
	data.at[2] = place.z;
	catenary_scene_add(file, data);
}

// the other chain: its first pole Shared metres past the first one of the anchored chain, from there it goes back over it (or on, the
// same way), its wire 0.3 m from the other one there and 3 m at its next pole; its index
std::size_t addPassing(std::size_t const anchored, double const shared, bool const back, bool const withAnchor) {
	auto const file{catenary_chain_file(anchored)};
	auto const anchor{*catenary_chain_anchor_span(anchored, true)};
	auto const *const span{catenary_chain_member_span(anchored, 0)};
	REQUIRE(span != nullptr);
	auto const first{span->SceneryPoint(0)};
	auto const second{span->SceneryPoint(1)};
	auto const way{glm::normalize(glm::dvec3{second.x - first.x, 0.0, second.z - first.z})};
	glm::dvec3 const aside{-way.z, 0.0, way.x};
	auto const onward{back ? -way : way};
	auto const start{first + way * shared + aside * 0.3};
	addSuspension(file, "passing_a", start);
	addSuspension(file, "passing_b", start + onward * 26.0 + aside * 2.7);
	addSuspension(file, "passing_c", start + onward * 60.0 + aside * 6.0);
	catenary::chain passing;
	passing.name = "passing";
	passing.power = catenary_chain_get(anchored)->power;
	passing.suspensions = {"passing_a", "passing_b", "passing_c"};
	if (withAnchor) {
		auto const *const own{anchorNamed(catenary_chain_get(anchored)->anchor_start)};
		REQUIRE(own != nullptr);
		auto data{*own};
		data.name = "passing_anchor";
		data.on.clear();
		data.gantry.clear();
		auto const pole{start - onward * 22.0 + aside * 3.0};
		data.pole[0] = pole.x;
		data.pole[2] = pole.z;
		data.pole[1] = pole.y - 5.6;
		data.toward = {start.x, start.y, start.z};
		if (data.pole_type.empty())
			data.pole_type = "1611-11";
		catenary_anchor_add(file, data);
		passing.anchor_start = data.name;
	}
	return catenary_chain_add(file, passing);
}

bool overlaps(std::size_t const chain, std::size_t const other) {
	return std::ranges::any_of(catenary_chain_overlaps(chain), [other](catenary_overlap const &overlap) { return overlap.other == other; });
}

} // namespace

TEST_CASE("catenary scene: a shortened tension overlap on a curve") {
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
		SUBCASE("is found from both chains, with the span between the crossing poles") {
			auto const passing{addPassing(anchored, 4.3, true, true)};
			REQUIRE(catenary_chain_anchor_span(passing, true).has_value());
			CHECK(overlaps(anchored, passing));
			REQUIRE(overlaps(passing, anchored));
			auto const found{catenary_chain_overlaps(passing)};
			auto const overlap{std::ranges::find(found, anchored, &catenary_overlap::other)};
			CHECK(overlap->spans == std::vector<std::size_t>{1});
			CHECK(overlap->other_spans == std::vector<std::size_t>{1});
			CHECK(overlap->end == 0);
			CHECK(overlap->other_end == 0);
			CHECK(overlap->connected);
		}
		SUBCASE("isn't one without an anchor there: a switch") {
			auto const passing{addPassing(anchored, 4.3, true, false)};
			CHECK_FALSE(overlaps(anchored, passing));
			CHECK_FALSE(overlaps(passing, anchored));
		}
		SUBCASE("isn't one with both chains going the same way") {
			auto const passing{addPassing(anchored, 4.3, false, true)};
			CHECK_FALSE(overlaps(passing, anchored));
		}
		SUBCASE("isn't one with the wires out of reach of each other") {
			auto const passing{addPassing(anchored, -4.0, true, true)};
			CHECK_FALSE(overlaps(passing, anchored));
		}
	}
	Global.bLoadTraction = traction;
}
