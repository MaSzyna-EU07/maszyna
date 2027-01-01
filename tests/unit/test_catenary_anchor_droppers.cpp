#include "stdafx.h"
#include "doctest.h"

#include "world/catenary_network.h"
#include "world/catenary_solver.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <string>
#include <vector>

// the few droppers by the last suspension of a long span to an anchoring (cards 13-0078-30, 13-0078-35, 13-0060-36)

namespace {

catenary::network_definition const *typeOf(catenary::type_registry &types, std::string const &symbol) {
	types.directory(std::string{EU07_UNIT_TESTS_DATA} + "/catenary_scene/catalogue/");
	return types.find(symbol);
}

// the ends of the droppers on the contact wires, in a span whose wires hang by themselves between these points
std::vector<catenary::span_element> droppersOf(catenary::network_definition const &type, catenary::span_points const &points, bool const atStart, std::vector<catenary::span_element> &contact) {
	catenary::span_solution solution;
	std::string error;
	REQUIRE(catenary::solve_span_points(type, {}, points, false, false, solution, error));
	catenary::span_geometry before;
	catenary::build_geometry(type, solution, points, 0.04, before);
	solution.result.anchor_droppers = catenary::anchor_dropper_places(solution.length, atStart);
	catenary::span_geometry after;
	catenary::build_geometry(type, solution, points, 0.04, after);
	auto const isDropper = [](catenary::span_element const &element) { return element.kind == catenary::element_kind::hanger; };
	CHECK(std::ranges::none_of(before.elements, isDropper));
	std::vector<catenary::span_element> droppers;
	std::ranges::copy_if(after.elements, std::back_inserter(droppers), isDropper);
	std::ranges::copy_if(after.elements, std::back_inserter(contact), [](catenary::span_element const &element) { return element.kind == catenary::element_kind::contact; });
	// the wires themselves hang as they did
	CHECK(after.elements.size() == before.elements.size() + droppers.size());
	return droppers;
}

bool onWire(catenary::vec3 const &point, std::vector<catenary::span_element> const &wires) {
	return std::ranges::any_of(wires, [&point](catenary::span_element const &wire) {
		auto const t{(point.z - wire.from.z) / (wire.to.z - wire.from.z)};
		return t >= -1e-9 && t <= 1.0 + 1e-9 && std::abs(std::lerp(wire.from.x, wire.to.x, t) - point.x) < 1e-6 && std::abs(std::lerp(wire.from.y, wire.to.y, t) - point.y) < 1e-6;
	});
}

} // namespace

TEST_CASE("catenary droppers to an anchoring: three in a span of the card, one in a usual one, none in a short one") {
	// 59 m from the mast K1 to that of the anchoring, about 2 m of it the tensioning device
	CHECK(catenary::anchor_dropper_places(57.0, false) == std::vector{12.25, 24.5, 36.75});
	CHECK(catenary::anchor_dropper_places(57.0, true) == std::vector{44.75, 32.5, 20.25});
	CHECK(catenary::anchor_dropper_places(21.0, false) == std::vector{12.25});
	CHECK(catenary::anchor_dropper_places(21.0, true) == std::vector{8.75});
	CHECK(catenary::anchor_dropper_places(17.9, false).empty());
	CHECK(catenary::anchor_dropper_places(5.0, true).empty());
}

TEST_CASE("catenary droppers to an anchoring: a cord to each contact wire from one clamp, the wires hang as before") {
	catenary::type_registry types;
	auto const *type{typeOf(types, "YC120-2C")};
	REQUIRE(type != nullptr);
	catenary::span_points const points{{0.0, 5.8, 0.0}, {2.0, 6.3, 57.0}, {0.0, 7.5, 0.0}, {2.0, 7.0, 57.0}};
	std::vector<catenary::span_element> contact;
	auto const droppers{droppersOf(*type, points, false, contact)};
	REQUIRE(droppers.size() == 6);
	for (std::size_t index = 0; index < droppers.size(); index += 2) {
		CHECK(droppers[index].from.z == doctest::Approx(droppers[index + 1].from.z));
		CHECK(droppers[index].from.y == doctest::Approx(droppers[index + 1].from.y));
		CHECK(droppers[index].to.x != doctest::Approx(droppers[index + 1].to.x));
		CHECK(droppers[index].from.y > droppers[index].to.y);
	}
	CHECK(std::ranges::all_of(droppers, [&contact](catenary::span_element const &dropper) { return onWire(dropper.to, contact); }));
}

TEST_CASE("catenary droppers to an anchoring: with two messenger wires they hang on the lower one, on its way to its own clamp") {
	catenary::type_registry types;
	auto const *type{typeOf(types, "2C120-2C")};
	REQUIRE(type != nullptr);
	catenary::span_points points{{0.0, 5.8, 0.0}, {2.0, 6.3, 57.0}, {0.0, 7.5, 0.0}, {2.0, 7.4, 57.0}};
	points.messenger2_end_set = true;
	points.messenger2_end = {2.0, 6.9, 57.0};
	std::vector<catenary::span_element> contact;
	auto const droppers{droppersOf(*type, points, false, contact)};
	REQUIRE(droppers.size() == 6);
	CHECK(std::ranges::all_of(droppers, [&contact](catenary::span_element const &dropper) { return onWire(dropper.to, contact); }));
	catenary::span_solution solution;
	std::string error;
	REQUIRE(catenary::solve_span_points(*type, {}, points, false, false, solution, error));
	catenary::span_geometry geometry;
	catenary::build_geometry(*type, solution, points, 0.04, geometry);
	std::vector<catenary::span_element> ropes;
	std::ranges::copy_if(geometry.elements, std::back_inserter(ropes), [](catenary::span_element const &element) { return element.kind == catenary::element_kind::messenger; });
	for (auto const &dropper : droppers) {
		CHECK(std::ranges::any_of(ropes, [&dropper](catenary::span_element const &rope) {
			auto const t{(dropper.from.z - rope.from.z) / (rope.to.z - rope.from.z)};
			return t >= 0.0 && t <= 1.0 && std::abs(std::lerp(rope.from.y, rope.to.y, t) - dropper.from.y) < 2e-3;
		}));
	}
}
