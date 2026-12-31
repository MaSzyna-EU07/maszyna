#include "stdafx.h"
#include "doctest.h"

#include "catenary_scene_world.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "world/catenary_network.h"
#include "world/catenary_scene.h"

#include <cstddef>
#include <sstream>
#include <string>
#include <vector>

// the wires of a chain each on its own way: a clamp inside a span which holds the contact wires alone, a suspension which lets go of a wire,
// and a catenary with two messenger and two contact wires which goes on to an anchoring in pairs

namespace {

std::string sceneOf(std::string const &entries) {
	auto const catalogue{std::string{EU07_UNIT_TESTS_DATA} + "/catenary_scene/catalogue/"};
	catenary_scene_data(catalogue);
	catenary::types().directory(catalogue);
	catenary::types().report_to([](std::string const &message) { ErrorLog(message); });
	auto const traction{Global.bLoadTraction};
	Global.bLoadTraction = true;
	test::catenary_world::session const session{test::catenary_world::fittings::none};
	cParser parser{entries, cParser::buffer_TEXT, "", true};
	while (parser.getToken<std::string>() == "node") {
		auto const rangeMax{parser.getToken<double>()};
		auto const rangeMin{parser.getToken<double>()};
		auto const name{parser.getToken<std::string>(false)};
		auto const type{parser.getToken<std::string>()};
		catenary_scene_node(parser, type, rangeMax, rangeMin, name, "net.txt", nullptr);
	}
	catenary_scene_resolve();
	auto scene{test::catenary_world::dump(false)};
	Global.bLoadTraction = traction;
	return scene;
}

// a span of the scene: what is told of it past its points, and its four points
struct span_text {
	std::string rest;
	std::vector<std::vector<double>> points;
};

std::vector<span_text> spansOf(std::string const &scene) {
	std::vector<span_text> spans;
	std::istringstream lines{scene};
	for (std::string line; std::getline(lines, line);) {
		if (false == line.starts_with("span ")) {
			continue;
		}
		auto &span{spans.emplace_back()};
		for (std::size_t point = 0; point < 4 && std::getline(lines, line); ++point) {
			std::istringstream numbers{line};
			auto &made{span.points.emplace_back()};
			for (double number; numbers >> number;) {
				made.push_back(number);
			}
			REQUIRE(made.size() == 3);
		}
		std::getline(lines, span.rest);
	}
	return spans;
}

std::string clampAt(std::string const &name, double const x, double const y, double const z, double const rope) {
	std::ostringstream text;
	text << "node 1000 0 " << name << " suspension at " << x << ' ' << y << ' ' << z << " rope 0 " << rope << ' ' << z << " clamp_only endsuspension\n";
	return text.str();
}

std::string chainOf(std::string const &name, std::string const &type, std::string const &rest) {
	return "node -1 0 " + name + " chain power zas1 voltage 3000 current 2500 resistivity 0.01 material cu thickness 3 state 0 type " + type + " " + rest + " endchain\n";
}

} // namespace

TEST_CASE("catenary scene: a clamp inside a span holds the contact wires, the messenger wire goes past it as it hangs") {
	auto const ends{clampAt("s0", 0.0, 5.5, 0.0, 7.2) + clampAt("s1", 0.0, 5.5, 60.0, 7.2)};
	auto const spans{spansOf(sceneOf(ends + clampAt("h", 0.3, 5.4, 40.0, 6.0) + chainOf("c", "YC120-2C", "free h messenger suspensions s0 h s1")))};
	REQUIRE(spans.size() == 2);
	// the contact wires bend at the clamp
	CHECK(spans[0].points[1] == std::vector{0.3, 5.4, 40.0});
	CHECK(spans[1].points[0] == spans[0].points[1]);
	// the messenger wire stays on its straight way in plan, below the line between its suspensions, not at the point of the clamp
	auto const &rope{spans[0].points[3]};
	CHECK(rope[0] == doctest::Approx(0.0));
	CHECK(rope[1] < 7.1);
	CHECK(rope[1] > 6.0);
	CHECK(spans[1].points[2] == rope);
	// both parts have the droppers of the whole length
	CHECK(spans[0].rest.find(" pull 0.000 60.0") != std::string::npos);
	CHECK(spans[1].rest.find(" pull 40.0") != std::string::npos);
}

TEST_CASE("catenary scene: the contact wires go straight past a suspension which lets go of them") {
	auto const ends{clampAt("s0", 0.2, 5.5, 0.0, 7.2) + clampAt("s1", -0.2, 5.5, 60.0, 7.2)};
	auto const spans{spansOf(sceneOf(ends + clampAt("m", 2.0, 6.0, 30.0, 7.1) + chainOf("c", "YC120-2C", "free m contact suspensions s0 m s1")))};
	REQUIRE(spans.size() == 2);
	auto const &wire{spans[0].points[1]};
	CHECK(wire[1] == doctest::Approx(5.5));
	CHECK(std::abs(wire[0]) < 0.02);
	CHECK(spans[0].points[3] == std::vector{0.0, 7.1, 30.0});
}

TEST_CASE("catenary scene: past the suspension of a pair only one messenger wire and one contact wire go on, beside those of the other pair") {
	auto const poles{clampAt("s0", 0.0, 5.5, 0.0, 7.2) + clampAt("s1", 0.0, 5.5, 60.0, 7.2) + clampAt("s2", 0.0, 5.5, 81.0, 7.2) + clampAt("e", 1.0, 6.0, 81.0, 7.0)};
	auto const spans{spansOf(sceneOf(poles + chainOf("c", "2C120-2C", "pair 1 end s1 suspensions s0 s1 s2") + chainOf("d", "2C120-2C", "pair 2 end s1 suspensions s1 e")))};
	REQUIRE(spans.size() == 3);
	CHECK(spans[0].rest.find(" type 2C120-2C") != std::string::npos);
	CHECK(spans[0].rest.find("/pair") == std::string::npos);
	CHECK(spans[0].points[1] == std::vector{0.0, 5.5, 60.0});
	for (auto const span : {std::size_t{1}, std::size_t{2}}) {
		CHECK(spans[span].rest.find(" type 2C120-2C/pair") != std::string::npos);
		CHECK(std::abs(spans[span].points[0][0]) == doctest::Approx(0.04).epsilon(0.05));
	}
	CHECK(spans[1].points[0][0] * spans[2].points[0][0] < 0.0);
	// the lower messenger wire goes with the second pair
	CHECK(spans[1].points[2][1] == doctest::Approx(7.2));
	CHECK(spans[2].points[2][1] == doctest::Approx(7.16));
	CHECK(spans[1].points[1] == std::vector{0.0, 5.5, 81.0});
	CHECK(spans[2].points[1] == std::vector{1.0, 6.0, 81.0});
}

TEST_CASE("catenary network: one pair of a type with two messenger and two contact wires has half of its tensions") {
	auto const catalogue{std::string{EU07_UNIT_TESTS_DATA} + "/catenary_scene/catalogue/"};
	catenary::type_registry types;
	types.directory(catalogue);
	auto const *whole{types.find("2C120-2C")};
	auto const *pair{types.find(catenary::type_registry::pair_symbol("2C120-2C"))};
	REQUIRE(whole != nullptr);
	REQUIRE(pair != nullptr);
	CHECK(pair->type.messenger_count == 1);
	CHECK(pair->type.contact_count == 1);
	CHECK(pair->type.messenger_tension == doctest::Approx(0.5 * whole->type.messenger_tension));
	CHECK(pair->type.contact_tension == doctest::Approx(0.5 * whole->type.contact_tension));
	CHECK(pair->type.y_tension == 0.0);
}

TEST_CASE("catenary network: the lower messenger wire on a clamp of its own joins the upper one at the first dropper") {
	auto const catalogue{std::string{EU07_UNIT_TESTS_DATA} + "/catenary_scene/catalogue/"};
	catenary::type_registry types;
	types.directory(catalogue);
	auto const *type{types.find("2C120-2C")};
	REQUIRE(type != nullptr);
	REQUIRE(type->type.messenger_count == 2);
	catenary::span_points points{{0.0, 5.6, 0.0}, {0.0, 5.6, 40.0}, {0.0, 7.0, 0.0}, {0.0, 7.0, 40.0}};
	points.messenger2_start_set = true;
	points.messenger2_start = {0.08, 6.93, 0.0};
	catenary::span_solution solution;
	std::string error;
	REQUIRE(catenary::solve_span_points(*type, {5.0, 10.0, 10.0, 10.0, 5.0}, points, false, false, solution, error));
	catenary::span_geometry geometry;
	catenary::build_geometry(*type, solution, points, 0.04, geometry);
	auto starts{false};
	for (auto const &element : geometry.elements) {
		if (element.kind != catenary::element_kind::messenger) {
			continue;
		}
		starts = starts || (element.from.x == doctest::Approx(0.08) && element.from.y == doctest::Approx(6.93) && element.from.z == doctest::Approx(0.0));
		// past the first dropper the clamps hold it right under the upper one
		if (element.from.z > 5.0 - 1e-6) {
			CHECK(element.from.x == doctest::Approx(0.0));
		}
	}
	CHECK(starts);
}
