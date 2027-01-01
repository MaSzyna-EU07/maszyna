#include "stdafx.h"
#include "doctest.h"

#include "catenary_scene_world.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "world/catenary_network.h"
#include "world/catenary_scene.h"
#include "world/catenary_suspension.h"

#include <array>
#include <cmath>
#include <cstddef>
#include <format>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

// a section break (cards 0071, 0073, 0075 of the old Kolprojekt): two chains meet between two poles with no anchorings. P1 at z = 100, P2 at
// z = 135; the incoming chain a works by P1 and is lifted at P2, the outgoing one b the other way round

namespace {

struct span_text {
	std::string head;
	std::string rest;
	std::vector<std::vector<double>> points;
};

struct wiredScene {
	explicit wiredScene(std::string const &entries) {
		auto const catalogue{std::string{EU07_UNIT_TESTS_DATA} + "/catenary_scene/catalogue/"};
		catenary_scene_data(catalogue);
		catenary::types().directory(catalogue);
		catenary::types().report_to([](std::string const &message) { ErrorLog(message); });
		Global.bLoadTraction = true;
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
	~wiredScene() { Global.bLoadTraction = traction; }
	wiredScene(wiredScene const &) = delete;
	wiredScene &operator=(wiredScene const &) = delete;

	static std::vector<span_text> spans() {
		std::vector<span_text> found;
		std::istringstream lines{test::catenary_world::dump(false)};
		for (std::string line; std::getline(lines, line);) {
			if (false == line.starts_with("span ")) {
				continue;
			}
			auto &span{found.emplace_back()};
			span.head = line;
			for (std::size_t point = 0; point < 4 && std::getline(lines, line); ++point) {
				std::istringstream numbers{line};
				auto &made{span.points.emplace_back()};
				for (double number; numbers >> number;) {
					made.push_back(number);
				}
			}
			std::getline(lines, span.rest);
		}
		return found;
	}
	static span_text span(std::string_view const name) {
		for (auto const &span : spans()) {
			if (span.head.starts_with(std::format("span {} ", name))) {
				return span;
			}
		}
		return {};
	}

	bool traction{Global.bLoadTraction};
	test::catenary_world::session session{test::catenary_world::fittings::none};
};

std::string pole(std::string_view const name, double const x, double const z, std::string_view const card) {
	return std::format("node 1000 0 {} suspension scheme {} at {} 5.6 {} rope 0 7.3 {} pole 1611-11 2.4 0 {} endsuspension\n", name, card, x, z, z, z);
}

std::string clampAt(std::string_view const name, double const x, double const z) { return std::format("node 1000 0 {} suspension at {} 5.6 {} clamp_only endsuspension\n", name, x, z); }

std::string chainOf(std::string_view const name, std::string_view const rest) {
	return std::format("node -1 0 {} chain power zas_{} voltage 3000 current 2500 resistivity 0.01 material cu thickness 3 state 0 type C120-2C {} endchain\n", name, name, rest);
}

std::string sectionBreak() {
	return pole("a0", 0.2, 40.0, "1115 1") + pole("p1", -0.15, 100.0, "136 3") + pole("p2", 0.15, 135.0, "135 3") + pole("b4", -0.2, 195.0, "1115 1") + clampAt("ma", -0.1, 118.0) + clampAt("mb", 0.1, 117.0) +
	       clampAt("ea", 0.0, 157.0) + clampAt("eb", 0.0, 78.0) + chainOf("a", "section_break end p1 b second_net p2 suspensions a0 p1 ma p2 ea") +
	       chainOf("b", "section_break start p1 a second_net p1 free mb messenger suspensions eb p1 mb p2 b4");
}

} // namespace

TEST_CASE("catenary section break: the entry is read and written back") {
	catenary::suspension_file file;
	std::vector<std::string> errors;
	std::vector<std::string> tokens;
	std::istringstream text{chainOf("a", "section_break end p1 b suspensions a0 p1 ma p2 ea")};
	for (std::string word; text >> word;) {
		tokens.push_back(word);
	}
	catenary::parse_suspensions(tokens, "net.txt", file, errors, false);
	CHECK(errors.empty());
	REQUIRE(file.chains.size() == 1);
	CHECK(file.chains.front().section_break[1].pole == "p1");
	CHECK(file.chains.front().section_break[1].other == "b");
	CHECK(file.chains.front().section_break[0].pole.empty());
	CHECK(catenary::write_chain(file.chains.front()).find(" section_break end p1 b ") != std::string::npos);
}

TEST_CASE("catenary section break: one messenger wire, the contact wires cut at the two poles") {
	wiredScene const world{sectionBreak()};
	// chain a: its messenger ends on p1
	CHECK(wiredScene::span("a_1").rest.find("gap") == std::string::npos);
	CHECK(wiredScene::span("a_2").rest.find("gap messenger -10") != std::string::npos);
	CHECK(wiredScene::span("a_2").rest.find("gap contact") == std::string::npos);
	// insulated by p2, the messenger none
	CHECK(wiredScene::span("a_3").rest.find("gap contact") != std::string::npos);
	// past it a single wire of the section of the other chain
	auto const past{wiredScene::span("a_4")};
	CHECK(past.rest.find("C120-2C/pair") != std::string::npos);
	CHECK(past.head.find("zas_b") != std::string::npos);
	CHECK(wiredScene::span("a_3").head.find("zas_a") != std::string::npos);
	// chain b: its clamped end is of the section of a, its insulators by p1, the one in the messenger too
	CHECK(wiredScene::span("b_1").head.find("zas_a") != std::string::npos);
	CHECK(wiredScene::span("b_1").rest.find("gap messenger -10") != std::string::npos);
	auto const cut{wiredScene::span("b_2")};
	CHECK(cut.head.find("zas_b") != std::string::npos);
	CHECK(cut.rest.find("gap contact 0.0") != std::string::npos);
	CHECK(cut.rest.find("gap messenger") != std::string::npos);
	CHECK(cut.rest.find("gap messenger -10") == std::string::npos);
	CHECK(wiredScene::span("b_3").rest.find("gap") == std::string::npos);
	// the messenger of b begins where that of a ends
	auto const before{wiredScene::span("a_1")};
	for (std::size_t axis = 0; axis < 3; ++axis) {
		CHECK(cut.points[2][axis] == doctest::Approx(before.points[3][axis]).epsilon(0.001));
	}
	// the wires lifted at the poles
	CHECK(wiredScene::span("a_4").points[0][1] > 5.7);
	CHECK(cut.points[0][1] > 5.7);
}

TEST_CASE("catenary section break: the clamped ends lie by the wires of the other chain, also after it moves") {
	wiredScene const world{sectionBreak()};
	// the wires of b between p2 (0.15 at z 135) and b4 (-0.2 at z 195), at z 157
	auto const beside = [](double const x) {
		auto const end{wiredScene::span("a_4").points[1]};
		CHECK(end[2] == doctest::Approx(157.0).epsilon(0.01));
		CHECK(std::abs(end[0] - x) == doctest::Approx(0.08 + 0.5 * 0.08).epsilon(0.01)); // the clamp from the nearer one of two wires
		CHECK(end[1] == doctest::Approx(5.6).epsilon(0.001));
	};
	beside(0.15 - 0.35 * 22.0 / 60.0);
	for (std::size_t index = 0; index < catenary_scene_size(); ++index) {
		if (auto const *data{catenary_scene_get(index)}; data->name == "b4") {
			auto moved{*data};
			moved.at[0] = 0.25;
			catenary_scene_update(index, moved);
			break;
		}
	}
	beside(0.15 + 0.10 * 22.0 / 60.0);
}

TEST_CASE("catenary section break: two chains which name each other at the same end still load") {
	wiredScene const world{pole("p1", -0.15, 100.0, "136 3") + pole("p2", 0.15, 135.0, "135 3") + clampAt("ma", -0.1, 118.0) + clampAt("mb", 0.1, 117.0) + clampAt("ea", 0.0, 157.0) +
	                       clampAt("eb", 0.05, 157.0) + chainOf("a", "section_break end p1 b suspensions p1 ma p2 ea") + chainOf("b", "section_break end p1 a suspensions p1 mb p2 eb")};
	CHECK(wiredScene::span("a_3").points.size() == 4);
	CHECK(wiredScene::span("b_3").points.size() == 4);
}

TEST_CASE("catenary section break: the chains aren't joined there") {
	wiredScene const world{sectionBreak()};
	for (std::size_t chain = 0; chain < catenary_chain_size(); ++chain) {
		CHECK(catenary_chain_connectors(chain) == 0);
	}
}

TEST_CASE("catenary scene: the tees with two networks give the clamps of the second one") {
	for (auto const card : {181, 182, 184, 192, 193, 194}) {
		CAPTURE(card);
		wiredScene const world{std::format("node 1000 0 p suspension scheme {} 4 at 0 5.6 0 rope 0 7.3 0 pole 1611-11 2.9 0 0 endsuspension\n", card)};
		std::array<double, 3> wire{};
		std::array<double, 3> rope{};
		auto hasRope{false};
		REQUIRE(catenary_scene_second_net(0, wire.data(), rope.data(), hasRope));
		CHECK(wire[0] == doctest::Approx(-0.30));
		CHECK(wire[1] == doctest::Approx(5.6));
		REQUIRE(hasRope);
		CHECK(rope[1] - wire[1] == doctest::Approx(1.30).epsilon(0.01));
	}
}
