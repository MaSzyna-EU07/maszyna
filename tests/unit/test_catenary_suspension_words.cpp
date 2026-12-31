#include "stdafx.h"
#include "doctest.h"

#include "world/catenary_suspension.h"

#include <array>
#include <string>
#include <string_view>
#include <vector>

// the small entries of the files of the catenary (world/catenary_suspension.cpp) as they are read and written today: the guys and the
// foundations of the poles, the names of the states, and what is done with a file already read

namespace {

using words = std::vector<std::string>;

void check_point(std::array<double, 3> const &Point, std::array<double, 3> const &Expected) {
	for (std::size_t index{0}; index < Expected.size(); ++index) {
		CAPTURE(index);
		CHECK(Point[index] == doctest::Approx(Expected[index]));
	}
}

catenary::suspension named(std::string_view const Name) {
	catenary::suspension entry;
	entry.name = Name;
	return entry;
}

catenary::chain chain_of(std::string_view const Name, words const &Suspensions) {
	catenary::chain chain;
	chain.name = Name;
	chain.suspensions = Suspensions;
	return chain;
}

} // namespace

TEST_CASE("catenary entries: the guys of a pole") {
	catenary::pole_guy guy;
	REQUIRE(catenary::parse_guy({"370", "8.1", "-0.5", "22", "1", "3"}, guy));
	// the direction within a turn
	CHECK(guy.heading == doctest::Approx(10.0));
	CHECK(guy.distance == doctest::Approx(8.1));
	CHECK(guy.height == doctest::Approx(-0.5));
	CHECK(guy.load == 22);
	CHECK(guy.insulated);
	CHECK(guy.point == 3);
	CHECK(catenary::write_guys({guy, catenary::pole_guy{}}) == " guy 10.00 8.100 -0.500 22 1 3 guy 0.00 8.100 0.000 35 0 0");
	CHECK(catenary::write_guys({}).empty());

	std::vector<words> const wrong{
	    {"0", "8.1", "0", "35", "0"}, // a value short
	    {"0", "8.1", "0", "35", "0", "0", "0"}, // and one too many
	    {"x", "8.1", "0", "35", "0", "0"},
	    {"0", "1.9", "0", "35", "0", "0"}, // 2 to 15 m away
	    {"0", "15.1", "0", "35", "0", "0"},
	    {"0", "8.1", "3.1", "35", "0", "0"}, // 3 m up or down at most
	    {"0", "8.1", "0", "30", "0", "0"}, // 22 or 35 kN
	    {"0", "8.1", "0", "35", "2", "0"},
	    {"0", "8.1", "0", "35", "0", "5"}, // 0 to 4, whole
	    {"0", "8.1", "0", "35", "0", "1.5"},
	};
	for (std::size_t index{0}; index < wrong.size(); ++index) {
		CAPTURE(index);
		CHECK_FALSE(catenary::parse_guy(wrong[index], guy));
	}
	// a wrong entry leaves the guy as it was
	CHECK(guy.heading == doctest::Approx(10.0));
	CHECK(guy.load == 22);
	REQUIRE(catenary::parse_guy({"-90", "2", "3", "35", "0", "0"}, guy));
	CHECK(guy.heading == doctest::Approx(270.0));
	CHECK_FALSE(guy.insulated);
}

TEST_CASE("catenary entries: the foundation of a pole") {
	int variant{0};
	int skin{0};
	REQUIRE(catenary::parse_foundation({"2", "4"}, variant, skin));
	CHECK(variant == 2);
	CHECK(skin == 4);
	CHECK(catenary::write_foundation(variant, skin) == " foundation 2 4");
	CHECK(catenary::write_foundation(0, 3) == " foundation 0 3");
	// that of the data of the pole isn't written
	CHECK(catenary::write_foundation(0, 0).empty());

	for (auto const &wrong : std::vector<words>{{"5", "1"}, {"1", "-1"}, {"1.5", "1"}, {"1", "x"}, {"1"}, {"1", "1", "1"}}) {
		variant = 2;
		skin = 4;
		CAPTURE(wrong.front());
		CHECK_FALSE(catenary::parse_foundation(wrong, variant, skin));
		// a wrong entry gives the one of the data of the pole
		CHECK(variant == 0);
		CHECK(skin == 0);
	}
}

TEST_CASE("catenary entries: the names of the states") {
	std::array<std::string, 7> const dismantled{"intact", "wires", "looted", "poles", "construction", "messenger_only", "bare"};
	for (std::size_t index{0}; index < dismantled.size(); ++index) {
		auto const state{static_cast<int>(index)};
		CHECK(catenary::dismantled_name(state) == dismantled[index]);
		CHECK(catenary::dismantled_of(dismantled[index]) == state);
	}
	CHECK(catenary::dismantled_name(7) == dismantled[0]);
	CHECK(catenary::dismantled_of("Wires") == -1);

	std::array<std::string, 6> const wrecks{"intact", "cut", "looted", "gone", "construction", "working"};
	for (std::size_t index{0}; index < wrecks.size(); ++index) {
		auto const state{static_cast<int>(index)};
		CHECK(catenary::anchor_wreck_name(state) == wrecks[index]);
		CHECK(catenary::anchor_wreck_of(wrecks[index]) == state);
	}
	CHECK(catenary::anchor_wreck_name(-1) == wrecks[0]);
	CHECK(catenary::anchor_wreck_name(6) == wrecks[0]);
	CHECK(catenary::anchor_wreck_of("wires") == -1);

	CHECK(catenary::disconnector_state_name(0) == std::string_view{"closed"});
	CHECK(catenary::disconnector_state_name(1) == std::string_view{"open"});
	CHECK(catenary::disconnector_state_name(2) == std::string_view{"earthed"});
	CHECK(catenary::disconnector_state_name(3) == std::string_view{"closed"});
}

TEST_CASE("catenary entries: which suspension holds the messenger wire") {
	catenary::chain chain;
	chain.messenger_from = {{"S2", "S3"}, {"S4", ""}, {"S2", "S5"}};
	// the first entry of the point counts
	std::string const listed{"S2"};
	CHECK(catenary::messenger_holder(chain, listed) == "S3");
	// without an entry, or with an empty one, the point itself
	std::string const empty{"S4"};
	CHECK(catenary::messenger_holder(chain, empty) == "S4");
	std::string const other{"S1"};
	CHECK(catenary::messenger_holder(chain, other) == "S1");
}

TEST_CASE("catenary entries: a chain with a suspension the file hasn't is left out") {
	catenary::suspension_file file;
	file.entries = {named("A"), named("B")};
	file.chains = {chain_of("whole", {"A", "B"}), chain_of("torn", {"A", "C", "D"}), chain_of("empty", {}), chain_of("lost", {"D", "B"})};
	std::vector<std::string> errors;
	catenary::check_chain_references(file, "net.txt", errors);
	REQUIRE(file.chains.size() == 2);
	CHECK(file.chains[0].name == "whole");
	CHECK(file.chains[1].name == "empty");
	// each with the first one missing
	std::vector<std::string> const expected{
	    R"(Bad catenary file "net.txt", suspension "torn": chain refers to suspension "C" which isn't in the file; the chain is left out)",
	    R"(Bad catenary file "net.txt", suspension "lost": chain refers to suspension "D" which isn't in the file; the chain is left out)"};
	CHECK(errors == expected);
}

TEST_CASE("catenary entries: a file moved by the origin of the scenery") {
	catenary::suspension_file file;
	file.entries.resize(1);
	file.anchors.resize(1);
	file.gantries.resize(1);
	file.substations.resize(1);
	auto &entry{file.entries.front()};
	entry.at[0] = 5.0;
	entry.pole[2] = -7.0;
	std::array<double, 3> const offset{100.0, 2.0, -50.0};

	catenary::shift_suspensions(file, offset.data());
	check_point(entry.at, {105.0, 2.0, -50.0});
	check_point(entry.attach, offset);
	check_point(entry.rope, offset);
	check_point(entry.pole, {100.0, 2.0, -57.0});
	check_point(entry.spread, offset);
	check_point(file.anchors.front().pole, offset);
	check_point(file.anchors.front().toward, offset);
	check_point(file.gantries.front().points[0], offset);
	check_point(file.gantries.front().points[1], offset);
	check_point(file.substations.front().at, offset);

	// back again as the editor writes it, and by nothing
	catenary::shift_suspensions(file, offset.data(), -1.0);
	check_point(entry.at, {5.0, 0.0, 0.0});
	check_point(file.gantries.front().points[1], {0.0, 0.0, 0.0});
	catenary::shift_suspensions(file, nullptr);
	check_point(entry.at, {5.0, 0.0, 0.0});
}
