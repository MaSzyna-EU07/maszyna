#include "stdafx.h"
#include "doctest.h"

#include <sstream>
#include <string>
#include <string_view>
#include <vector>

#include "world/catenary_suspension.h"

// the entry of a disconnector of the catenary file: where its leads clamp onto the wires ("from_at" / "to_at", metres from the
// pole along the span, negative - in the span on the other side of the pole, up to a span long) and an assembly along the track on the
// other side of its pole ("other_side"); without them it is written as before

namespace {

std::vector<std::string> tokensOf(std::string_view const Text) {
	std::istringstream stream{std::string(Text)};
	std::vector<std::string> tokens;
	std::string token;
	while (stream >> token) {
		tokens.push_back(token);
	}
	return tokens;
}

catenary::suspension_file parse(std::string_view const Text, std::vector<std::string> &Errors) {
	catenary::suspension_file file;
	catenary::parse_suspensions(tokensOf(Text), "test", file, Errors, false);
	return file;
}

} // namespace

TEST_CASE("catenary disconnector: the places of the leads and the other side survive a load and a save") {
	std::vector<std::string> errors;
	auto const file{parse("node -1 0 d1 disconnector state open from a s1 to b s2 card 0662 from_at -1.25 to_at 2 other_side enddisconnector", errors)};
	CHECK(errors.empty());
	REQUIRE(file.disconnectors.size() == 1);
	auto const &entry{file.disconnectors.front()};
	CHECK(entry.from_at == doctest::Approx(-1.25));
	CHECK(entry.to_at == doctest::Approx(2.0));
	CHECK(entry.other_side);
	auto const written{catenary::write_disconnector(entry)};
	CHECK(written.find(" from_at -1.25 to_at 2 other_side enddisconnector") != std::string::npos);
	auto const again{parse(written, errors)};
	REQUIRE(again.disconnectors.size() == 1);
	CHECK(again.disconnectors.front().from_at == doctest::Approx(entry.from_at));
	CHECK(again.disconnectors.front().other_side);
}

TEST_CASE("catenary disconnector: the chosen drive survives a load and a save") {
	std::vector<std::string> errors;
	auto const file{parse("node -1 0 d1 disconnector state closed from a s1 to b s2 card 0661 drive 7470 enddisconnector", errors)};
	CHECK(errors.empty());
	REQUIRE(file.disconnectors.size() == 1);
	CHECK(file.disconnectors.front().drive == "7470");
	CHECK(catenary::write_disconnector(file.disconnectors.front()).find(" drive 7470 enddisconnector") != std::string::npos);
}

TEST_CASE("catenary disconnector: without the new entries, 1.5 m on the usual side and written as before") {
	std::vector<std::string> errors;
	auto const text{"node -1 0 d1 disconnector state closed from a s1 to cable - card 0661 enddisconnector"};
	auto const file{parse(text, errors)};
	CHECK(errors.empty());
	REQUIRE(file.disconnectors.size() == 1);
	CHECK(file.disconnectors.front().from_at == doctest::Approx(1.5));
	CHECK(file.disconnectors.front().to_at == doctest::Approx(1.5));
	CHECK_FALSE(file.disconnectors.front().other_side);
	CHECK(catenary::write_disconnector(file.disconnectors.front()) == text);
}

TEST_CASE("catenary disconnector: a lead along the span further than 2 m is read") {
	std::vector<std::string> errors;
	auto const file{parse("node -1 0 d1 disconnector from a s1 to b s2 from_at 23.5 enddisconnector", errors)};
	CHECK(errors.empty());
	REQUIRE(file.disconnectors.size() == 1);
	CHECK(file.disconnectors.front().from_at == doctest::Approx(23.5));
}

TEST_CASE("catenary disconnector: a lead further than any span is refused") {
	std::vector<std::string> errors;
	auto const file{parse("node -1 0 d1 disconnector from a s1 to b s2 from_at 250 enddisconnector", errors)};
	CHECK_FALSE(errors.empty());
	CHECK(file.disconnectors.empty());
}
