#include "stdafx.h"
#include "doctest.h"

#include <sstream>
#include <string>
#include <vector>

#include "world/catenary_suspension.h"

// the wires of a chain on their own: the suspensions a wire goes past ("free"), the part where only one pair of the wires goes on
// ("pair") and a suspension with no cantilever ("clamp_only"), read and written back; entries without them as before

namespace {

catenary::suspension_file parse(std::string const &text, std::vector<std::string> &errors) {
	std::istringstream stream{text};
	std::vector<std::string> tokens;
	for (std::string token; stream >> token;) {
		tokens.push_back(token);
	}
	catenary::suspension_file file;
	catenary::parse_suspensions(tokens, "test", file, errors, false);
	return file;
}

} // namespace

TEST_CASE("catenary chain: the suspensions a wire goes past and the pairs are read and written back") {
	std::vector<std::string> errors;
	auto const file{parse("node -1 0 c1 chain power p free s2 contact free s3 messenger pair 2 end s2 pair 1 start s1 suspensions s1 s2 s3 endchain", errors)};
	CHECK(errors.empty());
	REQUIRE(file.chains.size() == 1);
	auto const &line{file.chains.front()};
	REQUIRE(line.free_wires.size() == 2);
	CHECK(line.free_wires[0] == std::pair{std::string{"s2"}, false});
	CHECK(line.free_wires[1] == std::pair{std::string{"s3"}, true});
	REQUIRE(line.pairs.size() == 2);
	CHECK(line.pairs[0].number == 2);
	CHECK(line.pairs[0].end);
	CHECK(line.pairs[0].from == "s2");
	CHECK_FALSE(line.pairs[1].end);
	CHECK(line.suspensions.size() == 3);
	auto const written{catenary::write_chain(line)};
	CHECK(written.find(" free s2 contact free s3 messenger pair 2 end s2 pair 1 start s1 suspensions s1 s2 s3") != std::string::npos);
	auto const again{parse(written, errors)};
	CHECK(errors.empty());
	REQUIRE(again.chains.size() == 1);
	CHECK(catenary::write_chain(again.chains.front()) == written);
}

TEST_CASE("catenary chain: a wrong wire or pair is an error, and a chain without them is written as before") {
	for (std::string const wrong : {"free s2 both", "pair 3 end s2", "pair 1 middle s2"}) {
		std::vector<std::string> errors;
		CHECK(parse("node -1 0 c1 chain power p " + wrong + " suspensions s1 s2 endchain", errors).chains.empty());
		CHECK_FALSE(errors.empty());
	}
	std::vector<std::string> errors;
	auto const written{catenary::write_chain(parse("node -1 0 c1 chain power p suspensions s1 s2 endchain", errors).chains.front())};
	CHECK(written.find(" free ") == std::string::npos);
	CHECK(written.find(" pair ") == std::string::npos);
}

TEST_CASE("catenary suspension: a clamp with no cantilever needs only its point") {
	std::vector<std::string> errors;
	auto const file{parse("node -1 0 s1 suspension at 1 5.5 30 clamp_only endsuspension", errors)};
	CHECK(errors.empty());
	REQUIRE(file.entries.size() == 1);
	CHECK(file.entries.front().clamp_only);
	auto const again{parse(catenary::write_suspension(file.entries.front()), errors)};
	CHECK(errors.empty());
	REQUIRE(again.entries.size() == 1);
	CHECK(again.entries.front().clamp_only);
	CHECK(parse("node -1 0 s1 suspension scheme 1110 1 at 1 5.5 30 clamp_only endsuspension", errors).entries.empty());
	CHECK_FALSE(errors.empty());
}
