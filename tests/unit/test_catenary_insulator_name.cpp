#include "stdafx.h"
#include "doctest.h"

#include <sstream>
#include <string>
#include <vector>

#include "world/catenary_suspension.h"

// a section insulator with a name of its own ("name <name>" at the end of its entry), only to tell it apart: read and written back,
// and an entry without it as before

namespace {

catenary::suspension_file parse(std::string const &Text, std::vector<std::string> &Errors) {
	std::istringstream stream{Text};
	std::vector<std::string> tokens;
	std::string token;
	while (stream >> token) {
		tokens.push_back(token);
	}
	catenary::suspension_file file;
	catenary::parse_suspensions(tokens, "test", file, Errors, false);
	return file;
}

} // namespace

TEST_CASE("catenary chain: a section insulator keeps its name") {
	std::vector<std::string> errors;
	auto const file{parse("node -1 0 c1 chain power p insulator s1 resin q at 12.5 skin siec_trakcyjna/siec_old name Iz-7 suspensions s1 s2 endchain", errors)};
	CHECK(errors.empty());
	REQUIRE(file.chains.size() == 1);
	REQUIRE(file.chains.front().insulators.size() == 1);
	auto const &insulator{file.chains.front().insulators.front()};
	CHECK(insulator.name == "Iz-7");
	CHECK(insulator.skin == "siec_trakcyjna/siec_old");
	CHECK(catenary::write_chain(file.chains.front()).find(" skin siec_trakcyjna/siec_old name Iz-7") != std::string::npos);
}

TEST_CASE("catenary chain: a section insulator without a name is written as before") {
	std::vector<std::string> errors;
	auto const file{parse("node -1 0 c1 chain power p insulator s1 ceramic - suspensions s1 s2 endchain", errors)};
	CHECK(errors.empty());
	REQUIRE(file.chains.size() == 1);
	auto const written{catenary::write_chain(file.chains.front())};
	CHECK(written.find(" insulator s1 ceramic -") != std::string::npos);
	CHECK(written.find(" name ") == std::string::npos);
}
