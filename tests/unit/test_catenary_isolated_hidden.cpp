#include "stdafx.h"
#include "doctest.h"

#include <sstream>
#include <string>
#include <vector>

#include "world/catenary_suspension.h"

// an insulated tension overlap whose insulators aren't drawn ("isolated end ... hidden"): still insulated, read and written back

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

TEST_CASE("catenary chain: insulators of an insulated overlap left out of the drawing") {
	std::vector<std::string> errors;
	auto const file{parse("node -1 0 c1 chain power p isolated start isolated end at 3 hidden suspensions s1 s2 endchain", errors)};
	CHECK(errors.empty());
	REQUIRE(file.chains.size() == 1);
	auto const &chain{file.chains.front()};
	CHECK(chain.isolated[0]);
	CHECK_FALSE(chain.isolated_hidden[0]);
	CHECK(chain.isolated[1]);
	CHECK(chain.isolated_hidden[1]);
	CHECK(chain.isolated_at[1] == doctest::Approx(3.0));
	auto const written{catenary::write_chain(chain)};
	CHECK(written.find(" isolated start isolated end at 3 hidden") != std::string::npos);
	auto const again{parse(written, errors)};
	REQUIRE(again.chains.size() == 1);
	CHECK(again.chains.front().isolated_hidden[1]);
	CHECK_FALSE(again.chains.front().isolated_hidden[0]);
}
