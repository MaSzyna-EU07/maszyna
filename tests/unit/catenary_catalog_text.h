#pragma once

#include "world/catenary_cantilever.h"

#include <sstream>
#include <string>
#include <string_view>
#include <vector>

namespace test {

// the catalogue of the catenary written in a test, as the files of data/ have it
inline catenary::cantilever_catalog parsed(std::string_view const text, std::vector<std::string> &errors) {
	std::istringstream stream{std::string{text}};
	std::vector<std::string> tokens;
	std::string token;
	while (stream >> token) {
		tokens.push_back(token);
	}
	catenary::cantilever_catalog catalog;
	catalog.parse(tokens, "test.txt", errors);
	return catalog;
}

} // namespace test
