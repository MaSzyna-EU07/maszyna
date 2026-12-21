#include "stdafx.h"
#include "doctest.h"

#include <filesystem>
#include <format>
#include <fstream>
#include <compare>
#include <map>
#include <regex>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

// a key of a section of the .fiz read in fizsections.cpp has one reader there. two parts of the physics that read the same
// key of the same section each take its value, so a vehicle that gives the key for one of them gives it to the other too,
// and what the key stands for is counted twice (the own needs of a diesel engine read by its governor and by its excitation,
// say). the readers are found in the source of the loader, physics/components/fizsections.cpp: a text in quotes followed by
// the line of the section (Input, line or Line), in the functions which read the sections. a part of the physics that
// needs a value another part reads takes it from that part, or gives its own key another name. the sections a component
// reads itself, as the ST44's DEExcitation: and DEMotors: in physics/components/st44/maincircuit.cpp, aren't looked at

namespace {

struct reader {
	std::string function;
	std::string key;
	auto operator<=>(reader const &Other) const = default;
};

// the keys read twice on purpose: MaxVoltage of a power source, read for each of its two kinds
std::set<reader> const allowed{{"physics::Vehicle::LoadFIZ_PowerParamsDecode", "MaxVoltage"}};

std::map<reader, std::vector<int>> key_readers(std::filesystem::path const &Source) {
	std::ifstream input{Source};
	REQUIRE(input.is_open());
	// the head of a function starts its line and has its name before the parenthesis
	std::regex const head{R"(^[A-Za-z_][A-Za-z0-9_:<>&\* ]* ([A-Za-z_][A-Za-z0-9_:]*)\(.*[^;]\s*$)"};
	std::regex const read{R"re("([A-Za-z][A-Za-z0-9_]*)"\s*,\s*(Input|line|Line)\b)re"};
	std::map<reader, std::vector<int>> result;
	std::string function;
	std::string text;
	int number{0};
	while (std::getline(input, text)) {
		++number;
		if (std::smatch found; std::regex_search(text, found, head)) {
			function = found[1];
		}
		for (std::sregex_iterator each{text.begin(), text.end(), read}, end; each != end; ++each) {
			result[{function, (*each)[1]}].push_back(number);
		}
	}
	return result;
}

} // namespace

TEST_CASE("fiz: a key of fizsections.cpp is read once in its function") {
	auto const source{std::filesystem::path{EU07_UNIT_TESTS_DATA} / ".." / ".." / ".." / "physics" / "components" / "fizsections.cpp"};
	auto const readers{key_readers(source)};
	// the loader is found and read: it has hundreds of keys
	REQUIRE(readers.size() > 400);
	for (auto const &[which, lines] : readers) {
		if (lines.size() < 2 || allowed.contains(which)) {
			continue;
		}
		std::string where;
		for (auto const line : lines) {
			where += std::format("{}{}", where.empty() ? "" : ", ", line);
		}
		FAIL_CHECK(std::format("{} is read {} times in {} (fizsections.cpp, lines {}): give it one reader, or the second part its own key", which.key, lines.size(), which.function, where));
	}
	// the exceptions are still there, so the list doesn't keep what is gone
	for (auto const &which : allowed) {
		CAPTURE(which.key);
		auto const found{readers.find(which)};
		CHECK((found != readers.end() && found->second.size() > 1));
	}
}
