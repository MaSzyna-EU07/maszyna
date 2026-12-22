#pragma once

#include "doctest.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

// what the code under test makes, written out as a text of lines of words and compared with the text kept in data/<name>.txt.
// the kept text is written anew by a run with EU07_UNIT_TESTS_UPDATE_TEXTS=1, on the code before a change. the words have to be
// the same and so do the whole numbers; the numbers with a fraction may differ in their last digits, as the compilers and their
// mathematical functions do. with EU07_UNIT_TESTS_EXACT_TEXTS=1 they mayn't: the check of a change with one and the same compiler. a
// line starting with "exact", such as the hash of a lot of numbers, is compared then only

namespace test {

// a number of a text with all its digits, so that it reads back as the very same one; one which isn't a number the same with every
// compiler
inline std::string number(double const Value) {
	if (std::isnan(Value)) {
		return "nan";
	}
	std::ostringstream text;
	text.precision(17);
	text << Value;
	return text.str();
}

inline std::string number(float const Value) {
	if (std::isnan(Value)) {
		return "nan";
	}
	std::ostringstream text;
	text.precision(9);
	text << Value;
	return text.str();
}

inline std::vector<std::string> words(std::string const &Line) {
	std::istringstream line{Line};
	std::vector<std::string> result;
	for (std::string word; line >> word;) {
		result.push_back(word);
	}
	return result;
}

inline bool whole_number(std::string_view const Word) {
	return Word.find_first_not_of("-0123456789") == std::string_view::npos;
}

inline bool same_word(std::string const &Kept, std::string const &Now, double const Tolerance) {
	if (Kept == Now) {
		return true;
	}
	// the first number of a point, "(1.5 2 3 )"
	if (Kept.starts_with('(') && Now.starts_with('(')) {
		return same_word(Kept.substr(1), Now.substr(1), Tolerance);
	}
	if (std::getenv("EU07_UNIT_TESTS_EXACT_TEXTS") != nullptr) {
		return false;
	}
	char *keptend{nullptr};
	char *nowend{nullptr};
	auto const kept{std::strtod(Kept.c_str(), &keptend)};
	auto const now{std::strtod(Now.c_str(), &nowend)};
	if (keptend == Kept.c_str() || nowend == Now.c_str() || *keptend != '\0' || *nowend != '\0') {
		return false;
	}
	if (whole_number(Kept) && whole_number(Now)) {
		return kept == now; // -0 is 0
	}
	return std::abs(kept - now) <= Tolerance * std::max({1.0, std::abs(kept), std::abs(now)});
}

inline bool same_line(std::string const &Kept, std::string const &Now, double const Tolerance) {
	if (Kept == Now) {
		return true;
	}
	if (Kept.starts_with("exact ") && Now.starts_with("exact ")) {
		return std::getenv("EU07_UNIT_TESTS_EXACT_TEXTS") == nullptr;
	}
	return std::ranges::equal(words(Kept), words(Now), [Tolerance](std::string const &Left, std::string const &Right) { return same_word(Left, Right, Tolerance); });
}

// the lines of the text, without the line ends of the checkout
inline std::vector<std::string> lines(std::istream &Text) {
	std::vector<std::string> result;
	for (std::string line; std::getline(Text, line);) {
		std::erase(line, '\r');
		result.push_back(line);
	}
	return result;
}

// Tolerance: how much the numbers with a fraction may differ by, a share of them (of 1 for those under it)
inline void check_golden_text(std::string const &Name, std::string const &Text, double const Tolerance = 2e-6) {
	auto const path{std::filesystem::path{EU07_UNIT_TESTS_DATA} / (Name + ".txt")};
	if (std::getenv("EU07_UNIT_TESTS_UPDATE_TEXTS") != nullptr) {
		std::filesystem::create_directories(path.parent_path());
		std::ofstream{path, std::ios::binary | std::ios::trunc} << Text;
	}
	std::ifstream file{path, std::ios::binary};
	std::istringstream text{Text};
	auto const kept{lines(file)};
	auto const now{lines(text)};
	CHECK(kept.size() == now.size());
	for (std::size_t i = 0; i < std::min(kept.size(), now.size()); ++i) {
		if (false == same_line(kept[i], now[i], Tolerance)) {
			FAIL_CHECK(Name << ".txt, line " << i + 1 << "\nkept: " << kept[i] << "\nnow:  " << now[i]);
			return;
		}
	}
}

} // namespace test
