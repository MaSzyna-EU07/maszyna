#include "stdafx.h"
#include "doctest.h"
#include "kept_text.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <optional>
#include <ranges>
#include <string_view>
#include <vector>

namespace {

// how much the numbers with a fraction may differ by, a share of them (of 1 for the smaller ones)
constexpr double tolerance{5e-6};

std::string_view folderToKeep()
{
	auto const *folder{std::getenv("EU07_ENGINE_TESTS_KEEP")};
	return folder != nullptr ? folder : std::string_view{};
}

std::vector<std::string_view> split(std::string_view const Text, char const Separator)
{
	std::vector<std::string_view> parts;
	for (auto const &part : std::views::split(Text, Separator))
	{
		parts.emplace_back(part.begin(), part.end());
	}
	return parts;
}

std::optional<double> numberIn(std::string_view const Word)
{
	// not std::from_chars(), which the standard library of older macs hasn't for the floating point numbers
	std::string const word{Word};
	char *end{nullptr};
	auto const value{std::strtod(word.c_str(), &end)};
	return false == word.empty() && *end == '\0' ? std::optional{value} : std::nullopt;
}

bool sameWord(std::string_view const Kept, std::string_view const Now)
{
	if (Kept == Now)
	{
		return true;
	}
	auto const kept{numberIn(Kept)};
	auto const now{numberIn(Now)};
	// a number which comes out whole has no fraction, so one of the two is enough
	bool const fraction{Kept.find('.') != std::string_view::npos || Now.find('.') != std::string_view::npos};
	return fraction && kept && now && std::abs(*kept - *now) <= tolerance * std::max({1.0, std::abs(*kept), std::abs(*now)});
}

bool sameLine(std::string_view const Kept, std::string_view const Now)
{
	return std::ranges::equal(split(Kept, ' '), split(Now, ' '), sameWord);
}

} // namespace

std::string test::number(double const Value)
{
	if (dumping())
	{
		return std::format("{}", Value);
	}
	auto text{std::format("{:.6f}", Value)};
	text.erase(text.find_last_not_of('0') + 1);
	if (text.ends_with('.'))
	{
		text.pop_back();
	}
	return text == "-0" ? "0" : text;
}

bool test::dumping()
{
	return false == folderToKeep().empty() && folderToKeep() != "data";
}

int test::runs(int const Kept, int const Dumped)
{
	return dumping() ? Dumped : Kept;
}

void test::checkKept(std::string_view const Name, std::string const &Text)
{
	auto const folder{dumping() ? folderToKeep() : std::string_view{EU07_ENGINE_TESTS_DATA}};
	auto const path{std::filesystem::path{folder} / std::format("{}.txt", Name)};
	if (false == folderToKeep().empty())
	{
		std::ofstream{path, std::ios::binary | std::ios::trunc} << Text;
		return;
	}
	std::ifstream file{path, std::ios::binary};
	std::string content{std::istreambuf_iterator<char>{file}, {}};
	std::erase(content, '\r'); // of the checkout
	auto const kept{split(content, '\n')};
	auto const now{split(Text, '\n')};
	CHECK(now.size() > 1);
	CHECK(kept.size() == now.size());
	auto const [keptline, nowline]{std::ranges::mismatch(kept, now, sameLine)};
	if (keptline != kept.end() && nowline != now.end())
	{
		FAIL_CHECK(std::format("{}.txt, line {}\nkept: {}\nnow:  {}", Name, std::distance(kept.begin(), keptline) + 1, *keptline, *nowline));
	}
}
