#include "stdafx.h"
#include "doctest.h"
#include "golden_text.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <format>
#include <fstream>
#include <sstream>
#include <vector>

namespace {

// how much the numbers with a fraction may differ by, a share of them (of 1 for the smaller ones)
constexpr double tolerance{5e-6};

// a folder the texts are written to with all the digits of the numbers and not checked, to set two builds side by side; none
// without it
char const *dump_folder()
{
	return std::getenv("EU07_WORLD_TESTS_DUMP");
}

std::vector<std::string> lines(std::string const &Text)
{
	std::vector<std::string> result;
	std::istringstream text{Text};
	for (std::string line; std::getline(text, line);)
	{
		std::erase(line, '\r'); // of the checkout
		result.push_back(line);
	}
	return result;
}

bool same_number(std::string const &Kept, std::string const &Now)
{
	if (Kept.find_first_of(".e") == std::string::npos && Now.find_first_of(".e") == std::string::npos)
	{
		return false;
	}
	char *keptend{nullptr};
	char *nowend{nullptr};
	auto const kept{std::strtod(Kept.c_str(), &keptend)};
	auto const now{std::strtod(Now.c_str(), &nowend)};
	if (keptend == Kept.c_str() || nowend == Now.c_str() || *keptend != '\0' || *nowend != '\0')
	{
		return false;
	}
	return std::abs(kept - now) <= tolerance * std::max({1.0, std::abs(kept), std::abs(now)});
}

bool same_line(std::string const &Kept, std::string const &Now)
{
	if (Kept == Now)
	{
		return true;
	}
	std::istringstream keptline{Kept};
	std::istringstream nowline{Now};
	std::vector<std::string> kept;
	std::vector<std::string> now;
	for (std::string word; keptline >> word;)
	{
		kept.push_back(word);
	}
	for (std::string word; nowline >> word;)
	{
		now.push_back(word);
	}
	return std::ranges::equal(kept, now, [](std::string const &Left, std::string const &Right) { return Left == Right || same_number(Left, Right); });
}

} // namespace

std::string test::number(double const Value)
{
	if (std::isnan(Value))
	{
		return "nan";
	}
	if (dump_folder() != nullptr || std::abs(Value) >= 1e15)
	{
		return std::format("{}", Value);
	}
	auto text{std::format("{:.6f}", Value)};
	text.erase(text.find_last_not_of('0') + 1);
	if (text.back() == '.')
	{
		text.pop_back();
	}
	return text == "-0" ? "0" : text;
}

bool test::dumping()
{
	return dump_folder() != nullptr;
}

int test::runs(int const Kept, int const Dumped)
{
	return dumping() ? Dumped : Kept;
}

void test::check_golden_text(std::string_view const Name, std::string const &Text)
{
	if (auto const *folder{dump_folder()}; folder != nullptr)
	{
		std::ofstream{std::filesystem::path{folder} / std::format("{}.txt", Name), std::ios::binary | std::ios::trunc} << Text;
		return;
	}
	auto const path{std::filesystem::path{EU07_WORLD_TESTS_DATA} / std::format("{}.txt", Name)};
	if (std::getenv("EU07_WORLD_TESTS_UPDATE") != nullptr)
	{
		std::ofstream{path, std::ios::binary | std::ios::trunc} << Text;
	}
	std::stringstream content;
	content << std::ifstream{path, std::ios::binary}.rdbuf();
	auto const kept{lines(content.str())};
	auto const now{lines(Text)};
	CHECK_FALSE(now.empty());
	CHECK(kept.size() == now.size());
	auto const [keptline, nowline]{std::ranges::mismatch(kept, now, same_line)};
	if (keptline != kept.end() && nowline != now.end())
	{
		FAIL_CHECK(std::format("{}.txt, line {}\nkept: {}\nnow:  {}", Name, std::distance(kept.begin(), keptline) + 1, *keptline, *nowline));
	}
}
