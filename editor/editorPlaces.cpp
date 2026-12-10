/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorPlaces.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <compare>
#include <utility>

namespace editor_places
{

namespace
{

// the size is that of the file: more entries there don't compile, fewer would leave empty ones at the end, which the assertion
// below catches
constexpr std::array<place, 43989> kPlaces{{
#include "editor/editorPlaces.inc"
}};
static_assert(kPlaces.back().name != nullptr && kPlaces.back().where != nullptr, "editor/editorPlaces.inc holds fewer places than kPlaces");

// the box of Poland the degrees of a place must lie in, with a margin; the same as tools/places/make_places.py keeps
double constexpr kLatitudeLow{48.9};
double constexpr kLatitudeHigh{55.0};
double constexpr kLongitudeLow{14.0};
double constexpr kLongitudeHigh{24.2};

// the Polish letters and the letters they're found by
std::array<std::pair<std::string_view, char>, 18> const kMarked{{{"ą", 'a'}, {"ć", 'c'}, {"ę", 'e'}, {"ł", 'l'}, {"ń", 'n'}, {"ó", 'o'},
                                                                 {"ś", 's'}, {"ź", 'z'}, {"ż", 'z'}, {"Ą", 'a'}, {"Ć", 'c'}, {"Ę", 'e'},
                                                                 {"Ł", 'l'}, {"Ń", 'n'}, {"Ó", 'o'}, {"Ś", 's'}, {"Ź", 'z'}, {"Ż", 'z'}}};

bool is_space(char const Letter)
{
	// the hyphen counts as a space: "Boguszow Gorce" finds "Boguszów-Gorce"
	return Letter == ' ' || Letter == '\t' || Letter == '\n' || Letter == '\r' || Letter == '-';
}

// the folded names of every place, in the order of kPlaces, made the first time they're searched
std::vector<std::string> const &folded_names()
{
	static std::vector<std::string> const names{[] {
		std::vector<std::string> result;
		result.reserve(kPlaces.size());
		for (auto const &entry : kPlaces)
			result.push_back(folded(entry.name));
		return result;
	}()};
	return names;
}

// how well a name matches the query, the smaller the better
struct match
{
	int kind; // 0: the name is the query, 1: it starts with it, 2: a word of it does, 3: the query is inside a word
	int village; // 0: a town, 1: a village
	std::size_t length;
	std::size_t index;

	auto operator<=>(match const &) const = default;
};

std::optional<match> matched(std::string const &Name, std::string const &Query, std::size_t const Index)
{
	auto const at{Name.find(Query)};
	if (at == std::string::npos)
		return std::nullopt;
	int kind{3};
	if (Name == Query)
		kind = 0;
	else if (at == 0)
		kind = 1;
	else if (Name[at - 1] == ' ')
		kind = 2;
	return match{kind, kPlaces[Index].town ? 0 : 1, Name.size(), Index};
}

} // namespace

std::span<place const> all()
{
	return kPlaces;
}

std::string folded(std::string_view const Text)
{
	std::string result;
	result.reserve(Text.size());
	std::size_t at{0};
	while (at < Text.size())
	{
		if (is_space(Text[at]))
		{
			// one space for a run, none at the start
			if (false == result.empty() && result.back() != ' ')
				result += ' ';
			++at;
			continue;
		}
		if (auto const letter{static_cast<unsigned char>(Text[at])}; letter < 0x80)
		{
			result += (letter >= 'A' && letter <= 'Z') ? static_cast<char>(letter - 'A' + 'a') : static_cast<char>(letter);
			++at;
			continue;
		}
		auto const rest{Text.substr(at)};
		auto const found{std::ranges::find_if(kMarked, [&rest](auto const &Pair) { return rest.starts_with(Pair.first); })};
		if (found == kMarked.end())
		{
			result += Text[at];
			++at;
			continue;
		}
		result += found->second;
		at += found->first.size();
	}
	if (false == result.empty() && result.back() == ' ')
		result.pop_back();
	return result;
}

std::vector<std::size_t> find(std::string_view const Query, std::size_t const Most)
{
	std::vector<std::size_t> result;
	auto const query{folded(Query)};
	// a single letter would match most of the country
	if (Most == 0 || query.size() < 2)
		return result;
	auto const &names{folded_names()};
	std::vector<match> matches;
	for (std::size_t i = 0; i < names.size(); ++i)
	{
		if (auto const found{matched(names[i], query, i)})
			matches.push_back(*found);
	}
	auto const kept{std::min(Most, matches.size())};
	std::ranges::partial_sort(matches, matches.begin() + static_cast<std::ptrdiff_t>(kept));
	result.reserve(kept);
	for (std::size_t i = 0; i < kept; ++i)
		result.push_back(matches[i].index);
	return result;
}

std::optional<glm::dvec2> degrees(place const &Place)
{
	auto const latitude{static_cast<double>(Place.latitude) * 1e-4};
	auto const longitude{static_cast<double>(Place.longitude) * 1e-4};
	if (false == std::isfinite(latitude) || false == std::isfinite(longitude))
		return std::nullopt;
	if (latitude < kLatitudeLow || latitude > kLatitudeHigh || longitude < kLongitudeLow || longitude > kLongitudeHigh)
		return std::nullopt;
	return glm::dvec2{latitude, longitude};
}

} // namespace editor_places
