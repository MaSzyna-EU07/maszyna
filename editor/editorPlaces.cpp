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
#include <charconv>
#include <cmath>
#include <compare>
#include <fstream>
#include <utility>

namespace editor_places
{

namespace
{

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

// how well a name matches the query, the smaller the better
struct match
{
	int kind; // 0: the name is the query, 1: it starts with it, 2: a word of it does, 3: the query is inside a word
	int village; // 0: a town, 1: a village
	std::size_t length;
	std::size_t index;

	auto operator<=>(match const &) const = default;
};

std::optional<match> matched(std::string const &Name, std::string const &Query, bool const Town, std::size_t const Index)
{
	auto at{Name.find(Query)};
	if (at == std::string::npos)
		return std::nullopt;
	int kind{3};
	if (Name == Query)
		kind = 0;
	else if (at == 0)
		kind = 1;
	else
	{
		// a word of the name the query starts counts, though the query is found inside another word before it ("gor" in
		// "podgorze gorne")
		while (at != std::string::npos && Name[at - 1] != ' ')
			at = Name.find(Query, at + 1);
		if (at != std::string::npos)
			kind = 2;
	}
	return match{kind, Town ? 0 : 1, Name.size(), Index};
}

// the fields of a line of the file, apart by tabs
std::vector<std::string_view> fields(std::string_view Line)
{
	std::vector<std::string_view> result;
	while (true)
	{
		auto const tab{Line.find('\t')};
		result.push_back(Line.substr(0, tab));
		if (tab == std::string_view::npos)
			return result;
		Line.remove_prefix(tab + 1);
	}
}

std::optional<std::int32_t> whole(std::string_view const Text)
{
	std::int32_t value{0};
	auto const [end, error]{std::from_chars(Text.data(), Text.data() + Text.size(), value)};
	if (error != std::errc{} || end != Text.data() + Text.size())
		return std::nullopt;
	return value;
}

// the place of a line, none if it isn't one
std::optional<place> parsed(std::string_view Line)
{
	if (false == Line.empty() && Line.back() == '\r')
		Line.remove_suffix(1);
	if (Line.empty() || Line.front() == '#')
		return std::nullopt;
	auto const parts{fields(Line)};
	if (parts.size() != 5 || parts[0].empty() || (parts[4] != "0" && parts[4] != "1"))
		return std::nullopt;
	auto const latitude{whole(parts[2])};
	auto const longitude{whole(parts[3])};
	if (false == latitude.has_value() || false == longitude.has_value())
		return std::nullopt;
	place result{std::string{parts[0]}, std::string{parts[1]}, *latitude, *longitude, parts[4] == "1"};
	if (false == degrees(result).has_value())
		return std::nullopt;
	return result;
}

} // namespace

std::vector<place> read(std::istream &Input)
{
	std::vector<place> result;
	std::string line;
	while (std::getline(Input, line))
	{
		if (auto entry{parsed(line)})
			result.push_back(std::move(*entry));
	}
	return result;
}

table::table(std::vector<place> Places) : m_places{std::move(Places)}
{
	m_folded.reserve(m_places.size());
	for (auto const &entry : m_places)
		m_folded.push_back(folded(entry.name));
}

table const &game()
{
	static table const places{[] {
		std::ifstream input{std::string{file}, std::ios::binary};
		return table{input.is_open() ? read(input) : std::vector<place>{}};
	}()};
	return places;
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

std::vector<std::size_t> table::find(std::string_view const Query, std::size_t const Most) const
{
	std::vector<std::size_t> result;
	auto const query{folded(Query)};
	// a single letter would match most of the country
	if (Most == 0 || query.size() < 2)
		return result;
	std::vector<match> matches;
	for (std::size_t i = 0; i < m_folded.size(); ++i)
	{
		if (auto const found{matched(m_folded[i], query, m_places[i].town, i)})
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
