/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/unreferrednames.h"

#include <algorithm>
#include <cctype>

namespace unreferred_names {

namespace {

bool separator(char const Character) {
	return std::string_view{" \t\r\n;,|\"'()[]{}:="}.find(Character) != std::string_view::npos;
}

// hands each word of the text to Word
template <typename Word_> void forEachWord(std::string_view const Text, Word_ const &Word) {
	std::size_t start{0};
	while (start < Text.size()) {
		auto end{start};
		while (end < Text.size() && false == separator(Text[end]))
			++end;
		if (end > start)
			Word(Text.substr(start, end - start));
		start = end + 1;
	}
}

} // namespace

void CountWords(std::string_view const Text, std::unordered_map<std::string_view, std::size_t> &Counts) {
	std::string lowered;
	forEachWord(Text, [&Counts, &lowered](std::string_view const Word) {
		lowered.assign(Word);
		std::ranges::transform(lowered, lowered.begin(), [](unsigned char const Character) { return static_cast<char>(std::tolower(Character)); });
		if (auto const found{Counts.find(lowered)}; found != Counts.end())
			++found->second;
	});
}

void ScriptNames::Add(std::string_view const Text) {
	forEachWord(Text, [this](std::string_view const Word) { words.emplace(Word); });
	auto start{Text.find_first_of("\"'")};
	while (start != std::string_view::npos) {
		auto const end{Text.find(Text[start], start + 1)};
		if (end == std::string_view::npos)
			return;
		if (end - start > 2) {
			literals.emplace(Text.substr(start + 1, end - start - 1));
			lengths.insert(end - start - 1);
		}
		start = Text.find_first_of("\"'", end + 1);
	}
}

bool ScriptNames::Name(std::string_view const Name) const {
	if (words.contains(Name))
		return true;
	return std::ranges::any_of(lengths, [this, Name](std::size_t const Length) {
		return Length <= Name.size() && (literals.contains(Name.substr(0, Length)) || literals.contains(Name.substr(Name.size() - Length)));
	});
}

} // namespace unreferred_names
