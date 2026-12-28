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
#include <array>
#include <cctype>
#include <format>
#include <string>
#include <utility>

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

namespace {

// the next word of a scenery from At on, in lower case, as the parser splits them: by white space, ';' and ',', one in quotes whole, the
// comments left out; empty at the end of the text
std::string nextWord(std::string_view const text, std::size_t &at) {
	constexpr std::string_view blank{" \t\r\n;,"};
	while ((at = text.find_first_not_of(blank, at)) != std::string_view::npos) {
		auto const rest{text.substr(at)};
		if (rest.starts_with("//"))
			at = text.find('\n', at);
		else if (rest.starts_with("/*"))
			at = text.find("*/", at + 2) == std::string_view::npos ? std::string_view::npos : text.find("*/", at + 2) + 2;
		else
			break;
	}
	if (at == std::string_view::npos)
		return {};
	auto const quoted{text[at] == '"'};
	auto const start{quoted ? at + 1 : at};
	auto const end{std::min(quoted ? text.find('"', start) : text.find_first_of(blank, start), text.size())};
	at = quoted && end < text.size() ? end + 1 : end;
	std::string word{text.substr(start, end - start)};
	std::ranges::transform(word, word.begin(), [](unsigned char const character) { return static_cast<char>(std::tolower(character)); });
	return word;
}

} // namespace

bool AnyModel(std::string_view const Text, std::function<bool(std::string_view)> const &Test) {
	// the four words ahead: node, its ranges and its name
	std::array<std::string, 4> ahead;
	std::size_t at{0};
	while (at < Text.size()) {
		auto word{nextWord(Text, at)};
		if (word == "model" && ahead.front() == "node" && ahead.back() != "none" && Test(ahead.back()))
			return true;
		std::ranges::rotate(ahead, ahead.begin() + 1);
		ahead.back() = std::move(word);
	}
	return false;
}

namespace {

// where the comment of Lua at Start ends: a long one (--[[ or --[==[) at its closing brackets, another at the end of its line
std::size_t commentEnd(std::string_view const Text, std::size_t const Start) {
	auto const after{Start + 2};
	if (after < Text.size() && Text[after] == '[') {
		auto const level{Text.find_first_not_of('=', after + 1)};
		if (level != std::string_view::npos && Text[level] == '[') {
			auto const close{std::format("]{}]", std::string(level - after - 1, '='))};
			auto const end{Text.find(close, level + 1)};
			return end == std::string_view::npos ? Text.size() : end + close.size();
		}
	}
	auto const end{Text.find('\n', after)};
	return end == std::string_view::npos ? Text.size() : end;
}

// where the literal of Lua opened at Start by its quote ends: at the same quote not escaped, or at the end of its line, where it is left
// unclosed (none)
std::size_t literalEnd(std::string_view const Text, std::size_t const Start) {
	auto end{Start + 1};
	while (end < Text.size() && Text[end] != Text[Start] && Text[end] != '\n')
		end += Text[end] == '\\' ? 2 : 1;
	return end < Text.size() && Text[end] == Text[Start] ? end : std::string_view::npos;
}

} // namespace

void ScriptNames::addSkinned(std::string_view const Text) {
	constexpr std::string_view function{"model_settexture_n"};
	constexpr std::string_view blank{" \t\r\n"};
	for (auto at{Text.find(function)}; at != std::string_view::npos; at = Text.find(function, at + 1)) {
		auto const open{Text.find_first_not_of(blank, at + function.size())};
		auto const quote{open != std::string_view::npos && Text[open] == '(' ? Text.find_first_not_of(blank, open + 1) : std::string_view::npos};
		auto const end{quote != std::string_view::npos && (Text[quote] == '"' || Text[quote] == '\'') ? literalEnd(Text, quote) : std::string_view::npos};
		auto const after{end != std::string_view::npos ? Text.find_first_not_of(blank, end + 1) : std::string_view::npos};
		if (after != std::string_view::npos && Text[after] == ',')
			skinned.emplace(Text.substr(quote + 1, end - quote - 1));
		else
			skinsBuilt = true;
	}
}

void ScriptNames::Add(std::string_view const Text) {
	addSkinned(Text);
	forEachWord(Text, [this](std::string_view const Word) { words.emplace(Word); });
	auto start{Text.find_first_of("\"'-")};
	while (start != std::string_view::npos) {
		if (Text[start] == '-') {
			start = Text.substr(start).starts_with("--") ? Text.find_first_of("\"'-", commentEnd(Text, start)) : Text.find_first_of("\"'-", start + 1);
			continue;
		}
		auto const end{literalEnd(Text, start)};
		if (end == std::string_view::npos) {
			start = Text.find_first_of("\"'-", Text.find('\n', start));
			continue;
		}
		if (end - start > 2) {
			literals.emplace(Text.substr(start + 1, end - start - 1));
			lengths.insert(end - start - 1);
		}
		start = Text.find_first_of("\"'-", end + 1);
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
