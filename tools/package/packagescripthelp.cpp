/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "tools/package/packagescripthelp.h"

#include <algorithm>
#include <array>
#include <format>
#include <set>
#include <utility>

namespace package_tool {

namespace {

using world_source_record::Lowered;

constexpr std::size_t mostWords{200};

// the kinds of what a name can be checked against: the others are there by their names alone, or are files
bool isChecked(std::string_view const refers) {
	static constexpr std::array<std::string_view, 5> kinds{"event", "memory cell", "track", "model", "power source"};
	return std::ranges::find(kinds, refers) != kinds.end();
}

std::string_view unquoted(std::string_view word) {
	if (word.size() > 1 && word.front() == '"' && word.back() == '"')
		word = word.substr(1, word.size() - 2);
	return word;
}

// the words of a list of the types, apart by spaces
void addList(std::string_view list, std::set<std::string, std::less<>> &words) {
	while (false == list.empty()) {
		auto const end{std::min(list.find(' '), list.size())};
		if (end > 0)
			words.emplace(list.substr(0, end));
		list.remove_prefix(std::min(end + 1, list.size()));
	}
}

// the keywords of the statements, or the kinds of the nodes
std::set<std::string, std::less<>> const &typeWords(bool const nodes) {
	static auto const read{[](bool const ofNodes) {
		std::set<std::string, std::less<>> words;
		for (auto const *const type : world_source_record::Types()) {
			if (ofNodes)
				addList(type->node, words);
			else if (type->node.empty())
				addList(type->keyword, words);
		}
		if (false == ofNodes)
			words.insert({"node", "include"});
		return words;
	}};
	static auto const ofNodes{read(true)};
	static auto const ofStatements{read(false)};
	return nodes ? ofNodes : ofStatements;
}

// how well the word goes with what is written: 0 where it begins so, 1 where it holds it, 2 where it doesn't
int fit(std::string_view const word, std::string_view const written) {
	if (written.empty())
		return 0;
	auto const place{Lowered(word).find(written)};
	if (place == std::string::npos)
		return 2;
	return place == 0 ? 0 : 1;
}

template <typename Words_> void addFitting(Words_ const &from, std::string const &written, std::string const &detail, std::vector<Completion> &words) {
	for (auto const wanted : {0, 1}) {
		for (auto const &word : from) {
			if (fit(word, written) == wanted)
				words.emplace_back(std::string{word}, detail);
		}
	}
}

// the place in a statement: the part, and the number the word there has or would have
struct Place {
	ScriptPart const *part{nullptr};
	std::size_t word{0};
	std::size_t begin{0};
	std::size_t end{0};
};
Place placeOf(Script const &script, std::size_t const at) {
	Place place{nullptr, 0, at, at};
	auto const &parts{script.Parts()};
	if (parts.empty())
		return place;
	auto index{script.PartAt(at)};
	auto const *part{&parts[index]};
	for (std::size_t word = 0; word < part->words.size(); ++word) {
		auto const begin{part->begin + part->words[word].begin};
		auto const end{part->begin + part->words[word].end};
		if (at >= begin && at <= end)
			return {part, word, begin, end};
		if (at < begin) {
			if (word > 0)
				return {part, word, at, at};
			break;
		}
	}
	// ahead of the statement: the one before goes on here where it has no end yet
	if (part->words.empty() || at < part->begin + part->words.front().begin) {
		if (index == 0 || parts[index - 1].shape == ScriptShape::whole || parts[index - 1].shape == ScriptShape::loose)
			return place;
		part = &parts[index - 1];
	}
	place.part = part;
	place.word = part->words.size();
	return place;
}

} // namespace

std::unordered_map<std::string, std::vector<std::size_t>> const &ScriptHelp::own(Script const &script) const {
	if (m_ownOf == script.Revision())
		return m_own;
	m_ownOf = script.Revision();
	m_own.clear();
	auto const add{[this, &script](ScriptPart const &part, std::size_t const word) {
		if (word >= part.words.size())
			return;
		if (auto name{Lowered(unquoted(script.Word(part, word)))}; name != "none")
			m_own[std::move(name)].push_back(part.begin + part.words[word].begin);
	}};
	for (auto const &part : script.Parts()) {
		if (part.words.empty())
			continue;
		auto const keyword{Lowered(script.Word(part, 0))};
		if (keyword == "event" || keyword == "isolated")
			add(part, 1);
		else if (keyword == "node")
			add(part, 3);
	}
	return m_own;
}

std::string ScriptHelp::NameAt(Script const &script, std::size_t const at) const {
	auto const place{placeOf(script, at)};
	if (place.part == nullptr || place.word == 0 || place.begin == place.end || place.word >= place.part->words.size())
		return {};
	std::string const name{unquoted(script.Word(*place.part, place.word))};
	return IsNumber(name) || Lowered(name) == "none" || Lowered(name) == place.part->endWord ? std::string{} : name;
}

std::optional<std::size_t> ScriptHelp::DefinedAt(Script const &script, std::string_view const name) const {
	auto const &names{own(script)};
	auto const found{names.find(Lowered(name))};
	return found == names.end() ? std::nullopt : std::optional{found->second.front()};
}

std::vector<std::size_t> ScriptHelp::UsedAt(Script const &script, std::string_view const name) const {
	std::vector<std::size_t> places;
	auto const wanted{Lowered(name)};
	for (auto const &part : script.Parts()) {
		for (auto const &reference : part.references) {
			if (Lowered(unquoted(script.Word(part, reference.word))) == wanted)
				places.push_back(part.begin + part.words[reference.word].begin);
		}
	}
	return places;
}

void ScriptHelp::addUnknown(Script const &script, std::vector<ScriptProblem> &problems) const {
	auto const &names{own(script)};
	for (auto const &part : script.Parts()) {
		for (auto const &[word, refers] : part.references) {
			auto const written{unquoted(script.Word(part, word))};
			auto const lower{Lowered(written)};
			// the cells the game keeps itself have names of their own
			if (false == isChecked(refers) || lower.find("(p") != std::string::npos || lower.starts_with("__simulation.") || names.contains(lower) || m_names->Find(lower) != nullptr || (m_package && m_package(lower)))
				continue;
			problems.emplace_back(Severity::warning, part.begin + part.words[word].begin, part.begin + part.words[word].end, std::format("nothing is called \"{}\" in the scenarios which use this file", written));
		}
	}
}

std::vector<ScriptProblem> ScriptHelp::NameProblems(Script const &script) const {
	std::vector<ScriptProblem> problems;
	auto const &names{own(script)};
	// two events of one name, unless the scenarios join them; an event and a memory cell of one name are two things
	auto const joined{m_names != nullptr && m_names->JoinsEvents()};
	auto const isEvent{[&script](std::size_t const place) { return Lowered(script.Word(script.Parts()[script.PartAt(place)], 0)) == "event"; }};
	for (auto const &[name, places] : names) {
		std::optional<std::size_t> first;
		for (auto const place : places) {
			if (joined || false == isEvent(place))
				continue;
			if (false == first.has_value()) {
				first = place;
				continue;
			}
			auto const written{unquoted(script.Word(script.Parts()[script.PartAt(place)], 1))};
			problems.emplace_back(Severity::note, place, place + written.size(), std::format("an event \"{}\" is there already, in line {}", written, script.LineOf(*first) + 1));
		}
	}
	// a file which couldn't be read may define any name
	if (m_names != nullptr && false == m_names->Incomplete() && false == m_names->Scenarios().empty())
		addUnknown(script, problems);
	std::ranges::sort(problems, {}, &ScriptProblem::begin);
	return problems;
}

void ScriptHelp::addNames(Script const &script, std::string const &written, std::vector<Completion> &words) const {
	for (auto const wanted : {0, 1}) {
		std::vector<Completion> found;
		for (auto const &[lower, places] : own(script)) {
			if (fit(lower, written) != wanted)
				continue;
			auto const &part{script.Parts()[script.PartAt(places.front())]};
			auto const isNode{Lowered(script.Word(part, 0)) == "node"};
			found.emplace_back(std::string{unquoted(script.Word(part, isNode ? 3 : 1))}, Lowered(script.Word(part, isNode ? 4 : 0)));
		}
		std::ranges::sort(found, {}, &Completion::text);
		std::ranges::move(found, std::back_inserter(words));
		if (m_names == nullptr || words.size() >= mostWords)
			continue;
		found.clear();
		for (auto const &[lower, name] : m_names->All()) {
			if (fit(lower, written) == wanted && false == own(script).contains(lower))
				found.emplace_back(name.name, std::format("{}  {}", name.places.front().kind, name.places.front().file));
		}
		std::ranges::sort(found, {}, &Completion::text);
		std::ranges::move(found, std::back_inserter(words));
	}
}

Completions ScriptHelp::Complete(Script const &script, std::size_t const at) const {
	auto const place{placeOf(script, at)};
	Completions result{place.begin, place.end, {}};
	auto const written{Lowered(std::string_view{script.Text()}.substr(place.begin, at - place.begin))};
	auto const keyword{place.part == nullptr || place.part->words.empty() ? std::string{} : Lowered(script.Word(*place.part, 0))};
	if (place.part == nullptr || place.word == 0 || place.part->shape == ScriptShape::loose)
		addFitting(typeWords(false), written, "keyword", result.words);
	else if (keyword == "event" && place.word == 2)
		addFitting(EventTypes(), written, "type of event", result.words);
	else if (keyword == "node" && place.word == 4)
		addFitting(typeWords(true), written, "kind of object", result.words);
	else if ((keyword == "event" && place.word == 1) || (keyword == "node" && place.word < 4))
		return result;
	else {
		// the end word of a statement without one, which may be what comes next
		if (place.part->shape == ScriptShape::noEnd && fit(place.part->endWord, written) == 0)
			result.words.emplace_back(place.part->endWord, "end of the entry");
		if (keyword == "event") {
			static constexpr std::array<std::string_view, 9> options{"condition", "else", "memcompare", "memcompareex", "none", "probability", "randomdelay", "trackfree", "trackoccupied"};
			if (false == written.empty())
				addFitting(options, written, "keyword", result.words);
		}
		addNames(script, written, result.words);
	}
	// what is written already isn't proposed for itself alone
	if (result.words.size() == 1 && Lowered(result.words.front().text) == written)
		result.words.clear();
	if (result.words.size() > mostWords)
		result.words.resize(mostWords);
	return result;
}

} // namespace package_tool
