/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "tools/package/packageevents.h"

#include <algorithm>
#include <array>
#include <format>
#include <memory>
#include <utility>

#include "scene/scene.h"
#include "utilities/parser.h"
#include "world/Event.h"

namespace package_tool {

namespace {

// a word of a text, as the parser splits it (white space and ; between the words, comments left out), in lower case
struct Word {
	std::string text;
	std::size_t begin{0};
	std::size_t end{0};
};

bool separator(char const letter) {
	return letter == ' ' || letter == '\t' || letter == '\n' || letter == '\r' || letter == ';';
}

// the parser lowers the letters of ASCII only, so a name of Windows-1250 compares as it reads it
char lowerAscii(char const letter) {
	return letter >= 'A' && letter <= 'Z' ? static_cast<char>(letter - 'A' + 'a') : letter;
}

std::string lowered(std::string_view const text) {
	std::string result(text);
	std::ranges::transform(result, result.begin(), lowerAscii);
	return result;
}

// the position past the comment starting at the position, the position itself if none starts there
std::size_t pastComment(std::string_view const text, std::size_t const position) {
	if (text.substr(position, 2) == "//") {
		auto const end{text.find('\n', position)};
		return end == std::string_view::npos ? text.size() : end;
	}
	if (text.substr(position, 2) == "/*") {
		auto const end{text.find("*/", position + 2)};
		return end == std::string_view::npos ? text.size() : end + 2;
	}
	return position;
}

std::vector<Word> wordsOf(std::string_view const text) {
	std::vector<Word> words;
	std::size_t position{0};
	while (position < text.size()) {
		if (separator(text[position])) {
			++position;
			continue;
		}
		if (auto const past{pastComment(text, position)}; past != position) {
			position = past;
			continue;
		}
		auto const begin{position};
		while (position < text.size() && false == separator(text[position]) && pastComment(text, position) == position)
			++position;
		words.emplace_back(lowered(text.substr(begin, position - begin)), begin, position);
	}
	return words;
}

// the keywords which start a statement of the scenery, and so end the words of a node ahead of them
bool startsStatement(std::string_view const word) {
	constexpr std::array keywords{"node",    "event",    "include", "origin",   "endorigin", "rotate", "trainset", "endtrainset", "group",
	                              "endgroup", "lua",      "firstinit", "scale", "endscale",  "config", "time",     "atmo",        "sky",
	                              "light",   "camera",   "test",    "description"};
	return std::ranges::any_of(keywords, [word](char const *keyword) { return word == keyword; });
}

// the text of the word, none past the end of the words
std::string wordAt(std::vector<Word> const &words, std::size_t const index) {
	return index < words.size() ? words[index].text : std::string{};
}

// the event statement starting at the word: its name and type, and its end past the word endevent (the end of the text without one).
// returns the index of the word after it
std::size_t readEvent(std::vector<Word> const &words, std::size_t const first, std::size_t const textSize, std::vector<EventStatement> &events) {
	auto &event{events.emplace_back(wordAt(words, first + 1), wordAt(words, first + 2), words[first].begin, textSize)};
	for (auto index{first + 1}; index < words.size(); ++index) {
		if (words[index].text == "endevent") {
			event.end = words[index].end;
			return index + 1;
		}
	}
	return words.size();
}

std::size_t readNode(std::vector<Word> const &words, std::size_t const first, std::vector<NodeMention> &nodes) {
	auto &node{nodes.emplace_back(wordAt(words, first + 3), wordAt(words, first + 4), std::vector<std::string>{})};
	auto index{first + 1};
	for (; index < words.size() && false == startsStatement(words[index].text); ++index)
		node.words.push_back(words[index].text);
	return index;
}

// the lines the log gets while a statement is read, kept by the thread reading it
thread_local std::vector<std::pair<bool, std::string>> *loggedLines{nullptr};

// keeps the lines logged while it lives
class LogCapture {
public:
	LogCapture() { loggedLines = &m_lines; }
	~LogCapture() { loggedLines = nullptr; }
	LogCapture(LogCapture const &) = delete;
	LogCapture &operator=(LogCapture const &) = delete;
	std::vector<std::pair<bool, std::string>> const &Lines() const { return m_lines; }

private:
	std::vector<std::pair<bool, std::string>> m_lines;
};

// the refusal of a text which isn't one event statement alone, empty for one
std::string refusalOfShape(std::string_view const statement) {
	std::vector<EventStatement> events;
	std::vector<NodeMention> nodes;
	ScanText(statement, events, nodes);
	if (events.size() != 1 || false == nodes.empty())
		return "the text has to be one event statement, event <name> <type> ... endevent";
	auto const words{wordsOf(statement)};
	if (words.front().text != "event")
		return "the text has to start with the keyword event";
	if (words.back().text != "endevent")
		return "the statement has to end with endevent, with nothing after it";
	return {};
}

} // namespace

void NoteLogLine(std::string_view const line, bool const error) {
	if (loggedLines != nullptr)
		loggedLines->emplace_back(error, std::string{line});
}

void ScanText(std::string_view const text, std::vector<EventStatement> &events, std::vector<NodeMention> &nodes) {
	auto const words{wordsOf(text)};
	std::size_t index{0};
	while (index < words.size()) {
		if (words[index].text == "event")
			index = readEvent(words, index, text.size(), events);
		else if (words[index].text == "node")
			index = readNode(words, index, nodes);
		else
			++index;
	}
}

EventCheck CheckEvent(std::string_view const statement) {
	EventCheck check;
	check.refusal = refusalOfShape(statement);
	if (false == check.refusal.empty())
		return check;
	LogCapture capture;
	cParser parser{std::string{statement}, cParser::buffer_TEXT};
	parser.getTokens();
	std::string keyword;
	parser >> keyword;
	scene::scratch_data scratchpad;
	std::unique_ptr<basic_event> const event{make_event(parser, scratchpad)};
	if (event != nullptr) {
		event->deserialize(parser, scratchpad);
		check.name = event->name();
		event->collect_names(check.names);
	}
	std::vector<EventStatement> events;
	std::vector<NodeMention> nodes;
	ScanText(statement, events, nodes);
	check.type = events.front().type;
	for (auto const &[error, line] : capture.Lines()) {
		if (error && check.refusal.empty())
			check.refusal = line;
		else
			check.notes.push_back(line);
	}
	if (event == nullptr && check.refusal.empty())
		check.refusal = std::format("the type \"{}\" isn't one of the events of the game", check.type);
	return check;
}

EventIndex::EventIndex(std::vector<EventSource> const &sources) {
	for (auto const &source : sources) {
		std::vector<EventStatement> events;
		std::vector<NodeMention> nodes;
		ScanText(source.text, events, nodes);
		for (auto &event : events) {
			auto check{CheckEvent(source.text.substr(event.begin, event.end - event.begin))};
			m_events.emplace_back(source.place, std::move(event), std::move(check));
		}
		for (auto &node : nodes)
			m_nodes.emplace_back(source.place, std::move(node));
	}
}

std::vector<std::size_t> EventIndex::Filter(std::string_view const text) const {
	auto const wanted{lowered(text)};
	std::vector<std::size_t> result;
	for (std::size_t index = 0; index < m_events.size(); ++index) {
		auto const &entry{m_events[index]};
		auto const holds{[&wanted](std::string_view const name) { return name.find(wanted) != std::string_view::npos; }};
		if (holds(entry.statement.name) || holds(entry.statement.type) || std::ranges::any_of(entry.check.names, holds))
			result.push_back(index);
	}
	return result;
}

std::vector<EventCaller> EventIndex::Callers(std::string_view const name) const {
	auto const wanted{lowered(name)};
	std::vector<EventCaller> callers;
	for (auto const &entry : m_events) {
		if (entry.check.refusal.empty() && std::ranges::find(entry.check.names, wanted) != entry.check.names.end())
			callers.emplace_back(std::format("event {}", entry.statement.type), entry.statement.name, entry.source);
	}
	for (auto const &[source, node] : m_nodes) {
		if (node.name != wanted && std::ranges::find(node.words, wanted) != node.words.end())
			callers.emplace_back(std::format("node {}", node.type), node.name, source);
	}
	return callers;
}

bool EventIndex::Knows(std::string_view const name) const {
	return std::ranges::any_of(m_events, [name](EventEntry const &entry) { return entry.statement.name == name; })
	       || std::ranges::any_of(m_nodes, [name](std::pair<std::size_t, NodeMention> const &node) { return node.second.name == name; });
}

bool EventIndex::NodeSource(std::string_view const name, std::size_t &source) const {
	auto const node{std::ranges::find_if(m_nodes, [name](std::pair<std::size_t, NodeMention> const &mention) { return mention.second.name == name; })};
	if (node == m_nodes.end())
		return false;
	source = node->first;
	return true;
}

} // namespace package_tool
