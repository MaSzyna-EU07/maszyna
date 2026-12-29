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
#include <atomic>
#include <array>
#include <charconv>
#include <format>
#include <memory>
#include <system_error>
#include <utility>

#include "scene/scene.h"
#include "utilities/parser.h"
#include "world/Event.h"

namespace package_tool {

namespace {

// a word of a text, as the parser splits it (white space and ; between the words, comments left out, the text between quotes one
// word with the quotes taken away), in lower case; whether it is the first of its line
struct Word {
	std::string text;
	std::size_t begin{0};
	std::size_t end{0};
	bool lineStart{false};
};

// how a text ends, past its last word
struct TextEnd {
	// inside a block comment which isn't closed
	bool openComment{false};
	// inside a comment to the end of the line
	bool lineComment{false};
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

// the end of the word starting at the position, and its text: the parser glues what is between quotes into it, separators and
// comments too, and takes the quotes away
std::size_t wordEnd(std::string_view const text, std::size_t position, std::string &word) {
	while (position < text.size() && false == separator(text[position]) && pastComment(text, position) == position) {
		if (text[position] != '"') {
			word += lowerAscii(text[position++]);
			continue;
		}
		auto const closing{text.find('"', position + 1)};
		auto const end{closing == std::string_view::npos ? text.size() : closing};
		word += lowered(text.substr(position + 1, end - position - 1));
		position = closing == std::string_view::npos ? text.size() : closing + 1;
	}
	return position;
}

std::vector<Word> wordsOf(std::string_view const text, TextEnd *ending = nullptr) {
	std::vector<Word> words;
	TextEnd state;
	std::size_t position{0};
	auto lineStart{true};
	while (position < text.size()) {
		if (separator(text[position])) {
			lineStart = lineStart || text[position] == '\n';
			++position;
			continue;
		}
		if (auto const past{pastComment(text, position)}; past != position) {
			state.lineComment = text[position + 1] == '/' && past == text.size();
			state.openComment = text[position + 1] == '*' && text.find("*/", position + 2) == std::string_view::npos;
			position = past;
			continue;
		}
		state = {};
		std::string word;
		auto const begin{position};
		position = wordEnd(text, position, word);
		words.emplace_back(std::move(word), begin, position, lineStart);
		lineStart = false;
	}
	if (ending != nullptr)
		*ending = state;
	return words;
}

// whether the word is a number with a fraction (a coordinate, a length), which names nothing; a whole number may be a name
bool fraction(std::string_view const word) {
	double value{0.};
	auto const [end, error]{std::from_chars(word.data(), word.data() + word.size(), value)};
	return error == std::errc{} && end == word.data() + word.size() && word.find('.') != std::string_view::npos;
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

// the word as the text has it, without the quotes the parser takes away; none past the end of the words
std::string writtenAt(std::string_view const text, std::vector<Word> const &words, std::size_t const index) {
	if (index >= words.size())
		return {};
	std::string written{text.substr(words[index].begin, words[index].end - words[index].begin)};
	std::erase(written, '"');
	return written;
}

// the event statement starting at the word: its name and type, and its end past the word endevent. without its endevent it ends with
// the word ahead of the next statement starting a line (event, node), which isn't a part of it, or with the last word of the text.
// returns the index of the word after it
std::size_t readEvent(std::vector<Word> const &words, std::size_t const first, std::vector<EventStatement> &events) {
	auto &event{events.emplace_back(wordAt(words, first + 1), wordAt(words, first + 2), words[first].begin, words.back().end)};
	for (auto index{first + 1}; index < words.size(); ++index) {
		if (words[index].text == "endevent") {
			event.end = words[index].end;
			return index + 1;
		}
		if (words[index].lineStart && (words[index].text == "event" || words[index].text == "node")) {
			event.end = words[index - 1].end;
			return index;
		}
	}
	return words.size();
}

std::size_t readNode(std::vector<Word> const &words, std::size_t const first, std::vector<NodeMention> &nodes) {
	auto &node{nodes.emplace_back(wordAt(words, first + 3), wordAt(words, first + 4), std::vector<std::string>{})};
	auto index{first + 1};
	for (; index < words.size() && false == startsStatement(words[index].text); ++index) {
		if (false == fraction(words[index].text))
			node.words.push_back(words[index].text);
	}
	return index;
}

// an include directive: its file, and its parameters up to the word end, which may name events of the package
std::size_t readInclude(std::vector<Word> const &words, std::size_t const first, std::vector<NodeMention> &nodes) {
	auto &include{nodes.emplace_back(wordAt(words, first + 1), "include", std::vector<std::string>{}, true)};
	auto index{first + 2};
	for (; index < words.size() && words[index].text != "end" && false == startsStatement(words[index].text); ++index) {
		if (false == fraction(words[index].text))
			include.words.push_back(words[index].text);
	}
	return index;
}

// keeps the lines the log gets while it lives, those of the thread it was made by: a statement is read then
class LogCapture {
public:
	LogCapture() { current = this; }
	~LogCapture() { current = nullptr; }
	LogCapture(LogCapture const &) = delete;
	LogCapture &operator=(LogCapture const &) = delete;
	std::vector<std::pair<bool, std::string>> const &Lines() const { return m_lines; }
	// a line logged by the thread, kept when it has a capture
	static void Note(std::string_view const line, bool const error) {
		if (current != nullptr)
			current->m_lines.emplace_back(error, std::string{line});
	}

private:
	static thread_local LogCapture *current;
	std::vector<std::pair<bool, std::string>> m_lines;
};
thread_local LogCapture *LogCapture::current{nullptr};

// the refusal of a text which isn't one event statement alone, empty for one
std::string refusalOfShape(std::string_view const statement) {
	std::vector<EventStatement> events;
	std::vector<NodeMention> nodes;
	ScanText(statement, events, nodes);
	if (events.size() != 1 || false == nodes.empty())
		return "the text has to be one event statement, event <name> <type> ... endevent";
	TextEnd ending;
	auto const words{wordsOf(statement, &ending)};
	if (words.front().text != "event")
		return "the text has to start with the keyword event";
	if (words.back().text != "endevent")
		return "the statement has to end with endevent, with nothing after it";
	if (ending.openComment)
		return "a comment after endevent isn't closed (*/), and would take in what follows the statement";
	return {};
}

} // namespace

void NoteLogLine(std::string_view const line, bool const error) {
	LogCapture::Note(line, error);
}

void ScanText(std::string_view const text, std::vector<EventStatement> &events, std::vector<NodeMention> &nodes) {
	auto const words{wordsOf(text)};
	std::size_t index{0};
	while (index < words.size()) {
		auto const first{index};
		if (words[first].text == "event") {
			index = readEvent(words, first, events);
			events.back().written = writtenAt(text, words, first + 1);
		}
		else if (words[first].text == "node") {
			index = readNode(words, first, nodes);
			nodes.back().written = writtenAt(text, words, first + 3);
		}
		else if (words[first].text == "include") {
			index = readInclude(words, first, nodes);
			nodes.back().written = writtenAt(text, words, first + 1);
		}
		else
			++index;
	}
}

std::size_t WordEnd(std::string_view const text, std::size_t const begin, std::size_t const end) {
	auto const token{text.substr(begin, end - begin)};
	if (token.starts_with('"')) {
		// a quoted word ends at its closing quote
		auto const close{token.find('"', 1)};
		return close == std::string_view::npos ? end : begin + close + 1;
	}
	auto own{token.size()};
	for (auto const opening : {std::string_view{"//"}, std::string_view{"/*"}})
		own = std::min(own, token.find(opening));
	return begin + std::min(own, token.find_first_of(" \t\r\n;"));
}

bool EndsInLineComment(std::string_view const text) {
	TextEnd ending;
	static_cast<void>(wordsOf(text, &ending));
	return ending.lineComment;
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
	auto ended{true};
	if (event != nullptr) {
		event->deserialize(parser, scratchpad);
		check.name = event->name();
		event->collect_names(check.names);
		// a value missing: the parser took endevent for it, and in the scenery reads on into what follows the statement
		ended = parser.peek() == "endevent";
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
	if (false == ended && check.refusal.empty())
		check.refusal = "a value is missing: the parser takes endevent for it, and reads on past the statement";
	return check;
}

std::uint64_t NextSerial() {
	static std::atomic<std::uint64_t> last{0};
	return ++last;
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
			callers.emplace_back(std::format("event {}", entry.statement.type), entry.statement.written, entry.source);
	}
	for (auto const &[source, node] : m_nodes) {
		if (node.name == wanted || std::ranges::find(node.words, wanted) == node.words.end())
			continue;
		callers.emplace_back(node.include ? std::string{"include"} : std::format("node {}", node.type), node.written, source);
	}
	return callers;
}

bool EventIndex::Knows(std::string_view const name) const {
	return std::ranges::any_of(m_events, [name](EventEntry const &entry) { return entry.statement.name == name; })
	       || std::ranges::any_of(m_nodes, [name](std::pair<std::size_t, NodeMention> const &node) { return false == node.second.include && node.second.name == name; });
}

std::string EventIndex::KindOf(std::string_view const name) const {
	if (std::ranges::any_of(m_events, [name](EventEntry const &entry) { return entry.statement.name == name; }))
		return "event";
	auto const node{std::ranges::find_if(m_nodes, [name](std::pair<std::size_t, NodeMention> const &mention) { return false == mention.second.include && mention.second.name == name; })};
	return node == m_nodes.end() ? std::string{} : node->second.type;
}

bool EventIndex::NodeSource(std::string_view const name, std::size_t &source) const {
	auto const node{std::ranges::find_if(m_nodes, [name](std::pair<std::size_t, NodeMention> const &mention) { return false == mention.second.include && mention.second.name == name; })};
	if (node == m_nodes.end())
		return false;
	source = node->first;
	return true;
}

} // namespace package_tool
