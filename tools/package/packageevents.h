/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "world/worldsourcerecord.h"

// the events of the texts of a package in eu07-package: each event statement (event ... endevent) found in the texts, read by the
// game's own parser of the events (make_event(), basic_event::deserialize()), what it refers to, and who names it. the texts are
// given as sources, the runs of a package now, so that the texts of another file (a scenario of the binary form) plug in the same way
namespace package_tool {

// a text the events are looked for in, by its place among the texts of the file
struct EventSource {
	std::size_t place{0};
	std::string_view text;
	// what the text is made of, in a package which keeps records: its records are taken as they are, not made of the text again
	std::vector<world_source_record::Piece> const *pieces{nullptr};
};

// an event statement of a text: its name and type as the parser reads them (lower case), and its bytes, from the keyword event to past
// endevent. one without its endevent ends ahead of the next statement starting a line (event, node), or with the text
struct EventStatement {
	std::string name;
	std::string type;
	std::size_t begin{0};
	std::size_t end{0};
	// its name as the text has it, the case of its letters kept
	std::string written{};
};

// a node of a text, and the words of its statement (lower case) but the numbers with a fraction, which name what it refers to; or an include
// directive (include true), its file as the name and its parameters as the words, which the templates of a package are
struct NodeMention {
	std::string name;
	std::string type;
	std::vector<std::string> words;
	bool include{false};
	// its name as the text has it, the case of its letters kept
	std::string written{};
};

// what the game's parser makes of an event statement
struct EventCheck {
	// why the statement isn't taken: not one event statement alone, a type the game doesn't know, an error the parser logs. empty if
	// it is taken
	std::string refusal;
	std::string name;
	std::string type;
	// the names it refers to, as written (lower case): its targets, the events a multiple sets off, the cell a copyvalues copies from
	std::vector<std::string> names;
	// what else the parser logged
	std::vector<std::string> notes;
};

// an event of the file: the source and the statement it is in, and what the parser makes of it
struct EventEntry {
	std::size_t source{0};
	EventStatement statement;
	EventCheck check;
};

// what names an event: an event (a multiple setting it off), or a node naming it among its words (a track, a launcher, a cell); its
// name as written
struct EventCaller {
	std::string kind;
	std::string name;
	std::size_t source{0};
};

// the event statements and the nodes of a text, in their order
void ScanText(std::string_view text, std::vector<EventStatement> &events, std::vector<NodeMention> &nodes);
// whether the text ends inside a comment to the end of the line (//), so that a text after it on the same line would be one with it
bool EndsInLineComment(std::string_view text);
// the end of the word the parser read from Begin to End in the text (cParser::TokenBegin(), TokenEnd()): before a comment glued to it
// (endevent// note), which the parser counts in the token with its line end, so that the comment stays with what follows
std::size_t WordEnd(std::string_view text, std::size_t begin, std::size_t end);

// the statement read by the game's parser, as the scenery loads it
EventCheck CheckEvent(std::string_view statement);

// the events and the nodes of the texts of a file
// a number no index made before has: what was looked up in one is kept as long as the index has the same
std::uint64_t NextSerial();

class EventIndex {
public:
	explicit EventIndex(std::vector<EventSource> const &sources);

	std::uint64_t Serial() const { return m_serial; }

	std::vector<EventEntry> const &Events() const { return m_events; }
	// the events whose name, type or a name they refer to holds the text (case aside); all for an empty one
	std::vector<std::size_t> Filter(std::string_view text) const;
	// what names the event
	std::vector<EventCaller> Callers(std::string_view name) const;
	// whether an event or a node of the file has the name (lower case)
	bool Knows(std::string_view name) const;
	// what has the name (lower case): "event", the type of the first node of it, empty for nothing
	std::string KindOf(std::string_view name) const;
	// the source of the first node of the name, none if no node has it
	bool NodeSource(std::string_view name, std::size_t &source) const;

private:
	std::vector<EventEntry> m_events;
	std::vector<std::pair<std::size_t, NodeMention>> m_nodes;
	std::uint64_t m_serial{NextSerial()};
};

// the lines logged while an event statement is read, which the stand-ins of the log of the program and of the tests hand on here
void NoteLogLine(std::string_view line, bool error);

} // namespace package_tool
