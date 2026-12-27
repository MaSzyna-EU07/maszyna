/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "world/worldsourcerecord.h"

// the statements of a scenery as a script, a text its author writes in: a file of events (.ctr), a map (.scm), a template (.inc), the
// run of a package, or the statement of one object. split into its statements as the game reads them, each checked by the game's own
// reading (world_source_record::Make()), what is wrong told at its place, with a proposal where it is clear. where the game reads on
// past a statement without its end word, the script takes the next statement for one of its own and tells what is missing. an edit
// reads again only what it touches
namespace package_tool {

enum class Severity : std::uint8_t {
	// the game doesn't read the statement, or reads it as its author didn't mean
	error,
	// the game reads it, passing over a word or taking it as another
	warning,
	// maybe right, or of no effect in the game: a name which isn't in this file, a broken letter of a comment
	note
};
// the text to put in place of the bytes from begin to end
struct ScriptFix {
	std::size_t begin{0};
	std::size_t end{0};
	std::string text;
};
struct ScriptProblem {
	Severity severity{Severity::error};
	std::size_t begin{0};
	std::size_t end{0};
	std::string message;
	std::optional<ScriptFix> fix{};
};

// the message without what it names: the same of all the problems of a kind
std::string KindOf(ScriptProblem const &problem);

// a word of the text, with its place from the start of its part
struct ScriptWord {
	std::uint32_t begin{0};
	std::uint32_t end{0};
};
// a word of a statement which names something else: an event it sets off, a cell it writes to
struct ScriptReference {
	std::uint32_t word{0};
	// what it names, as the schema of the record says ("event", "memory cell", "track", ...)
	std::string_view refers;
};
// how a statement ends, or doesn't
enum class ScriptShape : std::uint8_t {
	whole,
	// its end word is missing: it ends ahead of the next statement, or with the text
	noEnd,
	// a word which looks like its end word (endevent/), and the end word of another kind of statement (end for endmodel)
	misspeltEnd,
	otherEnd,
	// words which begin no statement, on one line
	loose,
	// rotate, origin and scale with fewer than three numbers
	noNumbers,
	// a node cut short in its head, and one of a kind the game doesn't know
	noHead,
	unknownNode
};
// a part of the text: what is ahead of a statement (white space and comments), and the statement. the parts follow one another over the
// whole text; the last one may have no statement
struct ScriptPart {
	std::size_t begin{0};
	std::size_t end{0};
	std::vector<ScriptWord> words;
	ScriptShape shape{ScriptShape::whole};
	// the end word its kind has
	std::string endWord;
	world_source_record::Type const *type{nullptr};
	// whether what follows reads the same from its end alone: not where something is glued to its last word
	bool apart{true};
	bool checked{false};
	// with places from the start of the part
	std::vector<ScriptProblem> problems;
	std::vector<ScriptReference> references;
};

// an edit of the text: what was in place of what, at the place
struct ScriptChange {
	std::size_t begin{0};
	std::string removed;
	std::string inserted;

	bool Empty() const { return removed.empty() && inserted.empty(); }
};

class Script {
public:
	void SetText(std::string text);
	std::string const &Text() const { return m_text; }
	// the text after an edit: what differs from the one before is found, and the parts it touches are read again
	ScriptChange Edit(std::string_view text);
	// the bytes from begin to end replaced
	void Replace(std::size_t begin, std::size_t end, std::string_view text);

	std::vector<ScriptPart> const &Parts() const { return m_parts; }
	std::string_view Word(ScriptPart const &part, std::size_t word) const;
	// the part the place is in
	std::size_t PartAt(std::size_t place) const;

	// checks the parts not checked yet, those from the place on first, for as long as the time lasts; true once all are checked
	bool Check(std::size_t from, std::chrono::microseconds time);
	void CheckAll();
	// what is wrong, by its place in the text; of the parts checked so far
	std::vector<ScriptProblem> Problems() const;

	// the lines, from 0: how many, where one starts, the line of a place
	std::size_t Lines() const { return m_lines.size(); }
	std::size_t LineStart(std::size_t line) const { return m_lines[line]; }
	std::size_t LineOf(std::size_t place) const;
	// a number which changes with the text, and one which changes with what is known to be wrong
	std::uint64_t Revision() const { return m_revision; }
	std::uint64_t Checks() const { return m_checks; }

private:
	std::string m_text;
	std::vector<ScriptPart> m_parts;
	std::vector<std::size_t> m_lines{0};
	// how many parts aren't checked
	std::size_t m_unchecked{0};
	std::uint64_t m_revision{0};
	std::uint64_t m_checks{0};

	void readParts(std::size_t first, std::size_t changeEnd, std::size_t oldChangeEnd);
	void readLines(std::size_t begin, std::size_t oldEnd, std::size_t end);
};

// what is wrong with the part of the text, as Script::Check() finds it
std::vector<ScriptProblem> CheckPart(std::string_view text, ScriptPart const &part);
// the same, and the names it refers to, into the part
void ReadPart(std::string_view text, ScriptPart &part);
// the types of events, as their statements name them
std::vector<std::string_view> const &EventTypes();
// whether the word is a number as the game reads one
bool IsNumber(std::string_view word);


// what a word is in its statement, for its colour
enum class WordClass : std::uint8_t {
	keyword,
	type,
	name,
	number,
	parameter,
	quoted,
	// an option or a choice of the statement
	attribute,
	// a model, a texture, an included file, the folder of a vehicle
	file,
	other
};
// the classes of the words of the part, asked for one word after another; those of the statements in it (the vehicles of a trainset) by
// their places in these
class WordClasses {
public:
	WordClasses(Script const &script, ScriptPart const &part);
	WordClass Of(std::size_t index);

private:
	Script const &m_script;
	ScriptPart const &m_part;
	bool m_nests;
	std::size_t m_seen{1};
	std::size_t m_first{0};
	bool m_closed{false};
};

} // namespace package_tool
