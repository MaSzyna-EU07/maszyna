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
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "tools/package/packagescript.h"
#include "utilities/functionref.h"
#include "utilities/transparenthash.h"

// how the statements of a map are shown in the script: the long lists of numbers (triangles, lines) folded to one line, a track and a
// span of the catenary with each point on a line of its own, the fragments of the map under headings. the text shown is not the one
// kept: Written() gives that back, a statement which wasn't touched as it was. a line folded, or a heading, stands in the text shown as
// a comment of a form of its own, a mark, which the window draws as its label
namespace package_tool {

// a fragment of the map: what its heading says, and its text; no heading for a text alone
struct ScriptRun {
	std::string heading;
	std::string text;
};

// where a line of a statement laid out begins, and what the line is
struct ScriptLine {
	std::size_t word{0};
	std::string label;
};
// the lines of a statement of the kinds which are laid out; none for another, or one which isn't as its kind has it
std::vector<ScriptLine> LinesOf(Script const &script, ScriptPart const &part);

// what the parameters of a template are, by where they stand in it: the place of the origin, an angle, a name; empty where that says
// nothing. the first one is that of (p1)
std::vector<std::string> ParameterNames(Script const &script);
std::vector<std::string> ParameterNames(std::string_view text);

class ShownScript {
public:
	// the length of what every mark opens with
	static constexpr std::size_t MarkOpening{3};
	struct Mark {
		std::string label;
		// what it stands for; of a heading, the text its fragment opens with which isn't shown
		std::string text;
		bool heading{false};
		// how many statements are in it
		std::size_t statements{1};
	};

	// the text to show for the fragments; anew: with the statements which have lines of their own laid out as well
	std::string Show(std::vector<ScriptRun> const &runs, bool anew = false);
	// the texts of the fragments, given what is shown and edited: as many as there were
	std::vector<std::string> Written(Script const &shown) const;
	// a place of the text of a fragment, as written
	struct WrittenPlace {
		std::size_t run{0};
		std::size_t offset{0};
	};
	// where in the text shown the place is: the start of its statement, or of the mark it is folded in; and what is at a place of the text
	// shown, none for a heading
	std::optional<std::size_t> ShownAt(Script const &shown, WrittenPlace const &place) const;
	std::optional<WrittenPlace> WrittenAt(Script const &shown, std::size_t place) const;
	// for each line shown, its line in the text the file stands for (eu07-package cat: a heading is the line of the mark of its fragment),
	// from 1: the lines the game, its log and the starters count. 0 for a line which is there only as it is shown
	std::vector<std::size_t> FileLines(Script const &shown) const;
	// the text with what its marks stand for in their place, for the clipboard
	std::string Expanded(std::string_view text) const;
	// the mark which begins at the place of the text shown, and its length there
	std::optional<std::pair<Mark const *, std::size_t>> MarkAt(std::string_view text, std::size_t place) const;
	// the text to show in place of the mark opened: its statements folded one by one, or the statement itself
	std::string Opened(Mark const &mark);
	// whether an edit leaves each mark whole, and each heading: text is the one after it
	bool KeepsMarks(std::string_view text, ScriptChange const &change) const;
	bool Empty() const { return m_marks.empty(); }

private:
	std::vector<Mark> m_marks;
	bool m_anew{false};
	// a statement laid out, and as it was
	std::unordered_map<std::string, std::string, transparent_string_hash, std::equal_to<>> m_laidOut;

	// a piece of the text shown, from begin to end, and what is written for it; heading: it begins a fragment
	struct Segment {
		std::size_t begin{0};
		std::size_t end{0};
		std::string_view written;
		bool heading{false};
	};
	void walk(Script const &shown, function_ref<void(Segment const &)> visit) const;
	// the pieces of what is ahead of a statement, which begins at the place of the text shown
	void walkGap(std::size_t begin, std::string_view gap, function_ref<void(Segment const &)> visit) const;
	std::string add(Mark mark);
	std::string markText(std::size_t number) const;
	void showText(std::string_view text, std::string &shown, bool alone);
	std::string laidOut(Script const &script, ScriptPart const &part);
};

} // namespace package_tool
