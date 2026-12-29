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
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "tools/package/packagescript.h"
#include "tools/package/packagescripthelp.h"
#include "tools/package/packagescriptshown.h"
#include "tools/package/packageui.h"

struct ImGuiInputTextCallbackData;
struct ImGuiInputTextState;
struct ImGuiWindow;

// the text of a script to write in: the input of imgui for the typing, the selection and the clipboard, with its text drawn over in the
// colours of its words, the numbers of its lines, what is wrong underlined and listed below. the checks go on in the time left of each
// frame, so that a long script stays quick to type in
namespace package_tool {

class ScriptView {
public:
	// another text; nothing is left to undo
	void SetText(std::string text);
	// the fragments of a map, their long lists folded; the names of the parameters of a template, for its (pN), from the first one
	// anew: a statement its author laid out is laid out anew too, for a text only to look at
	void SetRuns(std::vector<ScriptRun> const &runs, bool anew = false);
	void SetParameters(std::vector<std::string> names) { m_parameters = std::move(names); }
	// the texts of the fragments as written
	std::vector<std::string> WrittenRuns() const { return m_shown.Written(m_script); }
	// the heading of the fragment of the number brought into view, from 0
	void GoToRun(std::size_t run);
	// the statement at the place of the text of the fragments brought into view, and the one the cursor is at
	void GoToWritten(ShownScript::WrittenPlace const &place);
	std::size_t Cursor() const { return m_cursor; }
	// the cursor put behind the first place of the text, for a test
	void PlaceCursor(std::string_view behind);
	// whether the cursor is where it was sent: on its way it takes the focus, which closes a question opened just then
	bool Settled() const { return false == m_goTo.has_value(); }
	std::optional<ShownScript::WrittenPlace> AtCursor() const { return m_shown.WrittenAt(m_script, m_cursor); }
	// what is folded at the first mark which isn't a heading opened, for a test
	bool OpenFirstFold();
	std::string const &Written() const { return m_script.Text(); }
	Script const &Current() const { return m_script; }
	// what the heading of the text says: of what it is, and what it is called
	void Draw(std::string const &kind, std::string const &name, bool readOnly, Area const &area);
	// whether the text was changed since this was asked last
	bool TakeChanged() { return std::exchange(m_changed, false); }
	bool Changed() const { return m_changed; }
	// the place shown and selected
	void GoTo(std::size_t begin, std::size_t end);
	// the problem of the number in the list, from 0, gone to; and its proposal taken
	void GoToProblem(std::size_t problem);
	void Fix(std::size_t problem);
	// the proposals of all the problems of the kind of this one taken, undone in one step
	void FixAlike(std::size_t problem);
	// the first place which holds the text replaced, as an edit, for a test
	bool ReplaceFirst(std::string_view text, std::string_view by);
	// the names of the scenarios which use the file, once they are read, and whether the package has something of a name
	void SetNames(std::shared_ptr<SceneryNames const> names);
	void SetPackage(std::function<bool(std::string const &)> known) { m_help.SetPackage(std::move(known)); }
	std::shared_ptr<SceneryNames const> const &Names() const { return m_help.Names(); }
	// the list of what can stand at the cursor opened (Ctrl+Space); the words of it, and the one of the number put in
	void Complete();
	std::vector<Completion> const &Proposed() const { return m_completions.words; }
	void TakeCompletion(std::size_t place);
	// what was asked of a name which isn't in the script: where it is defined (F12), what uses it, or a line of another file
	struct Asked {
		enum class What : std::uint8_t { definition, uses, lineOfFile };
		What what{What::definition};
		std::string name;
		std::string file;
		std::size_t line{0};
	};
	std::optional<Asked> TakeAsked() { return std::exchange(m_asked, std::nullopt); }
	// goes to where the name at the cursor is defined, or asks for it; and shows what uses it, in place of the problems
	void GoToDefinition();
	void ShowUses();
	// the uses of the name asked about in other files, once they are found
	void SetUses(std::vector<NameUse> uses);
	std::string const &UsesOf() const { return m_usesOf; }
	std::vector<NameUse> const &Uses() const { return m_uses; }
	// whether a statement was in the file as it is before it was edited, so that its faults don't hold a save up
	// without the heading and the search, for a script inside another part of the window
	void SetCompact(bool compact) { m_compact = compact; }
	void SetWasThere(std::function<bool(std::string_view)> wasThere) { m_wasThere = std::move(wasThere); }
	// everything checked at once; how many statements the game doesn't read as they are written
	std::size_t CheckAll();
	std::vector<ScriptProblem> const &Problems() const { return m_problems; }
	void Search(std::string_view query) { m_query = query; }
	void FindNext(bool back);
	// the line of the file, from 1, gone to; what it is folded in is opened
	void GoToLine(std::size_t line);
	// the line of the file the place of the text shown is in
	std::size_t FileLineOf(std::size_t place) const;

private:
	// what is undone in one step: a change typed, or those of several proposals, in the order they were made
	struct Edit {
		std::vector<ScriptChange> changes;
		std::size_t cursor{0};
		std::chrono::steady_clock::time_point time{};
	};

	void drawHeading(std::string const &kind, std::string const &name);
	void drawText(bool readOnly);
	// the focus for the input, in the next frame
	void askFocus(ImGuiID id);
	// the text of the input scrolled to its place, and what is drawn over it
	void drawShown(ImGuiWindow &child, ImGuiInputTextState const *state, float bar, float numbers);
	void drawParameters() const;
	void drawOver(ImGuiWindow &text, float scrolled, bool active);
	void drawNumbers(ImGuiWindow const &text, float width) const;
	void drawCompletions(ImGuiWindow const &text, float scrolled);
	void completionKeys();
	void drawUses(Area const &area);
	void openMark(std::size_t place);
	void setShown(std::string text);
	void drawGoToLine();
	// a place where what is searched for is: in the text shown, or in what the mark there stands for
	struct Found {
		std::size_t place{0};
		bool folded{false};
	};
	std::vector<Found> findAll(std::size_t begin, std::size_t end) const;
	void findBetween(std::size_t from, std::size_t to, std::vector<Found> &found) const;
	void drawProblems(Area const &area);
	// lists the problems of the kinds shown; returns the row to scroll to, the one of the problem chosen, when that was asked for
	std::optional<std::size_t> listProblems();
	// a row of the list of the problems; the problem goes to clicked or, where its proposal was taken, to fixed
	void drawProblem(std::size_t index, std::optional<std::size_t> &clicked, std::optional<std::size_t> &fixed);
	// which kinds are listed
	void drawKinds();
	// how many are like the one chosen, which one click puts right with it
	std::size_t alike() const;
	void goToNextProblem(bool back);
	void keys(bool readOnly);
	void changed();
	void undo();
	void redo();
	// the text changed by the view itself, not typed; the cursor after it
	void replace(ScriptChange const &change);
	void replaced(std::size_t cursor);
	void take(std::vector<ScriptFix> const &fixes);
	void drawSideways(ImGuiWindow const &text, ImGuiID id, float height);
	bool shown(ScriptProblem const &problem) const;
	void refreshProblems();
	static int callback(ImGuiInputTextCallbackData *data);

	Script m_script;
	ShownScript m_shown;
	std::vector<std::string> m_parameters;
	// the text as the input of imgui has it
	std::string m_buffer;
	bool m_changed{false};
	std::size_t m_cursor{0};
	// the place to go to: it is selected once the input is active, and brought into view
	std::optional<std::pair<std::size_t, std::size_t>> m_goTo;
	bool m_focusAsked{false};
	bool m_scroll{false};
	// the place to have at the top
	std::optional<std::size_t> m_top;
	bool m_reload{false};
	// another text: the input begins with it anew, whatever it was doing with the one before
	bool m_anew{false};

	std::vector<Edit> m_undo;
	std::vector<Edit> m_redo;

	ScriptHelp m_help;
	// what can stand at the cursor, the one chosen, and the place it was asked for at
	Completions m_completions;
	std::size_t m_completion{0};
	bool m_completing{false};
	std::uint64_t m_completedOf{0};
	std::size_t m_completedAt{0};
	std::optional<Asked> m_asked;
	// the name whose uses are shown, empty for none; those of the script first, with their places in it
	std::string m_usesOf;
	std::vector<std::size_t> m_ownUses;
	std::uint64_t m_usesAt{0};
	std::vector<NameUse> m_uses;
	bool m_usesFound{false};

	std::vector<ScriptProblem> m_problems;
	std::shared_ptr<SceneryNames const> m_problemNames;
	bool m_problemsWhole{false};
	std::function<bool(std::string_view)> m_wasThere;
	// the problems which were in the file already, by their numbers, sorted
	std::vector<std::size_t> m_old;
	bool m_readOnly{false};
	bool m_compact{false};
	std::uint64_t m_problemsOf{0};
	std::size_t m_errors{0};
	std::size_t m_warnings{0};
	std::optional<std::size_t> m_problem;
	// those listed: all but the kinds left out
	std::vector<std::size_t> m_listed;
	bool m_showErrors{true};
	bool m_showWarnings{true};
	bool m_showNotes{false};
	std::size_t m_notes{0};
	// how wide the longest line is, in letters
	std::size_t m_longest{0};
	std::uint64_t m_longestOf{0};
	bool m_scrollList{false};
	bool m_checking{false};
	std::chrono::steady_clock::time_point m_typed{};

	std::string m_query;
	bool m_focusSearch{false};
	// the line of the file of each line shown, 0 for one which is only shown (ShownScript::FileLines())
	std::vector<std::size_t> m_fileLines{1};
	std::uint64_t m_linesOf{0};
	bool m_askLine{false};
	std::string m_line;
	bool m_notFound{false};
	// an edit would have broken a line folded or a heading
	bool m_keptMark{false};
	float m_textShare{.68f};
};

} // namespace package_tool
