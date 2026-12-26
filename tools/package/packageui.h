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
#include <span>
#include <string>
#include <string_view>
#include <utility>

#include "imgui/imgui.h"
#include "tools/package/packagelook.h"
#include "utilities/functionref.h"

// the pieces the views of eu07-package's window are made of, in the look of the scenery editor: the islands with their headings and
// the bars between them, the rows of the lists, the buttons, the messages. the labels and the descriptions of the buttons are given in
// English and shown in the language of the window (tools/package/packagetexts.h); the other texts come as they are shown. a view gets the part of the window it is drawn in (Area),
// splits it and draws its islands in the parts
namespace package_tool {

// the look of the window drawn now, set by the window at the start of its frame: its style and the colours below follow it. accent: of
// the view shown, as 0xRRGGBB on the dark or the light panels
void ApplyLook(Look const &look, int accent);
Look const &CurrentLook();
// pixels of a length at scale 1
float Scaled(float length);

// the colours of the texts, readable on the panels of the palette
ImVec4 ErrorColour();
ImVec4 WarningColour();
ImVec4 FineColour();
// of a slot of a prefab, (pN)
ImVec4 SlotColour();
ImVec4 QuietColour();

// what the window's status line says after an action of a view, in English (Message())
struct ViewStatus {
	std::string text;
	bool error{false};
};

// a part of the window
struct Area {
	ImVec2 min;
	ImVec2 size;
};
// the area in two, side by side or one over the other, with a bar between them to drag; share: the part of the room the first has.
// each keeps a third of the room at the least, or least where the room is enough for it
std::pair<Area, Area> SplitColumns(char const *id, Area const &area, float &share, float least);
std::pair<Area, Area> SplitRows(char const *id, Area const &area, float &share, float least);

// an island in the area: a panel with rounded corners and a soft shadow, which scrolls when its content is higher. EndIsland() is
// always called after it
void BeginIsland(char const *id, Area const &area, ImGuiWindowFlags flags = ImGuiWindowFlags_None);
void EndIsland();
// what the island holds, small and faint, over its name in bold, cut in the middle to the width left (all of it in a tooltip, with
// what else there is to know of it); room: the width kept free at its right for buttons
void Heading(std::string const &kind, std::string const &name, std::string const &more = {}, float room = 0.f);
// a heading with buttons at its right, drawn by the function in a row; labels: theirs, for the room they take
void HeadingWithButtons(std::string const &kind, std::string const &name, std::string const &more, std::span<char const *const> labels, function_ref<void()> buttons);
// the empty state of an island: what it is for and what to click
void EmptyState(std::string const &kind, std::string const &name, std::string const &text);
// a heading of a part of an island
void SmallHeading(std::string const &text);

// how many of a list are shown: "12 of 340", or "340" for all of them
std::string CountText(std::size_t shown, std::size_t all);
// the text cut in the middle to the width with an ellipsis, whole letters of UTF-8 only; whole if it fits
std::string CutMiddle(std::string_view text, float width, std::function<float(std::string_view)> const &measure);
std::string CutMiddle(std::string_view text, float width);
// a line of text cut in the middle to the width left, all of it in a tooltip when it is cut
void CutText(std::string const &text, float width);
// a line of the colour wrapped at the edge of the island
void Wrapped(ImVec4 const &colour, std::string const &text);

// the rows of a list, close together, in a child which scrolls over the room left in the island (or the height). EndRows() always follows
void BeginRows(char const *id, float height = 0.f);
void EndRows();
// draws the rows of the list which are in view, each by its place in it; scrollTo: a row brought into view
void DrawRows(std::size_t count, std::optional<std::size_t> scrollTo, function_ref<void(std::size_t)> row);

// a row of a list: its text on the left, cut in the middle where it is too long, and a detail, faint, on the right
struct Row {
	std::string text;
	std::string detail;
	// all of it, for the tooltip; empty for the text itself where it is cut
	std::string tooltip;
	// the colour of the text, that of the interface for none
	ImVec4 colour{0.f, 0.f, 0.f, 0.f};
	float indent{0.f};
	// the colour of the detail, the faint one for none
	ImVec4 detailColour{0.f, 0.f, 0.f, 0.f};
};
// the height of a row, for the clipper of the lists and their scrolling
float RowHeight();
// a row to click, true when clicked; and one only to read
bool SelectableRow(int id, Row const &row, bool selected);
void PlainRow(Row const &row);

// the short tooltip of the item drawn last at once, and how it works in a large one once the cursor rests on it, as in the editor.
// blocked: why the item can't be used now, told at once with the title; nullptr where it can
void Describe(char const *title, char const *description, char const *blocked = nullptr);
bool PlainButton(char const *label);
// a button in the accent of the view, for the action the island is about; a plain one when it has nothing to do yet
bool MainButton(char const *label, bool ready);
// a box to tick with its label
void Tick(char const *label, bool &ticked);
// a button without a background, faint until the cursor is over it: something to add
bool QuietButton(char const *label);
// one of a few choices, in buttons side by side over the width of the island; the one chosen now
std::size_t Segments(std::span<char const *const> labels, std::size_t chosen);
// a small cross, which takes something away
bool RemoveButton(char const *id);
// the question ahead of leaving a form whose changes aren't applied: what was asked for (another object, a new one) waits for the
// answer. the caller applies its form, and goes on where that worked
class LeaveQuestion {
public:
	enum class Answer { none, apply, drop };

	// go: what waits. applies: whether applying is offered, or only dropping the changes
	void Ask(std::function<void()> go, bool applies = true);
	// draws the question while this one is asked (another view may have its own open, under the same name); the answer in the frame it
	// is given
	Answer Draw();
	// what waits, once; nothing after a reset
	std::function<void()> Take() { return std::exchange(m_go, {}); }
	void Reset() { m_go = {}; }

private:
	std::function<void()> m_go;
	bool m_open{false};
	bool m_asked{false};
	bool m_applies{true};
};
// the font of the statements and the hashes, until PopFont()
void PushMono();

} // namespace package_tool
