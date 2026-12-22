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
#include <span>
#include <string>
#include <string_view>
#include <utility>

#include "imgui/imgui.h"
#include "tools/package/packagelook.h"

// the pieces the views of eu07-package's window are made of, in the look of the scenery editor: the islands with their headings and
// the bars between them, the rows of the lists, the buttons, the messages. a view gets the part of the window it is drawn in (Area),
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
// what the island holds, small and faint, over its name in bold, cut in the middle to the width left (all of it in a tooltip); room:
// the width kept free at its right for buttons
void Heading(std::string const &kind, std::string const &name, float room = 0.f);
// a heading with buttons at its right, drawn by the function in a row; labels: theirs, for the room they take
void HeadingWithButtons(std::string const &kind, std::string const &name, std::span<char const *const> labels, std::function<void()> const &buttons);
// a heading of a part of an island
void SmallHeading(std::string const &text);

// how many of a list are shown: "12 of 340", or "340" for all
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
// brings the row into view, as the list is drawn
void ScrollToRow(std::ptrdiff_t row);

// a row of a list: its text on the left, cut in the middle where it is too long, and a detail, faint, on the right
struct Row {
	std::string text;
	std::string detail;
	// all of it, for the tooltip; empty for the text itself where it is cut
	std::string tooltip;
	// the colour of the text, that of the interface for none
	ImVec4 colour{0.f, 0.f, 0.f, 0.f};
	float indent{0.f};
};
// the height of a row, for the clipper of the lists and their scrolling
float RowHeight();
// a row to click, true when clicked; and one only to read
bool SelectableRow(int id, Row const &row, bool selected);
void PlainRow(Row const &row);

// the short tooltip of the item drawn last at once, and how it works in a large one once the cursor rests on it, as in the editor
void Describe(char const *title, char const *description);
// a button in the accent of the view, for the action the island is about; a plain one when it has nothing to do yet
bool MainButton(char const *label, bool ready);
// a button without a background, faint until the cursor is over it: something to add
bool QuietButton(char const *label);
// one of a few choices, in buttons side by side over the width of the island; the one chosen now
std::size_t Segments(std::span<char const *const> labels, std::size_t chosen);
// a small cross, which takes something away
bool RemoveButton(char const *id);
// the font of the statements and the hashes, until PopFont()
void PushMono();

} // namespace package_tool
