/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/editorshortcuts.h"

#include "application/editorgestures.h"
#include "utilities/Globals.h"
#include "utilities/translation.h"
#include "imgui/imgui.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <string>

namespace editor_shortcuts
{

namespace
{

// the shortcut, its keys or its action as the translation gives them, holds Wanted (lower case; empty: every one does)
bool matches(shortcut const &Item, std::string_view const Wanted)
{
	return Wanted.empty() || lower(STR_C(Item.keys)).find(Wanted) != std::string::npos || lower(STR_C(Item.action)).find(Wanted) != std::string::npos;
}

// a row of the table: the keys drawn as a picture where they can be, and what they do
void draw_row(shortcut const &Item, float const Picture)
{
	ImGui::TableNextColumn();
	auto const words{gesture_picture(Item.keys)};
	if (false == words.empty())
	{
		auto const at{ImGui::GetCursorScreenPos()};
		auto const drawn{gesture_draw(*ImGui::GetWindowDrawList(), at, Picture, words, ImGui::GetColorU32(ImGuiCol_Text))};
		ImGui::Dummy(ImVec2(drawn, Picture));
		ImGui::SameLine();
		ImGui::SetCursorPosY(ImGui::GetCursorPosY() + std::round((Picture - ImGui::GetTextLineHeight()) * 0.5f));
	}
	if (words.empty() || false == gesture_keys_only(Item.keys))
		ImGui::TextColored(ImGui::GetStyleColorVec4(ImGuiCol_CheckMark), "%s", STR_C(Item.keys));
	else
		ImGui::NewLine();
	ImGui::TableNextColumn();
	if (false == words.empty())
		ImGui::SetCursorPosY(ImGui::GetCursorPosY() + std::round((Picture - ImGui::GetTextLineHeight()) * 0.5f));
	ImGui::TextWrapped("%s", STR_C(Item.action));
}

} // namespace

std::string lower(std::string Text)
{
	std::ranges::transform(Text, Text.begin(), [](unsigned char const Character) { return static_cast<char>(std::tolower(Character)); });
	return Text;
}

std::vector<group> const &groups()
{
	static std::vector<group> const list{
	    {"General",
	     {{"F1", "This list of shortcuts"},
	      {"Ctrl+S", "Save the scenery"},
	      {"Ctrl+Z / Ctrl+Y", "Undo / redo"},
	      {"Ctrl+Space", "Unpin all docks for the most of the view, or pin them back"},
	      {"F9", "Log"},
	      {"PrtScr", "Screenshot"},
	      {"Ctrl+Shift+F11", "Export scenery dump"},
	      {"F11", "Leave the editor"},
	      {"F10", "Quit the simulator"}}},
	    {"Fields of work", {{"F2", "Surroundings"}, {"F3", "Tracks"}, {"F4", "Roads"}, {"F5", "Terrain"}, {"F6", "Catenary"}}},
	    {"Camera",
	     {{"RMB held, mouse", "Look around"},
	      {"RMB held, W S A D", "Fly forwards, back, left, right (arrows in the legacy scheme)"},
	      {"RMB held, E / Q", "Fly up / down (Page Up / Page Down in the legacy scheme)"},
	      {"F", "Fly to the selected"},
	      {"O", "Top view, orthographic"}}},
	    {"Ride along the track",
	     {{"Y", "Ride along the track under the cursor, the tools working on; Y again leaves"},
	      {"RMB held, W / S", "Drive; Shift faster, Ctrl+W / Ctrl+Down much faster"},
	      {"RMB held, A / D", "Next track on the left / right"},
	      {"Z", "The way at the next switch (it isn't thrown)"},
	      {"RMB held, E / Q; wheel", "Higher / lower"},
	      {"Ctrl+M", "Minimap, stations by their W4"}}},
	    {"Gizmo",
	     {{"Q / W / E", "Translate / rotate / scale; in the tracks they bring the hidden gizmo out"},
	      {"R", "Local space"},
	      {"Ctrl held while dragging", "Snap to the step set in the gizmo settings"},
	      {"Tool options, Gizmo, Off", "Hides the gizmo, so nothing moves by chance; in the tracks it is hidden until Q, W or E"}}},
	    {"Surroundings",
	     {{"1 2 3 4 5", "Select, insert, brush, area fill, copy to bank"},
	      {"LMB", "Select a model, or place one in the insert and brush modes"},
	      {"Shift+LMB", "Add a model to the selection, or take it out"},
	      {"Ctrl+RMB", "Menu of the selection at the cursor"},
	      {"Ctrl+C / Ctrl+V", "Copy the selected models / paste them at the cursor"},
	      {"Ctrl+G / Ctrl+Shift+G", "Group the selected models / take their group apart"},
	      {"End", "Drop the selected onto the ground, each model of a group by itself"},
	      {"Del", "Delete the selected"},
	      {"B", "Bend the selected along the track"},
	      {"Backspace", "Area fill: take the last point of the outline back"}}},
	    {"Tracks",
	     {{"Esc", "Select tool; cancels what's going on first"},
	      {"L / T / U", "Lay track / switch / turntable"},
	      {"H", "Throw the selected switch over to its other path, in the editor only"},
	      {"G (C)", "Plan: a straight, its ends and the middle; a curve, its vertex and radius"},
	      {"I / X / B", "Signals / kilometrage / posts along the track"},
	      {"P / V / J", "Profile / speed / joints"},
	      {"Ctrl+F", "Find a track by its name"},
	      {"Shift+LMB", "Add a track to the selection, drag: a box"},
	      {"RMB on a track", "What can be done with it"},
	      {"K", "Split the selected track at the cursor, a break of the grade at the height of the ground"},
	      {"L, LMB, LMB...", "Lay track: each click a bend of the straights, eased with a large curve; Enter lays them; a click on a free end goes on from it"},
	      {"Tab while laying", "The points clicked next go along the middle of a curve seen on the photo, which ends at the last one; Tab again: back to the bends"},
	      {"Drag from a free end", "Lead a track out of it: a straight, an arc and a straight where a curve is traced (Tab); onto another free end: join the two"},
	      {"Ctrl+wheel", "Dragging from a free end: radius"},
	      {"Shift+wheel", "Dragging over another free end: another way to join"},
	      {"0-9 while laying", "Type the length of the next straight, Enter puts the point"},
	      {"Alt held while laying", "The direction in steps of 15 degrees, or 1:9, 1:6.6... to a straight track; the first click with Alt goes onto the axis of the track"},
	      {"N", "Parallel track: LMB on a track, then the side and the spacing"},
	      {"Shift+LMB on a track in L", "The Parallel tool (N) with it"},
	      {"Enter / Backspace", "Laying track: lay the points clicked / take back the last point"},
	      {"Esc twice while laying", "Drop the points clicked and not laid yet"},
	      {"Del", "Delete the selected tracks"}}},
	    {"Plan of a curve",
	     {{"G, LMB on a curve", "Its design: the vertex and the radius to drag in the view, the curvature in the panel"},
	      {"Drag a plateau of the curvature band", "The radius of that arc"},
	      {"Drag a ramp sideways", "The length of the transition curve"},
	      {"Wheel over the band", "The radius by 5%, a transition by 5 m"},
	      {"Apply to the scenery", "Lay the paths by the design; Ctrl+Z takes it back"}}},
	    {"Trainset",
	     {{"B, Trainset, LMB on a track", "Where the train stands"},
	      {"LMB LMB on the list", "Adds the vehicle to the train"},
	      {"LMB on a vehicle of the train", "Moves it, turns it around or takes it out"},
	      {"Place and drive", "Puts the train on the track and gives the cab at once"}}},
	    {"Vertical profile",
	     {{"P, LMB on a track", "The grade line of its whole line, in the strip under the view"},
	      {"Shift+LMB box", "The route between the outermost of the tracks, through the switches"},
	      {"LMB + move on a point", "Change the grade before and after it"},
	      {"LMB LMB on the line", "Add a point"},
	      {"Del", "Remove the chosen point"},
	      {"Wheel", "Zoom along the line"},
	      {"Ctrl+wheel", "Stretch the heights"},
	      {"RMB + move", "Move the view along the line"},
	      {"Apply in the scenery", "Write the heights into the tracks; Ctrl+Z takes them back"}}},
	    {"Roads",
	     {{"Esc", "Finish the road being built"},
	      {"Ctrl held", "Build: straight ahead"},
	      {"Shift+LMB", "Select: add a point, or take it out"},
	      {"K", "Split the road at the cursor, or make a point there"},
	      {"P", "The vertical profile of the selected road, in a window of its own"},
	      {"Del", "Delete the selected"}}},
	    {"Terrain", {{"LMB", "Sculpt: raise; smooth: even out; chunks: add one"}, {"Shift+LMB", "Sculpt: lower; chunks: delete one"}}},
	};
	return list;
}

void draw(std::string_view const Filter)
{
	auto const picture{std::round(ImGui::GetTextLineHeight() * 1.15f)};
	for (auto const &entry : groups())
	{
		if (std::ranges::none_of(entry.shortcuts, [Filter](shortcut const &Item) { return matches(Item, Filter); }))
			continue;
		ImGui::SeparatorText(STR_C(entry.title));
		if (false == ImGui::BeginTable(entry.title, 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp))
			continue;
		ImGui::TableSetupColumn("##keys", ImGuiTableColumnFlags_WidthFixed, 250.0f * Global.ui_scale);
		ImGui::TableSetupColumn("##action", ImGuiTableColumnFlags_WidthStretch, 1.0f);
		for (auto const &item : entry.shortcuts)
		{
			if (matches(item, Filter))
				draw_row(item, picture);
		}
		ImGui::EndTable();
	}
}

} // namespace editor_shortcuts
