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
#include "application/editorcommandmenu.h"
#include "editor/editorIcons.hpp"
#include "utilities/globalsession.h"
#include "utilities/translation.h"
#include "imgui/imgui.h"

#include <algorithm>
#include <array>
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

// the key of a command drawn as keys, "Ctrl" "+" "Shift" "+" "L"; the width it took
float draw_command_key(ImDrawList &List, ImVec2 const At, float const Height, std::string_view const Key)
{
	auto const gap{std::round(Height * 0.2f)};
	auto const plus{ImGui::CalcTextSize("+")};
	float x{0.0f};
	std::size_t from{0};
	while (from < Key.size())
	{
		auto const end{std::min(Key.find('+', from), Key.size())};
		if (x > 0.0f)
		{
			List.AddText(ImVec2(At.x + x, std::round(At.y + (Height - plus.y) * 0.5f)), ImGui::GetColorU32(ImGuiCol_TextDisabled), "+");
			x += plus.x + gap;
		}
		x += gesture_key(List, ImVec2(At.x + x, At.y), Height, std::string{Key.substr(from, end - from)}) + gap;
		from = end + 1;
	}
	return std::max(0.0f, x - gap);
}

bool command_matches(editor_commands::entry const &Item, std::string_view const Wanted)
{
	if (Wanted.empty())
		return true;
	return lower(STR_C(Item.label)).find(Wanted) != std::string::npos || lower(editor_commands::key_text(Item.id)).find(Wanted) != std::string::npos ||
	       lower(STR_C(Item.description)).find(Wanted) != std::string::npos;
}

// one row of the window of the shortcuts for a command of the table: its icon and its key, its name with the tooltip of what it does
void command_shortcut_row(editor_commands::entry const &Item, float const Picture)
{
	ImGui::TableNextColumn();
	auto &list{*ImGui::GetWindowDrawList()};
	auto const at{ImGui::GetCursorScreenPos()};
	auto const side{editor_icons::size()};
	editor_icons::draw(&list, Item.picture, ImVec2(at.x + side * 0.5f, at.y + Picture * 0.5f), ImGui::GetColorU32(ImGuiCol_Text));
	auto const drawn{draw_command_key(list, ImVec2(at.x + side + Picture * 0.3f, at.y), Picture, editor_commands::key_text(Item.id))};
	ImGui::Dummy(ImVec2(side + Picture * 0.3f + drawn, std::max(side, Picture)));
	ImGui::TableNextColumn();
	ImGui::SetCursorPosY(ImGui::GetCursorPosY() + std::round((Picture - ImGui::GetTextLineHeight()) * 0.5f));
	ImGui::TextWrapped("%s", STR_C(Item.label));
	ui::command_tooltip(Item.id);
}

// the commands of the table in the window of the shortcuts, a section for each menu or bar they're in
void command_shortcut_rows(std::string_view const Wanted, float const Picture)
{
	using enum editor_commands::group;
	struct section
	{
		editor_commands::group in;
		char const *title;
	};
	static constexpr std::array sections{section{help, STRN("Help")},
	                                     section{work_areas, STRN("Fields of work")},
	                                     section{file, STRN("File")},
	                                     section{edit, STRN("Edit")},
	                                     section{view, STRN("View")},
	                                     section{map, STRN("Map and underlay")},
	                                     section{windows, STRN("Windows")},
	                                     section{general, STRN("General")},
	                                     section{gizmo, STRN("Gizmo")},
	                                     section{surroundings_tools, STRN("Surroundings")},
	                                     section{tracks_tools, STRN("Tracks")},
	                                     section{roads_tools, STRN("Roads")},
	                                     section{catenary_tools, STRN("Catenary")},
	                                     section{power_tools, STRN("Power lines")},
	                                     section{ride_tools, STRN("Ride along the track")}};
	// the tables apart from those of the mouse, which have some of the same titles
	ImGui::PushID("##commands");
	for (auto const &part : sections)
	{
		auto const in_part = [&part, &Wanted](editor_commands::entry const &Item) { return Item.in == part.in && command_matches(Item, Wanted); };
		if (std::ranges::none_of(editor_commands::all(), in_part))
			continue;
		ImGui::SeparatorText(STR_C(part.title));
		if (false == ImGui::BeginTable(part.title, 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp))
			continue;
		ImGui::TableSetupColumn("##keys", ImGuiTableColumnFlags_WidthFixed, 250.0f * Global.ui_scale);
		ImGui::TableSetupColumn("##action", ImGuiTableColumnFlags_WidthStretch, 1.0f);
		for (auto const &item : editor_commands::all())
			if (in_part(item))
				command_shortcut_row(item, Picture);
		ImGui::EndTable();
	}
	ImGui::PopID();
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
#include "application/editorshortcuts.inc"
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

void draw_commands(std::string_view const Filter)
{
	command_shortcut_rows(Filter, std::round(ImGui::GetTextLineHeight() * 1.15f));
}

} // namespace editor_shortcuts
