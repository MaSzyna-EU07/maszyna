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

} // namespace editor_shortcuts
