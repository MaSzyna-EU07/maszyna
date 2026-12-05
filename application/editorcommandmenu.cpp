/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/editorcommandmenu.h"

#include "editor/editorIcons.hpp"
#include "imgui/imgui.h"
#include "utilities/translation.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <map>
#include <string>

namespace ui
{

namespace
{

item_place last_item_place()
{
	return {ImGui::GetItemRectMin(), ImGui::GetItemRectMax(), ImGui::GetFrameCount()};
}

std::array<item_place, static_cast<std::size_t>(editor_commands::command::count)> &item_places()
{
	static std::array<item_place, static_cast<std::size_t>(editor_commands::command::count)> places; // NOSONAR: the ui thread only
	return places;
}

std::map<std::string, item_place, std::less<>> &title_places()
{
	static std::map<std::string, item_place, std::less<>> places; // NOSONAR: the ui thread only
	return places;
}

} // namespace

item_place command_item_place(editor_commands::command const Id)
{
	return item_places()[static_cast<std::size_t>(Id)];
}

void note_menu_title(std::string_view const Title)
{
	title_places().insert_or_assign(std::string{Title}, last_item_place());
}

item_place menu_title_place(std::string_view const Title)
{
	auto const &places{title_places()};
	auto const found{places.find(Title)};
	return found == places.end() ? item_place{} : found->second;
}

void command_tooltip(editor_commands::command const Id)
{
	if (false == ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
		return;
	auto const &item{editor_commands::of(Id)};
	ImGui::BeginTooltip();
	ImGui::PushTextWrapPos(ImGui::GetFontSize() * 30.f);
	ImGui::TextUnformatted(STR_C(item.label));
	ImGui::SameLine();
	ImGui::TextDisabled("%s", editor_commands::key_text(Id));
	ImGui::Separator();
	ImGui::TextUnformatted(STR_C(item.description));
	ImGui::PopTextWrapPos();
	ImGui::EndTooltip();
}

bool command_menu_item(editor_commands::command const Id, bool const Enabled, std::optional<bool> const Checked)
{
	auto const &item{editor_commands::of(Id)};
	auto const side{editor_icons::size()};
	auto const line{ImGui::GetTextLineHeight()};
	// the icon is taller than a line of text: the rows are spaced so that the icons of two rows don't touch
	auto const spacing{ImGui::GetStyle().ItemSpacing};
	ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(spacing.x, std::max(spacing.y, side - line + 2.f)));
	// room for the icon before the name, as spaces of the font as wide as it; the name of the table keeps the id the same in
	// every language
	auto const space{ImGui::CalcTextSize(" ").x};
	auto const pad{static_cast<std::size_t>(std::ceil((side + spacing.x) / std::max(space, 1.f)))};
	auto const label{std::format("{}{}###{}", std::string(pad, ' '), STR_C(item.label), item.label)};
	auto const at{ImGui::GetCursorScreenPos()};
	auto const clicked{ImGui::MenuItem(label.c_str(), editor_commands::key_text(Id), Checked.value_or(false), Enabled)};
	ImGui::PopStyleVar();
	item_places()[static_cast<std::size_t>(Id)] = last_item_place();
	auto const colour{ImGui::GetColorU32(Enabled ? ImGuiCol_Text : ImGuiCol_TextDisabled)};
	editor_icons::draw(ImGui::GetWindowDrawList(), item.picture, ImVec2(at.x + side * 0.5f, at.y + line * 0.5f), colour);
	command_tooltip(Id);
	return clicked;
}

} // namespace ui
