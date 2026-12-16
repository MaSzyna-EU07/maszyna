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
#include "imgui/imgui_internal.h"
#include "utilities/translation.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <map>
#include <string>
#include <utility>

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

char const *with_key(char const *Text, editor_commands::command const Id)
{
	// a map keeps its strings where they are: the pointers given out stay good
	static std::map<std::pair<std::string, editor_commands::command>, std::string> texts; // NOSONAR: the ui thread only
	auto [place, fresh]{texts.try_emplace({std::string{Text}, Id})};
	if (fresh)
		place->second = std::format("{} ({})", Text, editor_commands::key_text(Id));
	return place->second.c_str();
}

void command_tooltip(editor_commands::command const Id)
{
	if (false == ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
		return;
	auto const &item{editor_commands::of(Id)};
	// in a menu the tooltip goes beside it, so that it doesn't cover the entries under the one pointed at
	if (auto const *window{ImGui::GetCurrentWindow()}; (window->Flags & (ImGuiWindowFlags_Popup | ImGuiWindowFlags_ChildMenu)) != 0)
		ImGui::SetNextWindowPos(ImVec2(window->Pos.x + window->Size.x + ImGui::GetStyle().ItemSpacing.x, ImGui::GetItemRectMin().y));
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

namespace
{

// the room for an icon before the name of an entry, as spaces of the font
std::string icon_room(float const Side)
{
	auto const space{ImGui::CalcTextSize(" ").x};
	return std::string(static_cast<std::size_t>(std::ceil((Side + ImGui::GetStyle().ItemSpacing.x) / std::max(space, 1.f))), ' ');
}

} // namespace

std::string menu_label(char const *Text)
{
	return icon_room(editor_icons::size()) + Text;
}

namespace
{
// BeginMenu with the icon before the name
bool begin_menu_with_icon(editor_icons::icon const Picture, char const *Title, char const *Text)
{
	auto const side{editor_icons::size()};
	auto const at{ImGui::GetCursorScreenPos()};
	auto const label{std::format("{}{}###{}", icon_room(side), Text, Title)};
	auto const open{ImGui::BeginMenu(label.c_str())};
	note_menu_title(Title);
	editor_icons::draw(ImGui::GetWindowDrawList(), Picture, ImVec2(at.x + side * 0.5f, at.y + ImGui::GetTextLineHeight() * 0.5f), ImGui::GetColorU32(ImGuiCol_Text));
	return open;
}
} // namespace

bool command_submenu(editor_commands::command const Id, char const *Title, char const *Text)
{
	auto const open{begin_menu_with_icon(editor_commands::of(Id).picture, Title, Text)};
	if (false == open)
		command_tooltip(Id);
	return open;
}

bool icon_submenu(editor_icons::icon const Picture, char const *Title, char const *Text, char const *Tooltip)
{
	auto const open{begin_menu_with_icon(Picture, Title, Text)};
	if (false == open && ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort))
		ImGui::SetTooltip("%s", Tooltip);
	return open;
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
