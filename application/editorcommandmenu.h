/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "editor/editorCommands.hpp"
#include "imgui/imgui.h"

#include <optional>
#include <string_view>

namespace ui
{

// an entry of a menu for a command of the table: its icon, its name and its key, and the tooltip with what it does and its key.
// Checked: whether what it turns on is on, nothing for a command which does a thing once. returns: true when it was clicked
bool command_menu_item(editor_commands::command const Id, bool const Enabled, std::optional<bool> const Checked = std::nullopt);
// the tooltip of a command, for the item just drawn: the name with the key, then what it does
void command_tooltip(editor_commands::command const Id);

// where an entry or the title of a menu was drawn last, in the frame given: for the self-test, which clicks them as the user would
struct item_place
{
	ImVec2 min{};
	ImVec2 max{};
	int frame{-1};
};
item_place command_item_place(editor_commands::command const Id);
// the title of a menu, the item just drawn: its name before it's translated
void note_menu_title(std::string_view const Title);
item_place menu_title_place(std::string_view const Title);

} // namespace ui
