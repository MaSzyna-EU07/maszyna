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

#include <optional>

namespace ui
{

// an entry of a menu for a command of the table: its icon, its name and its key, and the tooltip with what it does and its key.
// Checked: whether what it turns on is on, nothing for a command which does a thing once. returns: true when it was clicked
bool command_menu_item(editor_commands::command const Id, bool const Enabled, std::optional<bool> const Checked = std::nullopt);
// the tooltip of a command, for the item just drawn: the name with the key, then what it does
void command_tooltip(editor_commands::command const Id);

} // namespace ui
