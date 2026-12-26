/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the keyboard shortcuts of the scenery editor and what they do: the list of F1 in the editor, and the one of the launcher of an
// edit session, which shows these in place of the keys of the simulator

#pragma once

#include <string>
#include <string_view>
#include <vector>

namespace editor_shortcuts
{

struct shortcut
{
	char const *keys;
	char const *action;
};

struct group
{
	char const *title;
	std::vector<shortcut> shortcuts;
};

// the shortcuts in their groups; the texts are those of the translations (lang/editor_*.po)
std::vector<group> const &groups();

// Text in lower case, as the filter of the list is compared
std::string lower(std::string Text);

// draws the groups as tables in the current window, only the shortcuts whose keys or action, as translated, hold Filter (lower case;
// empty: all)
void draw(std::string_view Filter);

// draws the commands of the table (editor/editorCommands), a section for each menu or bar they're in, only those whose name, keys or
// description, as translated, hold Filter (lower case; empty: all)
void draw_commands(std::string_view Filter);

} // namespace editor_shortcuts
