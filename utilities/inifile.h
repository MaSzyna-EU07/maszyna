/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <filesystem>
#include <optional>
#include <string>
#include <string_view>

// changes of single settings in the text of eu07.ini. the file is the player's own, with comments and an order of its own,
// and the starter writes it too, so everything besides the setting stays as it is, byte for byte
namespace ini_file
{

// the value the text gives to the setting, as the game reads it: the last one counts. nothing if the setting isn't there
std::optional<std::string> setting(std::string_view Text, std::string_view Key);

// the text with the setting given the value, or without the setting if there is no value. a setting which isn't there yet
// goes to the end. nothing if the text can't be changed so: it ends inside a comment, or the value has a line break
std::optional<std::string> with_setting(std::string_view Text, std::string_view Key, std::optional<std::string> const &Value);

// changes the setting in the file, which is made if it isn't there. Value is UTF-8; it's written in code page 1250, as the
// starter writes the file, unless the file is in UTF-8 already or the code page lacks a character of it.
// returns: false if the file couldn't be read or written, or the setting couldn't be changed; the file is left alone then
bool save_setting(std::filesystem::path const &File, std::string_view Key, std::optional<std::string> const &Value);

} // namespace ini_file
