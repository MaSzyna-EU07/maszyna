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

// the names of files the files of the world source give (a package: the files of its map, those its runs were read from, its regions;
// an instance record: its template; a stored scenario: its packages). a name is made into a path through here alone, whether it is read,
// only looked at or written: in the folder it is relative to, and on this machine
namespace world_source_paths {

// whether the name leads to a file in the folder it is relative to: not empty, no root (a drive, a leading separator, a share), no more
// steps up ("..") than the folders ahead of them, and each part of it a name every system takes for a file: no control character, none
// of <>:"|?* (a stream of a file, a device path), no dot or space at its end, not a device of Windows (con, nul, com1)
bool Inside(std::string_view name);
// whether the name is one of a file of this machine, which may be looked at, never written by this name: the names of the files of a map
// as the tape has them, from the folder of the game or whole where the folder of the sceneries was given whole. not on a share
// (OnNetwork()), and each part of it after the drive a name as Inside() has it
bool Local(std::string_view name);
// the path of the file of the name in the folder, none for a name which leads out of it
std::optional<std::filesystem::path> In(std::filesystem::path const &folder, std::string_view name);
// whether the name is one of a share of the network or of a device of Windows: it begins with two separators
bool OnNetwork(std::string_view name);

} // namespace world_source_paths
