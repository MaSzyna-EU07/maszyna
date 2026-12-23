/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <span>
#include <string>
#include <string_view>
#include <vector>

// what a scenery is made of, for the version control of the scenery in the editor: the paths a repository in the game folder
// keeps of it, relative to the game folder, with '/'. only the scenery itself, not the rest of the simulator: its scenery files
// (.scn, .scm, .ctr), the catenary files, the files the editor makes for it and the folder of its heightmap terrain. the
// templates (.inc) are the library the sceneries share, not a part of one
namespace scenery_files
{

struct Tracked
{
	std::vector<std::string> files; // each file on its own, in the order of their names
	std::vector<std::string> folders; // folders the scenery has whole, with a trailing '/': the heightmap terrain, terrain/<name>/
};

// Files are named relative to the scenery folder (SceneryFolder, relative to the game folder, as Global.asCurrentSceneryPath),
// Folders relative to the game folder. a name leaving its folder (a root, "..") is left out, and a name given twice, in another
// case too, is taken once, as it was given first
Tracked Collect(std::string_view SceneryFolder, std::span<std::string const> Files, std::span<std::string const> Folders);

} // namespace scenery_files
