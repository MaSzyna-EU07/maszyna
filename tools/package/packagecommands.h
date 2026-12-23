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
#include <ostream>
#include <string>
#include <string_view>
#include <vector>

// the command line of eu07-package: info, cat, unpack, pack, the association of the extension .eu07 on Windows
namespace package_tool {

// writes the package of the folder in the text form (versions 3 and 4: package.eu07 and stands_for.scm as text, the .scm files of
// logic/ and surroundings/ with a mark line ahead of each run) into the folder Out, with the game's writer. returns the empty string on
// success, the reason otherwise. the folder Out is a new or an empty one, as the writer takes away what else it finds in logic/ and
// surroundings/ there; with Force, one which isn't empty is first copied to <Out>.bak
std::string UnpackPackage(std::filesystem::path const &package, std::filesystem::path const &out, bool force = false);
// where the window exports a package: in the folder exported/ of the scenery, by its place in source/, as a second package in source/
// would be taken for one of the scenery (world_source_patch::ScenarioPackages()); beside a package which is in no scenery
std::filesystem::path ExportFolder(std::filesystem::path const &package);
// writes the package of the text form in the folder Text in the binary form (version 5) into the folder Out; a package unpacked
// comes back to the same bytes. returns the empty string on success, the reason otherwise
std::string PackPackage(std::filesystem::path const &text, std::filesystem::path const &out, bool force = false);

// the association of .eu07 with the program for the user (HKCU\Software\Classes, no administrator): the type MaSzyna.Package,
// opened with the program, with its icon. returns the empty string on success, the reason otherwise (not on Windows)
std::string RegisterAssociation(std::filesystem::path const &program);
std::string UnregisterAssociation();

std::string HelpText();

// runs the command of the arguments (those after the name of the program, UTF-8) and returns the exit code, or none when the
// arguments ask for the window: none, or the file to open. Program: the path of the program, for the association
std::optional<int> RunCommand(std::vector<std::string> const &arguments, std::filesystem::path const &program, std::ostream &out, std::ostream &errors);

// the path of a UTF-8 argument
std::filesystem::path PathOf(std::string_view argument);

} // namespace package_tool
