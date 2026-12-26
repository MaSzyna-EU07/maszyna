/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstddef>
#include <filesystem>
#include <functional>
#include <map>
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

// what is wrong in the statements of a file (.scn, .scm, .ctr, .inc), or of the files of a folder and its folders, checked as the
// script of the window is (Script): a line of each, <file>:<line>:<column>: error|warning|note: <message>. the number of the errors
struct ScriptReport {
	std::size_t files{0};
	// those which couldn't be read, not among the files checked
	std::size_t unreadable{0};
	std::size_t errors{0};
	std::size_t warnings{0};
	std::size_t notes{0};
	std::string text;
};
ScriptReport CheckScripts(std::filesystem::path const &path);
// what the records leave as text in the files of the sceneries of a folder and its folders, by the kind of the file (.scn, .scm, .ctr,
// .inc, .txtf): each file read whole into its pieces as its stored file is made (world_source_record::RecordPieces(), to the end of the
// file). words: those the parser reads in the pieces of text, which the target of E3 has none of; left: the statements they are in, by
// kind (no type of records yet, or why the record of a type isn't made), as the census counts them; lines: the files whose text made
// of the pieces has a number of lines other than the file
struct KindCensus {
	std::size_t files{0};
	std::size_t records{0};
	std::size_t words{0};
	std::size_t lines{0};
	std::map<std::string, std::size_t, std::less<>> left;
};
using TextCensus = std::map<std::string, KindCensus, std::less<>>;
TextCensus CountText(std::filesystem::path const &folder);
// the census as eu07-package census writes it: a line of each kind, the statements left the most, then the words of all of them
std::string CensusText(TextCensus const &census);

// the files of the binary form (.eu07) under a folder whose fields hold the text of a statement: an end word of a statement (endmodel,
// endevent and the like) as a word of its own, outside the comments. kinds: the files by their kind and version ("ESRG v8"); found:
// each file holding such a word, with the first one. a word only finds text, a record whose field holds the word as a value (a name)
// is found as well
struct StatementText {
	std::filesystem::path file;
	std::string kind;
	std::string word;
};
struct BinaryText {
	std::map<std::string, std::size_t, std::less<>> kinds;
	std::vector<StatementText> found;
	// the files holding the word include outside the comments: an include directive left as text, which ends with end and so isn't
	// found by its end word. some stay text on purpose (a directive over two lines, a template with no definition), so they don't fail
	// the scan
	std::vector<StatementText> includes;
	std::vector<std::pair<std::filesystem::path, std::string>> unreadable;
};
BinaryText FindStatementText(std::filesystem::path const &folder);
std::string BinaryTextReport(BinaryText const &scan);

std::string HelpText();

// runs the command of the arguments (those after the name of the program, UTF-8) and returns the exit code, or none when the
// arguments ask for the window: none, or the file to open. Program: the path of the program, for the association
std::optional<int> RunCommand(std::vector<std::string> const &arguments, std::filesystem::path const &program, std::ostream &out, std::ostream &errors);

// the path of a UTF-8 argument
std::filesystem::path PathOf(std::string_view argument);

} // namespace package_tool
