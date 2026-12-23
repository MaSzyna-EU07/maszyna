/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "tools/package/packagecommands.h"

#include <algorithm>
#include <cstddef>
#include <exception>
#include <format>
#include <string_view>
#include <system_error>

#include "tools/package/packagedocument.h"
#include "world/worldsource.h"

namespace package_tool {

namespace {

namespace fs = std::filesystem;

// what makes the text form of a package unable to hold its runs: a line of a run starting with the mark of the runs, or a run which
// doesn't end with a line end ahead of another run of its region file, which would then start inside its last line
std::string textFormRefusal(world_source::package const &package) {
	for (std::size_t index = 0; index < package.runs.size(); ++index) {
		auto const &part{package.runs[index]};
		if (world_source::HoldsRunMark(part.text))
			return std::format("the run {} holds a line starting with //$x, which the text form takes for the start of a run", index);
		if (part.layer.find('\n') != std::string::npos)
			return std::format("the file of the map of the run {} holds a line end", index);
		if (part.text.ends_with('\n') || part.text.empty())
			continue;
		auto const later{std::ranges::find_if(package.runs.begin() + static_cast<std::ptrdiff_t>(index) + 1, package.runs.end(),
		                                      [&part](world_source::run const &other) { return other.region == part.region && other.surroundings == part.surroundings; })};
		if (later != package.runs.end())
			return std::format("the run {} doesn't end with a line end, and the text form would join it with the run after it", index);
	}
	return {};
}

// the package as read back from the folder written: the same runs and header, or the reason why not
std::string checkWritten(fs::path const &folder, world_source::package const &written) {
	world_source::package back;
	if (auto const failure{world_source::ReadPackage(folder.string(), back)}; false == failure.empty())
		return std::format("the package written can't be read back: {}", failure);
	// as the writer writes it since 22.12.2026: no key, the text it stands for with "\n"
	if (back.runs != written.runs || back.stands_for != world_source::LfLineEnds(written.stands_for) || back.files != written.files || back.source != written.source
	    || back.key != 0)
		return "the package written doesn't read back the same";
	return {};
}

// the folder written into: a new or an empty one, as the writer removes what else it finds in logic/ and surroundings/ there; one
// which isn't empty only by force, copied first to <out>.previous with its package file as package.eu07.bak: not <out>.bak, the
// name of the editor's copy of a package file, and with no package file the editor (world_source_patch::ScenarioPackages()) would
// take for a package
std::string checkOut(fs::path const &out, bool const force) {
	std::error_code error;
	if (false == fs::exists(out, error))
		return {};
	if (false == fs::is_directory(out, error))
		return std::format("\"{}\" is a file, not a folder", PathText(out));
	if (fs::is_empty(out, error) && !error)
		return {};
	if (false == force)
		return std::format("the folder \"{}\" isn't empty, and the package written there would take the place of what is in it: give a new or an empty folder, "
		                   "or --force, which copies it to \"{}.previous\" first",
		                   PathText(out), PathText(out));
	auto backup{out};
	backup += ".previous";
	if (fs::exists(backup, error))
		return std::format("\"{}\" is there already: move it away first", PathText(backup));
	fs::copy(out, backup, fs::copy_options::recursive, error);
	if (error)
		return std::format("\"{}\" can't be copied to \"{}\": {}", PathText(out), PathText(backup), error.message());
	if (fs::exists(backup / "package.eu07", error))
		fs::rename(backup / "package.eu07", backup / "package.eu07.bak", error);
	if (error)
		return std::format("the package file in \"{}\" can't be renamed: {}", PathText(backup), error.message());
	return {};
}

std::string convert(fs::path const &from, fs::path const &out, bool const binary, bool const force) {
	std::error_code error;
	if (fs::exists(out, error) && fs::equivalent(from, out, error))
		return "the folder written can't be the folder read";
	if (false == fs::is_regular_file(from / "package.eu07", error))
		return std::format("\"{}\" is not a package folder: it has no package.eu07", PathText(from));
	world_source::package package;
	if (auto const failure{world_source::ReadPackage(from.string(), package)}; false == failure.empty())
		return std::format("\"{}\" can't be read: {}", PathText(from), failure);
	if (package.binary == binary)
		return std::format("\"{}\" is of the {} form already", PathText(from), binary ? "binary" : "text");
	if (auto const failure{binary ? std::string{} : textFormRefusal(package)}; false == failure.empty())
		return failure;
	if (auto const failure{checkOut(out, force)}; false == failure.empty())
		return failure;
	package.binary = binary;
	if (auto const failure{world_source::write(out.string(), package)}; false == failure.empty())
		return failure;
	// the key of the run of the package which was there, kept apart, would let a compile take the package written for it
	if (auto const key{KeyFileOf(out)}; force && false == key.empty()) {
		std::error_code removed;
		fs::remove(key, removed);
	}
	return checkWritten(out, package);
}

int fail(std::ostream &errors, std::string_view const text) {
	errors << "eu07-package: " << text << '\n';
	return 1;
}

int usage(std::ostream &errors) {
	errors << HelpText();
	return 2;
}

int show(std::vector<std::string> const &arguments, bool const cat, std::ostream &out, std::ostream &errors) {
	if (arguments.size() != 2)
		return usage(errors);
	Document document;
	if (auto const failure{document.Open(PathOf(arguments[1]))}; false == failure.empty())
		return fail(errors, failure);
	out << (cat ? document.Cat() : document.Describe());
	return 0;
}

// the events of a package, one a line: name, type, where, and why the game's parser doesn't take one; those of a filter only, if given
int listEvents(std::vector<std::string> const &arguments, std::ostream &out, std::ostream &errors) {
	if (arguments.size() != 2 && arguments.size() != 3)
		return usage(errors);
	Document document;
	if (auto const failure{document.Open(PathOf(arguments[1]))}; false == failure.empty())
		return fail(errors, failure);
	auto const &index{document.Events()};
	for (auto const event : index.Filter(arguments.size() == 3 ? arguments[2] : std::string{})) {
		auto const &entry{index.Events()[event]};
		out << std::format("{}\t{}\t{}", entry.statement.name, entry.statement.type, document.RunLabel(entry.source));
		if (false == entry.check.refusal.empty())
			out << std::format("\tnot taken: {}", entry.check.refusal);
		out << '\n';
	}
	return 0;
}

int convertCommand(std::vector<std::string> arguments, bool const binary, std::ostream &out, std::ostream &errors) {
	auto const force{std::erase(arguments, std::string{"--force"}) > 0};
	if (arguments.size() != 3)
		return usage(errors);
	auto const from{PathOf(arguments[1])};
	auto const to{PathOf(arguments[2])};
	try {
		auto const failure{binary ? PackPackage(from, to, force) : UnpackPackage(from, to, force)};
		if (false == failure.empty())
			return fail(errors, failure);
	}
	catch (std::exception const &failure) {
		return fail(errors, failure.what());
	}
	out << std::format("{} \"{}\" into \"{}\".\n", binary ? "Packed" : "Unpacked", PathText(from), PathText(to));
	return 0;
}

} // namespace

fs::path PathOf(std::string_view const argument) {
	return fs::path{std::u8string{argument.begin(), argument.end()}};
}

fs::path ExportFolder(fs::path const &package) {
	auto const scenery{SceneryFolderOf(package)};
	auto name{package.filename()};
	name += ".scm";
	if (scenery.empty())
		return package.parent_path() / name;
	return (scenery / "exported" / package.parent_path().lexically_relative(scenery / "source") / name).lexically_normal();
}

std::string UnpackPackage(fs::path const &package, fs::path const &out, bool const force) {
	return convert(package, out, false, force);
}

std::string PackPackage(fs::path const &text, fs::path const &out, bool const force) {
	return convert(text, out, true, force);
}

std::string HelpText() {
	return "eu07-package: shows and edits the files of the source of the world format of MaSzyna (.eu07; docs/world-format-eu07.md, section 13)\n"
	       "\n"
	       "  eu07-package [<file>]              the window: the tree of the file and its texts, a search, the runs of a package, a stored file\n"
	       "                                     and the index of a scenario edited and saved (Ctrl+S) with the game's writer; the events of\n"
	       "                                     a package listed, edited, added and deleted, each read by the game's parser of the events; the\n"
	       "                                     points of a profile of the rails edited, with a preview of its outline\n"
	       "  eu07-package info <file>           what the file is and holds: its kind, the header of the binary form, what a package file says\n"
	       "  eu07-package cat <file>            its text: of a package file what it says and the text it stands for, of a region file its runs\n"
	       "                                     with their marks, of a stored file its bytes; for diffs (git: diff.eu07.textconv)\n"
	       "  eu07-package events <file> [<text>]  the events of a package (or of a region file): name, type, run, and why the game's parser\n"
	       "                                     doesn't take one; with a text, those whose name, type or a name they refer to holds it\n"
	       "  eu07-package unpack <package> <out>  the package (its folder) in the text form (versions 3 and 4) into the folder out, a new or\n"
	       "                                     an empty one (--force: one which isn't, copied to <out>.previous first)\n"
	       "  eu07-package pack <text> <out>     a package of the text form in the binary form (version 5): unpacked and packed, the same bytes\n"
	       "  eu07-package --register            opens the files .eu07 with this program, for this user (HKCU\\Software\\Classes, Windows)\n"
	       "  eu07-package --unregister          takes that back\n"
	       "  eu07-package --help                this text\n"
	       "\n"
	       "A file is one of: package.eu07 of a package folder (binary or text), a region file (logic/*.eu07, surroundings/*.eu07), a stored\n"
	       "file (source/files/**/*.eu07), the index of a scenario (source/*.scenario.eu07), a profile of the rails\n"
	       "(source/railprofiles/*.eu07). A save keeps the first copy of this session of the\n"
	       "files it replaces: those of a package beside its folder (<folder>.backup/<file>.bak), the others beside them (.bak); before a change of the\n"
	       "version in <folder>.format<version>.backup and .format<version>.bak, which no later save replaces. It refuses an edit of a run\n"
	       "the text form couldn't hold (a line starting with //$x, the last line end taken away) and a file changed on the disk since it was\n"
	       "opened; it doesn't check that a node stays in its region.\n";
}

std::optional<int> RunCommand(std::vector<std::string> const &arguments, fs::path const &program, std::ostream &out, std::ostream &errors) {
	if (arguments.empty())
		return std::nullopt;
	auto const &command{arguments.front()};
	if (command == "--help" || command == "-h" || command == "/?") {
		out << HelpText();
		return 0;
	}
	if (command == "info" || command == "cat")
		return show(arguments, command == "cat", out, errors);
	if (command == "events")
		return listEvents(arguments, out, errors);
	if (command == "unpack" || command == "pack")
		return convertCommand(arguments, command == "pack", out, errors);
	if (command == "--register" || command == "--unregister") {
		if (auto const failure{command == "--register" ? RegisterAssociation(program) : UnregisterAssociation()}; false == failure.empty())
			return fail(errors, failure);
		out << (command == "--register" ? std::format("The files .eu07 open with \"{}\" now.\n", PathText(program)) : std::string{"The files .eu07 aren't opened with eu07-package any more.\n"});
		return 0;
	}
	if (arguments.size() == 1 && false == command.starts_with("-"))
		return std::nullopt;
	return usage(errors);
}

} // namespace package_tool
