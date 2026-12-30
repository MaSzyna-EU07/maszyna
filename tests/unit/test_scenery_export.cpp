#include "stdafx.h"
#include "doctest.h"

#include "scratch.h"
#include "simulation/sceneryexport.h"

#include <array>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <string_view>

#ifndef _WIN32
#include <unistd.h>
#endif

// the export of the scenery from the editor: a file which can't be written is told of, and the previous export stays
namespace {

std::string content_of(std::filesystem::path const &Path) {
	std::ifstream file{Path};
	return {std::istreambuf_iterator<char>{file}, std::istreambuf_iterator<char>{}};
}

std::array<simulation::ExportedFile, 3> new_export(test::scratch_folder const &Folder) {
	std::array<simulation::ExportedFile, 3> files;
	auto const fill = [&Folder](simulation::ExportedFile &File, std::string const &Name) {
		File.path = Folder.path(Name);
		File.text << "new " << Name << '\n';
	};
	fill(files[0], "a_export_dirty.scm");
	fill(files[1], "a_export.scm");
	fill(files[2], "a_export.ctr");
	return files;
}

void old_export(test::scratch_folder const &Folder) {
	for (auto const *name : {"a_export_dirty.scm", "a_export.scm", "a_export.ctr"})
		Folder.write(name, "old");
}

// no file is left written aside
bool no_leftovers(test::scratch_folder const &Folder) {
	for (auto const &entry : std::filesystem::directory_iterator{Folder.root()}) {
		if (entry.path().extension() == ".tmp")
			return false;
	}
	return true;
}

} // namespace

TEST_CASE("the files of an export take the place of the previous ones") {
	test::scratch_folder const folder{"scenery_export"};
	old_export(folder);
	CHECK(simulation::WriteExported(new_export(folder)).empty());
	for (std::string const name : {"a_export_dirty.scm", "a_export.scm", "a_export.ctr"}) {
		CAPTURE(name);
		CHECK(content_of(folder.path(name)) == "new " + name + "\n");
	}
	CHECK(no_leftovers(folder));
}

TEST_CASE("an export into a folder which can't be written to names the file and leaves the previous export") {
	test::scratch_folder const folder{"scenery_export_read_only"};
	old_export(folder);
	using enum std::filesystem::perms;
	constexpr auto writing{owner_write | group_write | others_write};
#ifdef _WIN32
	// the attribute of a folder doesn't keep files out of it on Windows, that of a file keeps the file
	std::filesystem::path const locked{folder.path("a_export_dirty.scm")};
#else
	// nothing is kept from the superuser, as in the containers of some builds
	if (geteuid() == 0)
		return;
	auto const locked{folder.root()};
#endif
	std::filesystem::permissions(locked, writing, std::filesystem::perm_options::remove);
	auto const failed{simulation::WriteExported(new_export(folder))};
	std::filesystem::permissions(locked, owner_write, std::filesystem::perm_options::add);
	CHECK(failed == folder.path("a_export_dirty.scm"));
	for (auto const *name : {"a_export_dirty.scm", "a_export.scm", "a_export.ctr"}) {
		CAPTURE(name);
		CHECK(content_of(folder.path(name)) == "old");
	}
	CHECK(no_leftovers(folder));
}

TEST_CASE("an export stops at the file which can't be written") {
	test::scratch_folder const folder{"scenery_export_stops"};
	folder.write("a_export.ctr", "old");
	// a folder with something in it can't be replaced by a file
	folder.write("a_export.scm/inside.txt", "x");
	CHECK(simulation::WriteExported(new_export(folder)) == folder.path("a_export.scm"));
	CHECK(content_of(folder.path("a_export.ctr")) == "old");
	CHECK(no_leftovers(folder));
}

TEST_CASE("a text which failed while it was composed isn't written") {
	test::scratch_folder const folder{"scenery_export_cut"};
	old_export(folder);
	auto files{new_export(folder)};
	files[0].text.setstate(std::ios::badbit);
	CHECK(simulation::WriteExported(files) == folder.path("a_export_dirty.scm"));
	CHECK(content_of(folder.path("a_export_dirty.scm")) == "old");
}
