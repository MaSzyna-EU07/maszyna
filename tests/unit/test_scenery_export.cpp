#include "stdafx.h"
#include "doctest.h"

#include "scratch.h"
#include "simulation/sceneryexport.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <sstream>
#include <string>

#ifndef _WIN32
#include <unistd.h>
#endif

// the export of the scenery from the editor: a file which can't be written is told of, and the previous export stays
namespace {

std::string content_of(std::filesystem::path const &Path) {
	std::ifstream file{Path};
	return {std::istreambuf_iterator<char>{file}, std::istreambuf_iterator<char>{}};
}

constexpr std::array names{"a_export_dirty.scm", "a_export.scm", "a_export.ctr"};

// the texts of a new export and its files in the folder
struct new_export {
	explicit new_export(test::scratch_folder const &Folder) {
		for (std::size_t i = 0; i < names.size(); ++i) {
			texts[i] << "new " << names[i] << '\n';
			files[i] = {Folder.path(names[i]), &texts[i]};
		}
	}
	new_export(new_export const &) = delete;
	new_export &operator=(new_export const &) = delete;

	std::string write() const { return simulation::WriteExported(files); }

	std::array<std::ostringstream, names.size()> texts;
	std::array<simulation::ExportedFile, names.size()> files{};
};

void old_export(test::scratch_folder const &Folder) {
	for (auto const *name : names)
		Folder.write(name, "old");
}

// no file is left written aside
bool no_leftovers(test::scratch_folder const &Folder) {
	return std::ranges::none_of(std::filesystem::directory_iterator{Folder.root()}, [](auto const &Entry) { return Entry.path().extension() == ".tmp"; });
}

} // namespace

TEST_CASE("the files of an export take the place of the previous ones") {
	test::scratch_folder const folder{"scenery_export"};
	old_export(folder);
	CHECK(new_export{folder}.write().empty());
	for (auto const *name : names) {
		CAPTURE(name);
		CHECK(content_of(folder.path(name)) == std::format("new {}\n", name));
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
	auto const &locked{folder.root()};
#endif
	std::filesystem::permissions(locked, writing, std::filesystem::perm_options::remove);
	auto const failed{new_export{folder}.write()};
	std::filesystem::permissions(locked, owner_write, std::filesystem::perm_options::add);
	CHECK(failed == folder.path("a_export_dirty.scm"));
	for (auto const *name : names) {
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
	CHECK(new_export{folder}.write() == folder.path("a_export.scm"));
	CHECK(content_of(folder.path("a_export.ctr")) == "old");
	CHECK(no_leftovers(folder));
}

TEST_CASE("a text which failed while it was composed isn't written") {
	test::scratch_folder const folder{"scenery_export_cut"};
	old_export(folder);
	new_export cut{folder};
	cut.texts[0].setstate(std::ios::badbit);
	CHECK(cut.write() == folder.path("a_export_dirty.scm"));
	CHECK(content_of(folder.path("a_export_dirty.scm")) == "old");
}
