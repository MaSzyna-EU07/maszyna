/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstdint>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

#include "world/worldlogiccache.h"
#include "world/worldsource.h"

// the packages of the source of the world format (world/worldsource.h) patched in place of being split anew, after an edit of the
// scenery which changed only numbers and comments (docs/world-format-eu07.md, section 10, E2). a package holds the statements of its
// maps copied byte for byte from their files: the bytes an edit replaced are replaced in the region file which holds them, the stamps
// of the edited files and the source hash are made anew, and the rest stays as it was. the patched package is the one a split of the
// edited text writes, byte for byte, but for its key, which is left out (0): the key is a hash of the whole run on the tape and of what
// each of its statements made of the surroundings, which the package doesn't hold, and a package with no key is never taken over by
// the next split (earlier_package()), so it can't stand for a run it wasn't made of
namespace world_source_patch {

// a span of a file replaced: the bytes [begin, end) of its text before the edit, and the text in their place
struct Edit {
	std::int64_t begin{0};
	std::int64_t end{0};
	std::string text;
	// of an edit of the numbers of a statement: the x and the z the loader places it by after the edit (the location of the node; of a
	// template instance, that of the first node or shape it inserts), none if it isn't known. such a statement stays in its tile of the
	// surroundings, or its region of the logic, only if this is in it, a metre off its edges at least
	std::optional<glm::dvec2> placement;
};

// the edits of one file: its name as the packages name their files (package::files, as the tape names it), its whole text before
// them, the spans replaced, by their beginnings and not overlapping, and its stamp as saved
struct EditedFile {
	std::string file;
	std::string before;
	std::vector<Edit> edits;
	world_logic_cache::file_stamp stamp;
};

// what PatchPackage() changed in a package
struct PackageChange {
	// the package holds an edited file or the text it stands for was edited, so that it has to be written anew
	bool changed{false};
	// the regions whose runs were patched, of the surroundings or not, the only files of regions to be written (world_source::write())
	std::set<std::pair<bool, std::uint64_t>> regions;
};

// patches the package after the edits of the files. scenario: the scenario file, as the tape names it, whose edits concern the package
// only inside the text it stands for. settings: those the package was made with, checked against its source hash. change: what has
// to be written anew. an edit is patched when
// it changes only numbers and comments, its lines are found once in its file and once in the package, and a statement edited stays
// in its region and its tile. returns the empty string on success, the reason why the package can't be patched otherwise, the package
// then as it was
std::string PatchPackage(world_source::package &package, std::vector<EditedFile> const &files, std::string_view scenario, world_logic_cache::load_settings const &settings, PackageChange &change);
// whether the edits concern the package of the header (read_header()): an edited file is of the package, or the scenario file was
// edited inside the text the package stands for. true too when that can't be told, so that PatchPackage() gives the reason
bool Concerns(world_source::package const &header, std::vector<EditedFile> const &files, std::string_view scenario);

// the folders of the packages of the scenario in the folder of the sceneries (its folder source/): those holding a package file whose
// text they stand for the scenario holds (scenarioText). Error tells why the folder source/ couldn't be read
std::vector<std::string> ScenarioPackages(std::string const &sceneryFolder, std::string_view scenarioText, std::string &Error);
// what PatchPackages() did
struct PatchCounts {
	// patched and written anew
	std::size_t patched{0};
	// of the scenario, but not concerned by the edits
	std::size_t unchanged{0};
};
// the packages of the scenario in the folder of the sceneries (its folder source/), those whose text they stand for the scenario file
// holds, patched after the edits (PatchPackage()) and written anew where they changed (world_source::write()). scenarioText: the text
// of the scenario file before the edits. returns the empty string on success, the reason of the failure otherwise; a refusal leaves all
// the packages as they were, a write which fails those written before it patched
std::string PatchPackages(std::string const &sceneryFolder, std::string_view scenario, std::string_view scenarioText, std::vector<EditedFile> const &files, world_logic_cache::load_settings const &settings, PatchCounts *counts = nullptr);

} // namespace world_source_patch
