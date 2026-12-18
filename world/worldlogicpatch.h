/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "world/worldlogiccache.h"

// the logic cache of a scenario patched in place after a save of the editor, from the edits the save made (docs/world-format-eu07.md,
// section 10, E2): the shared segments and the tapes of the scenario which hold an edited file are patched (world/worldtapepatch.h),
// the statement table follows them, the stamps of the files written and the source hash are made anew, and the cache of the scenario is
// written through a temporary file, which is the point the patch is made at. whatever can't be shown to give the cache a full build
// would write is refused, and nothing is written then: the edit of a statement other than of its numbers, an addition, a deletion, an
// include changed, a cache which isn't that of the text the save started from
namespace world_logic_patch {

// what an edit of the save concerns, as far as the patch goes
enum class EditKind {
	// the definition of a node, changed
	node,
	// a comment line of editor data ("//$c" and the like)
	mark,
	// the directive of an include of a template, its parameters changed
	include,
	// anything else: a node added or removed, an include added, removed or merged, a shape, other text added
	other
};

// a span of the file replaced by the save: the bytes [begin, end) of its text before, and the text in their place
struct Edit {
	std::int64_t begin{0};
	std::int64_t end{0};
	std::string text;
	EditKind kind{EditKind::other};
	// where the node the edit defines is after it, on the plane (x, z), for a node edit; none when it isn't known, which refuses the
	// edit of a node of a region
	std::optional<std::array<double, 2>> location;
};

// a file the save wrote: its name as the tape has it (the folder of the sceneries and the name relative to it), its text before and
// after, and the edits which make the one of the other, in the order of the file
struct FileEdits {
	std::string file;
	std::string before;
	std::string after;
	std::vector<Edit> edits;
};

struct Request {
	// the logic cache of the scenario: its folder holds the folder of the shared segments
	std::string cacheFile;
	// the folder of the sceneries, which the parser opens the includes of an edited statement from
	std::string sceneryFolder;
	std::uint64_t engine{0};
	// the settings the cache may have been written with: the patch keeps the one whose source hash the cache has
	std::vector<world_logic_cache::load_settings> settings;
	bool loadTraction{true};
	std::vector<FileEdits> files;
};

// what a patch did, for the log
struct Outcome {
	std::size_t segments{0};
	std::size_t patched{0};
	std::size_t bytes{0};
	std::size_t statements{0};
	double readSeconds{0.0};
	double patchSeconds{0.0};
	double writeSeconds{0.0};
	// the source hash of the cache written, and of the one before
	std::uint64_t source{0};
	std::uint64_t previousSource{0};
	// the settings the cache was written with, which gave the source hash
	world_logic_cache::load_settings settings;
};

// why the edits can't be patched by their kinds, before anything is read; the empty string when they may be
std::string KindRefusal(std::vector<FileEdits> const &Files);

// the baseline of the patch: every file written by the save is in the cache, stamped with its text before the save, every other file
// is as its stamp says, and the source hash of the cache is that of one of the settings. Indices: of the files written, among those of
// the cache; Settings: the settings which give the source hash. returns the empty string when the cache is the one the patch starts
// from, the reason why not otherwise
std::string CheckBaseline(world_logic_cache::split_blocks const &Blocks, Request const &Request, std::vector<std::size_t> &Indices, world_logic_cache::load_settings &Settings);

// the segments of the cache whose tapes hold any of the files of the indices, in their order
std::vector<std::size_t> SegmentsOf(world_logic_cache::split_blocks const &Blocks, std::vector<std::size_t> const &Indices);

// patches the cache after the save. returns the empty string when it was patched and written, the reason of the refusal otherwise,
// with nothing written
std::string Patch(Request const &Request, Outcome &Outcome);

} // namespace world_logic_patch
