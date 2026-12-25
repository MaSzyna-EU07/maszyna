/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the cache of the shapes (<scenario>.shapes.eu07, scene/shapeblocks.h) and the height layer (<scenario>.heights.eu07,
// scene/heightlayer.h) carry in their header the source hash of the logic cache they were made with, and a load takes them only
// with that very logic cache. when the editor patches the logic cache after a save (docs/world-format-eu07.md, section 10, E2), the
// new logic cache has a new source hash, while the shapes and the heights stay what a full build would make of them as long as the
// edits touched no shape and no terrain: their header is then given the new source hash, and nothing else of them changes. where they
// are indexes of files shared with other scenarios (scene/sharedcache.h), only the index is given it: a shared file holds its key, no
// source hash of a logic cache, so the re-stamp refuses it as foreign and the other scenarios keep reading it

#include "scene/scenerytext.h"

#include <cstdint>
#include <filesystem>
#include <functional>
#include <optional>
#include <span>
#include <string>
#include <string_view>

namespace scene::cache_stamp {

// the text of a template file, by its name as an include directive gives it; nothing when it can't be read
using TemplateReader = std::function<std::optional<std::string>( std::string_view File )>;

// whether the edits of a save leave the cache of the shapes and the height layer as a full build would make them, those edits having
// been taken into the logic cache already. they do when every edit is a comment line of editor data, or a definition of a node of a kind
// whose load puts no shape into the region before the cache of the shapes is written (a model with a range from 0 up, a track, a
// traction wire or power source, a memory cell, an event launcher, a sound, a vehicle), or an include of a template whose text holds
// only such definitions (ReadTemplate). a shape, a model of 3d terrain (a negative range), a range or kind given by a parameter, an
// include within the template, an edit with no text, or other text refuse it. returns: the empty string when they do, the reason why
// not otherwise
// only the text an edit put in is looked at, not the text it replaced. that is enough only because the logic patch
// (world/worldlogicpatch.h), which the edits have passed, lets through nothing but numbers changed with the same tokens: the edit keeps
// the kind of its node, and a model of 3d terrain edited isn't on the tape, so that the patch refuses it. a logic patch which lets more
// through needs the old text looked at here too, or the re-stamp keeps shapes a full build would drop
std::string Refusal( std::span<SaveEdit const> Edits, TemplateReader const &ReadTemplate );

// what became of a cache file given the new source hash
enum class Outcome {
    restamped, // it holds the new source hash now (or did already)
    absent, // there's no such file
    foreign, // it isn't a cache file, or it wasn't made with the logic cache replaced: left as it is
    failed // it couldn't be written: left as it was, or removed rather than left with a header cut short
};

struct Result {
    Outcome outcome { Outcome::failed };
    std::string reason; // for anything but restamped
};

// gives the cache file the source hash Newsource in place of Oldsource (world_cache::source_hash_offset), every other byte left as it
// is: in place, with a single write of its 8 bytes within the first sector of the file, which a reader holding the file open (the game)
// sees whole either way; where the file can't be written in place, through a temporary copy next to it which then replaces it. on
// Windows a file another process holds open for reading (as the game does) is written in place, while a copy can't replace it. a file
// whose engine hash isn't Engine, of another build, is foreign and left as it is: a load refuses it whatever its source hash
Result Restamp( std::filesystem::path const &File, std::uint64_t Engine, std::uint64_t Oldsource, std::uint64_t Newsource );

// both files of the logic cache replaced, given its new source hash (Restamp()). the height layer first, and the cache of the shapes
// only when that didn't fail: a load re-records the logic cache when the cache of the shapes isn't current and writes both files anew
// then, while a current cache of the shapes with a stale height layer would leave the far terrain undrawn until the next full build
struct TiedResult {
    Result heights;
    Result shapes;
};
// the two files, each with the engine hash of the build the load takes it of
struct TiedFiles {
    std::string shapes;
    std::uint64_t shapesEngine { 0 };
    std::string heights;
    std::uint64_t heightsEngine { 0 };
};
TiedResult RestampTied( TiedFiles const &Files, std::uint64_t Oldsource, std::uint64_t Newsource );

// the caches tied to the logic cache patched, as the load of the scenario has them
struct TiedCaches {
    bool shapes { false }; // the logic cache was written with world.terrain, and the cache of the shapes with it
    bool heights { false }; // and the height layer with them (world.terrain.heights or gfx.terrain.far)
    // the scenery has terrain to make the height layer of: a load of one with neither terrain files nor heightmap terrain writes none
    bool terrain { true };
    TiedFiles files;
    std::uint64_t oldSource { 0 };
    std::uint64_t newSource { 0 };
};
struct AfterPatch {
    // empty when the tied caches are current: none is tied, or they were given the new source hash, the height layer where one is
    // made; the reason otherwise
    std::string stale;
    // what became of the files, when they were given the new source hash
    std::optional<TiedResult> files;
};
// the caches tied to the logic cache given its new source hash after the patch (RestampTied()), when the edits of the save leave them
// as a full build would make them (Refusal()). nothing is done when none is tied
AfterPatch RestampAfterPatch( TiedCaches const &Caches, std::span<SaveEdit const> Edits, TemplateReader const &ReadTemplate );

} // namespace scene::cache_stamp
