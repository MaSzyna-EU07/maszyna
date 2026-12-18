/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/editordirectcache.h"

#include "scene/scenelayers.h"
#include "scene/scenerytext.h"
#include "simulation/simulation.h"
#include "simulation/simulationstateserializer.h"
#include "utilities/Globals.h"
#include "utilities/utilities.h"
#include "vehicle/DynObj.h"
#include "world/Track.h"
#include "world/worldlogicpatch.h"

#include <algorithm>
#include <chrono>
#include <format>
#include <span>

namespace editor_direct_cache {

namespace {

// what the steps after the logic cache get: the request of its patch, with the files and the edits of the save, and how it went
struct AfterLogic {
    world_logic_patch::Request const &request;
    world_logic_patch::Outcome const &logic;
};

// the steps after the logic cache is patched, in their order: the packages of the source (D), then the headers of the cache of the shapes
// and of the height layer (E). each makes its caches current or refuses; a refusal leaves the caches to the compiler. the logic cache
// is current either way, being what a full build writes. returns the empty string once every cache is current, the reason otherwise
std::string afterLogic(AfterLogic const &Patched) {
    static_cast<void>(Patched);
    return "the packages of the source and the caches of the shapes aren't patched by the editor yet";
}

world_logic_patch::EditKind kindOf(scene::SaveEdit const &Edit) {
    using enum scene::SaveEditKind;
    switch (Edit.kind) {
    case node:
        return world_logic_patch::EditKind::node;
    case mark:
        return world_logic_patch::EditKind::mark;
    case include:
        return Edit.instance != 0 ? world_logic_patch::EditKind::include : world_logic_patch::EditKind::other;
    default:
        return world_logic_patch::EditKind::other;
    }
}

// why the edit of the track can't be patched: a vehicle of the scenery, which it may place elsewhere. a consist is placed from the track
// its trainset names along the tracks joined to it, and the edit may change those joins where the track was as well as where it is; the
// place it was isn't known after the save, and the editor's vehicles needn't stand where the scenery starts them. so with any vehicle in
// the scenery the track is left to the compiler. the tracks of a template are left to it by the patch, as statements of a region
std::string trackRefusal(TTrack const &Track) {
    if (std::ranges::any_of(simulation::Vehicles.sequence(), [](TDynamicObject const *Vehicle) { return Vehicle != nullptr; })) {
        return std::format(R"(the track "{}" may move the vehicles of the scenery)", Track.name());
    }
    return {};
}

world_logic_patch::Edit editOf(scene::SaveEdit const &Saved, std::string &Refusal) {
    world_logic_patch::Edit edit;
    edit.begin = static_cast<std::int64_t>(Saved.begin);
    edit.end = static_cast<std::int64_t>(Saved.end);
    edit.text = Saved.text;
    edit.kind = kindOf(Saved);
    if (Saved.node == nullptr) {
        return edit;
    }
    edit.location = std::array{Saved.node->location().x, Saved.node->location().z};
    if (auto const *track{dynamic_cast<TTrack const *>(Saved.node)}; track != nullptr && Refusal.empty()) {
        Refusal = trackRefusal(*track);
    }
    return edit;
}

// the request of the patch of the logic cache from what the save did. returns the empty string when it was made, the reason why not
std::string makeRequest(scene::save_result const &Saved, world_logic_patch::Request &Request) {
    if (Saved.edits.empty() || Saved.before.size() != Saved.files.size()) {
        return "the save gave no edits";
    }
    Request.sceneryFolder = Global.asCurrentSceneryPath;
    Request.engine = simulation::state_serializer::logic_cache_engine();
    Request.loadTraction = Global.bLoadTraction;
    // the settings the compiler writes the cache with, with the binary terrain file or without, and those of a load with the shapes in
    // the cache of the shapes
    for (auto const terrainblocks : {false, true}) {
        for (auto const binaryterrain : {false, true}) {
            Request.settings.push_back(simulation::state_serializer::logic_cache_settings(binaryterrain, terrainblocks));
        }
    }
    auto const chosentrainsets{false == Request.settings.front().trainset_overrides.empty()};
    Request.cacheFile = FileOnDiskToWrite(world_logic_cache::file_name(Global.asCurrentSceneryPath, Global.SceneryFile, chosentrainsets));
    std::string refusal;
    std::span<scene::SaveEdit const> remaining{Saved.edits};
    for (std::size_t index = 0; index < Saved.files.size(); ++index) {
        auto &file{Request.files.emplace_back()};
        file.file = Global.asCurrentSceneryPath + Saved.files[index];
        file.before = Saved.before[index];
        auto const count{static_cast<std::size_t>(std::ranges::find_if(remaining, [&Saved, index](scene::SaveEdit const &Edit) { return Edit.file != Saved.files[index]; }) - remaining.begin())};
        auto const edits{remaining.first(count)};
        remaining = remaining.subspan(count);
        auto after{scene::ApplyEdits(file.before, edits)};
        if (false == after.has_value()) {
            return std::format(R"(the edits of "{}" don't make its text)", Saved.files[index]);
        }
        file.after = std::move(*after);
        for (auto const &edit : edits) {
            file.edits.push_back(editOf(edit, refusal));
        }
    }
    if (false == remaining.empty()) {
        return "the edits aren't in the order of the files";
    }
    return refusal;
}

double secondsSince(std::chrono::steady_clock::time_point const Start) {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - Start).count();
}

} // namespace

Outcome Run(scene::save_result const &Saved, bool const Compiling) {

    Outcome outcome;
    auto const start{std::chrono::steady_clock::now()};
    if (Compiling) {
        outcome.text = "the caches aren't patched, the compiler still runs";
        return outcome;
    }
    world_logic_patch::Request request;
    world_logic_patch::Outcome logic;
    auto refusal{makeRequest(Saved, request)};
    if (refusal.empty()) {
        refusal = world_logic_patch::Patch(request, logic);
    }
    if (false == refusal.empty()) {
        outcome.text = std::format("the logic cache isn't patched ({}), {:.2f} s", refusal, secondsSince(start));
        return outcome;
    }
    outcome.patched = true;
    auto const after{afterLogic({request, logic})};
    outcome.complete = after.empty();
    outcome.text = std::format(
        "the logic cache patched in {:.2f} s (read and checked {:.2f} s, patched {:.2f} s, written {:.2f} s; {} of {} segments, {} bytes){}", secondsSince(start), logic.readSeconds,
        logic.patchSeconds, logic.writeSeconds, logic.patched, logic.segments, logic.bytes, after.empty() ? std::string{} : std::format("; {}", after));
    return outcome;
}

} // namespace editor_direct_cache
