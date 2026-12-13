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

#include "scene/cachestamp.h"
#include "scene/heightlayer.h"
#include "scene/scenelayers.h"
#include "scene/scenerytext.h"
#include "scene/shapeblocks.h"
#include "simulation/simulation.h"
#include "simulation/simulationstateserializer.h"
#include "utilities/Globals.h"
#include "utilities/utilities.h"
#include "vehicle/DynObj.h"
#include "world/Track.h"
#include "world/worldlogicpatch.h"

#include <chrono>
#include <format>
#include <fstream>
#include <iterator>
#include <optional>
#include <span>
#include <string_view>

namespace editor_direct_cache {

namespace {

// a track this close to a vehicle of the scenery may place it elsewhere once edited, and the regions a load by regions starts with go
// by the places of the vehicles [m]
constexpr double vehicleReach{2000.0};

// what the steps after the logic cache get: the request of its patch, with the files and the edits of the save, and how it went
struct AfterLogic {
    world_logic_patch::Request const &request;
    world_logic_patch::Outcome const &logic;
    std::span<scene::SaveEdit const> edits;
};

// the text of a template of the scenery, by its name in an include directive; nothing when it can't be read
std::optional<std::string> templateText(std::string_view const File) {
    std::ifstream input(FileOnDisk(Global.asCurrentSceneryPath + std::string{File}), std::ios::binary);
    if (false == input.is_open()) {
        return std::nullopt;
    }
    return std::string{std::istreambuf_iterator<char>{input}, std::istreambuf_iterator<char>{}};
}

std::string_view outcomeText(scene::cache_stamp::Outcome const Outcome) {
    using enum scene::cache_stamp::Outcome;
    switch (Outcome) {
    case restamped:
        return "given it";
    case absent:
        return "none";
    case foreign:
        return "not made with the logic cache patched";
    default:
        return "not written";
    }
}

// E: the cache of the shapes and the height layer made with the logic cache before the patch are given its new source hash, when the
// edits of the save leave them as a full build would make them (scene/cachestamp.h). returns the empty string when the cache of the
// shapes is current then, the reason otherwise
std::string restampShapes(AfterLogic const &Patched) {
    auto const start{std::chrono::steady_clock::now()};
    if (auto const refusal{scene::cache_stamp::Refusal(Patched.edits, templateText)}; false == refusal.empty()) {
        auto const reason{std::format("the caches of the shapes and the heights aren't given the new source hash: {}", refusal)};
        WriteLog("Editor: " + reason);
        return reason;
    }
    // named as the logic cache patched is
    auto const chosentrainsets{false == Patched.request.settings.front().trainset_overrides.empty()};
    auto const shapesfile{FileOnDiskToWrite(scene::shape_blocks::FileName(Global.asCurrentSceneryPath, Global.SceneryFile, chosentrainsets))};
    auto const heightsfile{FileOnDiskToWrite(scene::height_layer::FileName(Global.asCurrentSceneryPath, Global.SceneryFile, chosentrainsets))};
    auto const result{scene::cache_stamp::RestampTied(shapesfile, heightsfile, Patched.logic.previousSource, Patched.logic.source)};
    auto const describe = [](scene::cache_stamp::Result const &Result) {
        return Result.reason.empty() ? std::string{outcomeText(Result.outcome)} : std::format("{}, {}", outcomeText(Result.outcome), Result.reason);
    };
    WriteLog(std::format(R"(Editor: the new source hash of the logic cache, {:016x}: the cache of the shapes "{}" {}; the height layer "{}" {}; {:.3f} s)", Patched.logic.source, shapesfile,
        describe(result.shapes), heightsfile, describe(result.heights), std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count()));
    if (result.shapes.outcome != scene::cache_stamp::Outcome::restamped || result.heights.outcome == scene::cache_stamp::Outcome::failed) {
        return "the cache of the shapes isn't current";
    }
    return {};
}

// the steps after the logic cache is patched, in their order: the packages of the source (D), then the headers of the cache of the shapes
// and of the height layer (E). each makes its caches current or refuses; a refusal leaves the caches to the compiler. the logic cache
// is current either way, being what a full build writes. returns the empty string once every cache is current, the reason otherwise
std::string afterLogic(AfterLogic const &Patched) {
    std::string reason{"the packages of the source aren't patched by the editor yet"};
    if (auto const shapes{restampShapes(Patched)}; false == shapes.empty()) {
        reason += "; " + shapes;
    }
    return reason;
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

// why the edit of the track can't be patched: a vehicle of the scenery near it, which it may move
std::string trackRefusal(TTrack const &Track) {
    auto const reach{static_cast<double>(Track.radius()) + vehicleReach};
    for (auto const *vehicle : simulation::Vehicles.sequence()) {
        if (vehicle != nullptr && glm::distance(vehicle->GetPosition(), Track.location()) < reach) {
            return std::format(R"(the track "{}" is near the vehicle "{}")", Track.name(), vehicle->name());
        }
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
    auto const after{afterLogic({request, logic, Saved.edits})};
    outcome.complete = after.empty();
    outcome.text = std::format(
        "the logic cache patched in {:.2f} s (read and checked {:.2f} s, patched {:.2f} s, written {:.2f} s; {} of {} segments, {} bytes){}", secondsSince(start), logic.readSeconds,
        logic.patchSeconds, logic.writeSeconds, logic.patched, logic.segments, logic.bytes, after.empty() ? std::string{} : std::format("; {}", after));
    return outcome;
}

} // namespace editor_direct_cache
