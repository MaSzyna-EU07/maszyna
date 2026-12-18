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

#include "editor/editorTerrainStreamer.hpp"
#include "scene/cachestamp.h"
#include "scene/heightlayer.h"
#include "scene/scenelayers.h"
#include "scene/sceneterrain.h"
#include "scene/scenerytext.h"
#include "scene/shapeblocks.h"
#include "simulation/simulation.h"
#include "simulation/simulationstateserializer.h"
#include "utilities/Globals.h"
#include "utilities/utilities.h"
#include "vehicle/DynObj.h"
#include "world/Track.h"
#include "world/worldlogicpatch.h"
#include "world/worldsourcepatch.h"

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

namespace editor_direct_cache {

namespace {

// what the steps after the logic cache get: the request of its patch, with the files and the edits of the save, and how it went
struct AfterLogic {
    world_logic_patch::Request const &request;
    world_logic_patch::Outcome const &logic;
    std::span<scene::SaveEdit const> edits;
};

double secondsSince(std::chrono::steady_clock::time_point const Start) {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - Start).count();
}

// the edits of the save as the patch of the packages takes them: the files with their texts before, their stamps as saved and the
// places of the nodes edited
std::vector<world_source_patch::EditedFile> packageEdits(world_logic_patch::Request const &Request) {
    std::vector<world_source_patch::EditedFile> files;
    files.reserve(Request.files.size());
    for (auto const &file : Request.files) {
        auto &edited{files.emplace_back()};
        edited.file = file.file;
        edited.before = file.before;
        edited.stamp = world_logic_cache::stamp_files({file.file}).front();
        for (auto const &edit : file.edits) {
            auto &patch{edited.edits.emplace_back()};
            patch.begin = edit.begin;
            patch.end = edit.end;
            patch.text = edit.text;
            if (edit.location.has_value()) {
                patch.placement = glm::dvec2{(*edit.location)[0], (*edit.location)[1]};
            }
        }
    }
    return files;
}

// the packages of the source of the scenario patched after the edits (world/worldsourcepatch.h), with the settings they're made with:
// those of a load with world.source, which reads them, and of the compiler, which writes them. so without world.terrain, which such a
// load never has, whatever the logic cache was written with, and without the text put ahead of the scenario and its trainsets, which
// the compiler leaves out of the packages; with the binary terrain file or without, whichever gives the source hash of the packages
// (a refusal writes nothing). returns the empty string when every package is current, the reason why not otherwise
std::string patchPackages(world_logic_patch::Request const &Request, std::string &Done) {
    auto const start{std::chrono::steady_clock::now()};
    auto const scenario{Request.sceneryFolder + Global.SceneryFile};
    std::string scenarioText;
    if (auto const edited{std::ranges::find(Request.files, scenario, &world_logic_patch::FileEdits::file)}; edited != Request.files.end()) {
        scenarioText = edited->before;
    }
    else {
        std::ifstream file{FileOnDisk(scenario), std::ios_base::binary};
        scenarioText.assign(std::istreambuf_iterator<char>{file}, std::istreambuf_iterator<char>{});
        if (false == file.is_open() || file.bad()) {
            return "the scenario file can't be read for the packages of the source";
        }
    }
    auto const edits{packageEdits(Request)};
    std::vector<std::string> failures;
    for (auto settings : Request.settings) {
        if (settings.terrain) {
            continue;
        }
        settings.prepend.clear();
        settings.trainset_overrides.clear();
        world_source_patch::PatchCounts counts;
        auto failure{world_source_patch::PatchPackages(Request.sceneryFolder, scenario, scenarioText, edits, settings, &counts)};
        if (failure.empty()) {
            Done = std::format("; {} packages of the source patched in {:.3f} s, {} not concerned", counts.patched, secondsSince(start), counts.unchanged);
            return {};
        }
        if (std::ranges::find(failures, failure) == failures.end()) {
            failures.push_back(std::move(failure));
        }
    }
    std::string reasons;
    for (auto const &failure : failures) {
        reasons += reasons.empty() ? failure : "; " + failure;
    }
    return std::format("the packages of the source aren't patched ({})", reasons);
}

// the text of a template of the scenery, by its name in an include directive; nothing when it can't be read
std::optional<std::string> templateText(std::string_view const File) {
    std::ifstream input(FileOnDisk(Global.asCurrentSceneryPath + std::string{File}), std::ios::binary);
    if (false == input.is_open()) {
        return std::nullopt;
    }
    return std::string{std::istreambuf_iterator<char>{input}, std::istreambuf_iterator<char>{}};
}

// whether the scenery has terrain a height layer is made of (scene::basic_region::StoreHeights()): a file named by a terrain directive, a
// terrain file among its files (height_layer::TerrainFile()), a file of the binary terrain, whose shapes aren't told apart here, or packs
// of heightmap terrain. a load of a scenery with none of them writes no height layer
bool sceneryTerrain() {
    if (false == scene::terrain_file::references().empty()) {
        return true;
    }
    for (std::size_t index = 1; index <= scene::Layers.size(); ++index) {
        if (auto const &layer{scene::Layers.layer(static_cast<scene::layer_handle>(index))}; layer.binary || scene::height_layer::TerrainFile(layer.name)) {
            return true;
        }
    }
    if (false == EditorTerrain.active()) {
        return false;
    }
    std::error_code error;
    std::filesystem::directory_iterator item{EditorTerrain.directory(), error};
    for (; false == static_cast<bool>(error) && item != std::filesystem::directory_iterator{}; item.increment(error)) {
        if (item->path().extension() == ".tch") {
            return true;
        }
    }
    // a folder which can't be read may hold packs
    return static_cast<bool>(error) && error != std::errc::no_such_file_or_directory;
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
// edits of the save leave them as a full build would make them (scene/cachestamp.h). returns the empty string when they're current
// then, or when none goes with the logic cache (written without world.terrain), the reason otherwise
std::string restampShapes(AfterLogic const &Patched) {
    auto const &settings{Patched.logic.settings};
    if (false == settings.terrain) {
        return {};
    }
    auto const start{std::chrono::steady_clock::now()};
    // named as the logic cache patched is
    auto const chosentrainsets{false == Patched.request.settings.front().trainset_overrides.empty()};
    scene::cache_stamp::TiedCaches caches;
    caches.shapes = settings.terrain;
    caches.heights = settings.terrain_heights;
    caches.terrain = sceneryTerrain();
    caches.files.shapes = FileOnDiskToWrite(scene::shape_blocks::FileName(Global.asCurrentSceneryPath, Global.SceneryFile, chosentrainsets));
    caches.files.shapesEngine = simulation::state_serializer::ShapeCacheEngine();
    caches.files.heights = FileOnDiskToWrite(scene::height_layer::FileName(Global.asCurrentSceneryPath, Global.SceneryFile, chosentrainsets));
    caches.files.heightsEngine = simulation::state_serializer::HeightLayerEngine();
    caches.oldSource = Patched.logic.previousSource;
    caches.newSource = Patched.logic.source;
    auto const after{scene::cache_stamp::RestampAfterPatch(caches, Patched.edits, templateText)};
    if (false == after.files.has_value()) {
        WriteLog("Editor: " + after.stale);
        return after.stale;
    }
    auto const describe = [](scene::cache_stamp::Result const &Result) {
        return Result.reason.empty() ? std::string{outcomeText(Result.outcome)} : std::format("{}, {}", outcomeText(Result.outcome), Result.reason);
    };
    WriteLog(std::format(R"(Editor: the new source hash of the logic cache, {:016x}: the cache of the shapes "{}" {}; the height layer "{}" {}; {:.3f} s)", Patched.logic.source,
        caches.files.shapes, describe(after.files->shapes), caches.files.heights, describe(after.files->heights), secondsSince(start)));
    return after.stale;
}

// the steps after the logic cache is patched, in their order: the packages of the source (D), then the headers of the cache of the shapes
// and of the height layer (E). each makes its caches current or refuses; a refusal leaves the caches to the compiler. the logic cache
// is current either way, being what a full build writes. returns the empty string once every cache is current, the reason otherwise.
// Done: what the steps did
std::string afterLogic(AfterLogic const &Patched, std::string &Done) {
    if (auto const failure{patchPackages(Patched.request, Done)}; false == failure.empty()) {
        return failure;
    }
    return restampShapes(Patched);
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
    std::string done;
    auto const after{afterLogic({request, logic, Saved.edits}, done)};
    outcome.complete = after.empty();
    outcome.text = std::format(
        "the logic cache patched in {:.2f} s (read and checked {:.2f} s, patched {:.2f} s, written {:.2f} s; {} of {} segments, {} bytes){}{}", secondsSince(start), logic.readSeconds,
        logic.patchSeconds, logic.writeSeconds, logic.patched, logic.segments, logic.bytes, done, after.empty() ? std::string{} : std::format("; {}", after));
    return outcome;
}

} // namespace editor_direct_cache
