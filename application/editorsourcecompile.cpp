/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/editorsourcecompile.h"

#include "application/selfprocess.h"
#include "editor/editorFormat.hpp"
#include "simulation/simulationtestrules.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "utilities/utilities.h"

#include <filesystem>
#include <format>
#include <fstream>
#include <vector>

namespace {

// the settings files the compiler reads on top of eu07.ini (the player's, as the editor read it: --player-settings): those given to the
// editor with -ini, as the settings of the load are in the hash of the caches; and one of its own giving the run its own log files
// (multiplelogs), as the log.txt of the game folder is the editor's. that one is kept in the player's cache folder, not in the temporary
// folder everyone can write to
std::vector<std::string> settingsFiles() {

    std::vector<std::string> files{Global.ini_files.begin(), Global.ini_files.end()};
    if (auto const logs{user_cache_path("eu07_source_compile.ini")}; false == logs.empty()) {
        // a folder which can't be made fails the write below
        std::error_code error;
        std::filesystem::create_directories(logs.parent_path(), error);
        std::ofstream file{logs, std::ios_base::trunc};
        file << "multiplelogs yes\n";
        if (file.good()) {
            files.emplace_back(logs.string());
        }
    }
    return files;
}

} // namespace

EditorSourceCompile::~EditorSourceCompile() {
    if (Running()) {
        ReleaseSelfProcess(process);
    }
}

bool EditorSourceCompile::Running() const {
#ifdef _WIN32
    return process != nullptr;
#else
    return process != 0;
#endif
}

void EditorSourceCompile::Start(std::string const &Scenario) {

    if (Running()) {
        pending = Scenario;
        return;
    }
    keepterrain = true;
    if (false == launch(Scenario, keepterrain)) {
        pending = std::nullopt;
    }
}

bool EditorSourceCompile::launch(std::string const &Scenario, bool const Keepterrain) {

    auto const arguments{simulation::cache_build_arguments(Scenario, settingsFiles(), Keepterrain)};
    std::string error;
    auto const started{StartSelf(arguments, true, error)};
    if (false == started.has_value()) {
        ErrorLog(std::format(R"(Bad world source: the compiler couldn't be started for "{}"{})", Scenario, error.empty() ? std::string{} : ", " + error));
        return false;
    }
    process = *started;
    scenario = Scenario;
    keepterrain = Keepterrain;
    WriteLog(std::format("Editor: the source and the caches of \"{}\" are made anew in the background (--build-caches{})", Scenario, Keepterrain ? " --keep-binary-terrain" : ""));
    return true;
}

std::optional<int> EditorSourceCompile::finished() {
    auto const code{SelfProcessEnded(process, false)};
    if (code.has_value()) {
        process = {};
    }
    return code;
}

std::optional<EditorSourceCompile::Outcome> EditorSourceCompile::Poll() {

    if (false == Running()) {
        return std::nullopt;
    }
    auto const code{finished()};
    if (false == code.has_value()) {
        return std::nullopt;
    }
    auto const result{static_cast<simulation::test_result>(*code)};
    WriteLog(std::format("Editor: the compiler of \"{}\" ended with {} ({})", scenario, *code, simulation::to_string(result)));
    // it wrote the binary terrain file, with no textures loaded: the next run builds the caches with it, then removes it, and the game
    // writes its own
    if (result == simulation::test_result::run_again && keepterrain && launch(scenario, false)) {
        return std::nullopt;
    }
    if (pending.has_value()) {
        // a save made while it ran: the source of that one is made next
        auto const next{*pending};
        pending = std::nullopt;
        if (launch(next, true)) {
            return std::nullopt;
        }
    }
    if (result == simulation::test_result::pass) {
        return Outcome{STR("The source and the caches of the scenery are made anew"), false};
    }
    return Outcome{format(STR_C("The source of the scenery couldn't be made anew: the compiler ended with %d, its log is in logs/"), *code), true};
}
