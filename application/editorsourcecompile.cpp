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

#ifdef _WIN32
#include <windows.h>
#else
#include <spawn.h>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>
// POSIX leaves the declaration of environ to the program: the <unistd.h> of macOS has none
extern char **environ; // NOSONAR: declared as POSIX has it, the system writes it
#endif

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

#ifdef _WIN32
// an argument of the command line of CreateProcessW, quoted when it holds a space
std::wstring commandArgument(std::wstring const &Argument) {

    if (Argument.find_first_of(L" \t") == std::wstring::npos) {
        return Argument;
    }
    return L"\"" + Argument + L"\"";
}
#endif

} // namespace

EditorSourceCompile::~EditorSourceCompile() {
#ifdef _WIN32
    if (process != nullptr) {
        CloseHandle(static_cast<HANDLE>(process));
    }
#endif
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
#ifdef _WIN32
    std::wstring path(MAX_PATH, L'\0');
    if (GetModuleFileNameW(nullptr, path.data(), MAX_PATH) == 0) {
        return false;
    }
    path.resize(wcslen(path.c_str()));
    auto command{commandArgument(path)};
    for (auto const &argument : arguments) {
        command += L" " + commandArgument(std::filesystem::path(argument).wstring());
    }
    STARTUPINFOW startup{};
    startup.cb = sizeof(startup);
    PROCESS_INFORMATION created{};
    if (FALSE == CreateProcessW(nullptr, command.data(), nullptr, nullptr, FALSE, BELOW_NORMAL_PRIORITY_CLASS | CREATE_NO_WINDOW, nullptr, nullptr, &startup, &created)) {
        ErrorLog(std::format("Bad world source: the compiler couldn't be started for \"{}\", error {}", Scenario, GetLastError()));
        return false;
    }
    CloseHandle(created.hThread);
    process = created.hProcess;
#else
    std::string path(4096, '\0');
    auto const size{readlink("/proc/self/exe", path.data(), path.size() - 1)};
    if (size <= 0) {
        return false;
    }
    path.resize(static_cast<std::size_t>(size));
    std::vector<std::string> strings{path};
    strings.insert(strings.end(), arguments.begin(), arguments.end());
    std::vector<char *> argv;
    for (auto &text : strings) {
        argv.push_back(text.data());
    }
    argv.push_back(nullptr);
    // the descriptors of the editor (its log files, the sockets of the network) stay with it, as on Windows (bInheritHandles FALSE)
    posix_spawn_file_actions_t actions;
    posix_spawn_file_actions_init(&actions);
#if defined(__GLIBC__) && (__GLIBC__ > 2 || __GLIBC_MINOR__ >= 34)
    posix_spawn_file_actions_addclosefrom_np(&actions, 3);
#endif
    pid_t child{0};
    auto const spawned{posix_spawn(&child, path.c_str(), &actions, nullptr, argv.data(), environ)};
    posix_spawn_file_actions_destroy(&actions);
    if (spawned != 0) {
        ErrorLog(std::format("Bad world source: the compiler couldn't be started for \"{}\"", Scenario));
        return false;
    }
    // at a low priority, as the editor goes on
    setpriority(PRIO_PROCESS, static_cast<id_t>(child), 10);
    process = child;
#endif
    scenario = Scenario;
    keepterrain = Keepterrain;
    WriteLog(std::format("Editor: the source and the caches of \"{}\" are made anew in the background (--build-caches{})", Scenario, Keepterrain ? " --keep-binary-terrain" : ""));
    return true;
}

std::optional<int> EditorSourceCompile::finished() {
#ifdef _WIN32
    auto *const handle{static_cast<HANDLE>(process)};
    if (WaitForSingleObject(handle, 0) != WAIT_OBJECT_0) {
        return std::nullopt;
    }
    DWORD code{0};
    auto const known{GetExitCodeProcess(handle, &code)};
    CloseHandle(handle);
    process = nullptr;
    return known ? static_cast<int>(code) : -1;
#else
    int status{0};
    if (waitpid(static_cast<pid_t>(process), &status, WNOHANG) != static_cast<pid_t>(process)) {
        return std::nullopt;
    }
    process = 0;
    return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
#endif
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
