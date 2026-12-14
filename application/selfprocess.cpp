/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/selfprocess.h"

#include <filesystem>
#include <format>
#include <vector>

#ifdef _WIN32
#include <windows.h>
#else
#include <cerrno>
#include <spawn.h>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>
// POSIX leaves the declaration of environ to the program: the <unistd.h> of macOS has none
extern char **environ; // NOSONAR: declared as POSIX has it, the system writes it
#endif

#ifdef _WIN32
namespace {

// an argument of the command line of CreateProcessW, quoted when it holds a space
std::wstring commandArgument(std::wstring const &Argument) {

    if (Argument.find_first_of(L" \t") == std::wstring::npos) {
        return Argument;
    }
    return L"\"" + Argument + L"\"";
}

} // namespace

std::optional<SelfProcess> StartSelf(std::span<std::string const> const Arguments, bool const Lowpriority, std::string &Error) {

    std::wstring path(MAX_PATH, L'\0');
    if (GetModuleFileNameW(nullptr, path.data(), MAX_PATH) == 0) {
        return std::nullopt;
    }
    path.resize(wcslen(path.c_str()));
    auto command{commandArgument(path)};
    for (auto const &argument : Arguments) {
        command += L" " + commandArgument(std::filesystem::path(argument).wstring());
    }
    STARTUPINFOW startup{};
    startup.cb = sizeof(startup);
    PROCESS_INFORMATION created{};
    // without a class of its own the process gets the one of this process, when it's below normal
    DWORD const priority{Lowpriority ? DWORD{BELOW_NORMAL_PRIORITY_CLASS} : DWORD{0}};
    if (FALSE == CreateProcessW(nullptr, command.data(), nullptr, nullptr, FALSE, priority | CREATE_NO_WINDOW, nullptr, nullptr, &startup, &created)) {
        Error = std::format("error {}", GetLastError());
        return std::nullopt;
    }
    CloseHandle(created.hThread);
    return created.hProcess;
}

std::optional<int> SelfProcessEnded(SelfProcess const Process, bool const Wait) {

    auto *const handle{static_cast<HANDLE>(Process)};
    if (WaitForSingleObject(handle, Wait ? INFINITE : 0) != WAIT_OBJECT_0) {
        return std::nullopt;
    }
    DWORD code{0};
    auto const known{GetExitCodeProcess(handle, &code)};
    CloseHandle(handle);
    return known ? static_cast<int>(code) : -1;
}

void ReleaseSelfProcess(SelfProcess const Process) {

    CloseHandle(static_cast<HANDLE>(Process));
}
#else
std::optional<SelfProcess> StartSelf(std::span<std::string const> const Arguments, bool const Lowpriority, std::string &Error) {

    std::string path(4096, '\0');
    auto const size{readlink("/proc/self/exe", path.data(), path.size() - 1)};
    if (size <= 0) {
        return std::nullopt;
    }
    path.resize(static_cast<std::size_t>(size));
    std::vector<std::string> strings{path};
    strings.insert(strings.end(), Arguments.begin(), Arguments.end());
    std::vector<char *> argv;
    for (auto &text : strings) {
        argv.push_back(text.data());
    }
    argv.push_back(nullptr);
    // the descriptors of this process (its log files, the sockets of the network) stay with it, as on Windows (bInheritHandles FALSE)
    posix_spawn_file_actions_t actions;
    posix_spawn_file_actions_init(&actions);
#if defined(__GLIBC__) && (__GLIBC__ > 2 || __GLIBC_MINOR__ >= 34)
    posix_spawn_file_actions_addclosefrom_np(&actions, 3);
#endif
    pid_t child{0};
    auto const spawned{posix_spawn(&child, path.c_str(), &actions, nullptr, argv.data(), environ)};
    posix_spawn_file_actions_destroy(&actions);
    if (spawned != 0) {
        Error.clear();
        return std::nullopt;
    }
    if (Lowpriority) {
        setpriority(PRIO_PROCESS, static_cast<id_t>(child), 10);
    }
    return child;
}

std::optional<int> SelfProcessEnded(SelfProcess const Process, bool const Wait) {

    int status{0};
    auto ended{waitpid(static_cast<pid_t>(Process), &status, Wait ? 0 : WNOHANG)};
    while (Wait && ended == -1 && errno == EINTR) {
        ended = waitpid(static_cast<pid_t>(Process), &status, 0);
    }
    if (ended != static_cast<pid_t>(Process)) {
        return std::nullopt;
    }
    return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
}

void ReleaseSelfProcess(SelfProcess const) {
    // a child process is waited for by its id, which holds nothing
}
#endif
