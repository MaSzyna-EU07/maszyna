/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <chrono>
#include <filesystem>
#include <span>
#include <string>
#include <string_view>
#include <utility>

// a program run to its end, with what it wrote: the tools the version control of the scenery runs (git, svn)
struct ChildProcessRun
{
	bool started{false}; // false: the program couldn't be started, failure tells why
	bool timedOut{false}; // it ran past its time and was stopped, with the programs it started
	int exitCode{-1};
	std::string output; // its standard output
	std::string errors; // its standard error
	std::string failure;
};

// runs Program, looked for in the PATH, with Arguments, in Folder, and waits for its end. the arguments are UTF-8 text, as the
// tools write theirs. Environment holds variables ("NAME", "value") set for it besides those of this process. it reads nothing
// (its standard input is empty), and gets none of the files and sockets of this process. with a Timeout it is stopped, with the
// programs it started, once that much time has passed
ChildProcessRun RunChildProcess(std::string_view Program, std::span<std::string const> Arguments, std::filesystem::path const &Folder,
                                std::span<std::pair<std::string, std::string> const> Environment = {}, std::chrono::milliseconds Timeout = {});
