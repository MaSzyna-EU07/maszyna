/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "launcher/scenery_link.h"

#include "utilities/Logs.h"
#include "utilities/utilities.h"

#include <algorithm>
#include <array>
#include <filesystem>
#include <string_view>
#include <system_error>

#ifdef _WIN32
#include <windows.h>
#include <shellapi.h>
#else
#include <cerrno>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>
// POSIX leaves the declaration of environ to the program: the <unistd.h> of macOS has none
extern char **environ; // NOSONAR: declared as POSIX has it, the system writes it
#endif

namespace
{

// the kinds of the documents the scenarios come with
constexpr std::array<std::string_view, 20> documents{".pdf", ".html", ".htm", ".txt", ".rtf", ".md", ".csv", ".png", ".jpg", ".jpeg",
                                                     ".gif", ".bmp", ".webp", ".doc", ".docx", ".odt", ".xls", ".xlsx", ".ods", ".djvu"};

bool web_address(std::string const &Link)
{
	auto const lowered{ToLower(Link)};
	auto const host{lowered.starts_with("https://") ? std::size_t{8} : std::size_t{7}};
	return (host == 8 || lowered.starts_with("http://")) && lowered.size() > host && lowered[host] != '/' && // NOSONAR: only told apart from a file, the browser opens it
	       std::ranges::all_of(lowered, [](unsigned char const Character) { return Character > 0x20 && Character < 0x7f && Character != '"' && Character != '\\'; });
}

bool open_with_system(std::string const &Target)
{
	auto const web{web_address(Target)};
	std::error_code error;
#ifdef _WIN32
	auto const file{web ? std::filesystem::path{Target}.wstring() : std::filesystem::absolute(Target, error).make_preferred().wstring()};
	if (error)
		return false;
	// a value above 32 is of a program started
	return reinterpret_cast<INT_PTR>(::ShellExecuteW(nullptr, L"open", file.c_str(), nullptr, nullptr, SW_SHOWNORMAL)) > 32; // NOSONAR: the result is a number, as the system has it
#else
#ifdef __APPLE__
	std::string program{"open"};
#else
	std::string program{"xdg-open"};
#endif
	auto file{web ? Target : std::filesystem::absolute(Target, error).string()};
	if (error)
		return false;
	std::array<char *, 3> const arguments{program.data(), file.data(), nullptr};
	pid_t child{0};
	if (::posix_spawnp(&child, program.c_str(), nullptr, nullptr, arguments.data(), environ) != 0)
		return false;
	int status{0};
	auto ended{::waitpid(child, &status, 0)};
	while (ended == -1 && errno == EINTR)
		ended = ::waitpid(child, &status, 0);
	return ended == child && WIFEXITED(status) && WEXITSTATUS(status) == 0;
#endif
}

} // namespace

std::string ui::link_target(std::string const &Link)
{
	if (web_address(Link))
		return Link;
	if (false == data_path_safe(Link))
		return {};
	auto const name{ToLower(Link)};
	if (std::ranges::none_of(documents, [&name](std::string_view const Kind) { return name.ends_with(Kind); }))
		return {};
	// only a file: a folder may be named as a document is
	auto const file{FileCased(Link)};
	std::error_code error;
	return false == file.empty() && std::filesystem::is_regular_file(file, error) ? file : std::string{};
}

bool ui::open_link(std::string const &Link)
{
	auto const target{link_target(Link)};
	if (target.empty())
	{
		ErrorLog("Bad link: \"" + Link + "\" isn't a document in the folder of the simulator or an address of a web page, it isn't opened", logtype::file);
		return false;
	}
	if (open_with_system(target))
		return true;
	ErrorLog("Can't open the link " + target);
	return false;
}
