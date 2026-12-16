/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "model/t3dusers.h"

#include "model/t3dedit.h"

#include <algorithm>
#include <fstream>
#include <ranges>
#include <set>
#include <system_error>

namespace t3d_edit
{

namespace
{

// the T3D files under the folder, named from Root
void list_models(std::filesystem::path const &Root, std::filesystem::path const &Folder, std::stop_token const &Stop, std::vector<std::filesystem::path> &Files)
{
	std::error_code error;
	auto const options{std::filesystem::directory_options::skip_permission_denied | std::filesystem::directory_options::follow_directory_symlink};
	std::filesystem::recursive_directory_iterator walk{Root / Folder, options, error};
	for (; (false == static_cast<bool>(error)) && (walk != std::filesystem::recursive_directory_iterator{}); walk.increment(error))
	{
		if (Stop.stop_requested())
		{
			return;
		}
		auto const &entry{*walk};
		std::error_code kind;
		if (entry.is_regular_file(kind) && (FileKey(entry.path().extension().string()) == ".t3d"))
		{
			Files.push_back(entry.path());
		}
	}
}

bool read_whole(std::filesystem::path const &File, std::string &Text)
{
	std::ifstream stream{File, std::ios::binary | std::ios::ate};
	if (false == stream.is_open())
	{
		return false;
	}
	// read in one go: the models of the game are some gigabytes all together
	auto const size{static_cast<std::streamoff>(stream.tellg())};
	if (size < 0)
	{
		return false;
	}
	Text.resize(static_cast<std::size_t>(size));
	stream.seekg(0);
	stream.read(Text.data(), size);
	Text.resize(static_cast<std::size_t>(std::max<std::streamsize>(0, stream.gcount())));
	return true;
}

// a file read and the files it includes, named as the game names them
struct found_includes
{
	std::string name;
	std::vector<std::string> included;
};

// the files of the list taken in turn from Next by one of the readers, what they include added to Found
void read_files(std::filesystem::path const &Root, std::vector<std::filesystem::path> const &Files, std::atomic<std::size_t> &Next, std::stop_token const &Stop, ReadCounts &Counts, std::vector<found_includes> &Found)
{
	std::string text;
	for (auto idx{Next++}; idx < Files.size(); idx = Next++)
	{
		if (Stop.stop_requested())
		{
			return;
		}
		++Counts.read;
		if (false == read_whole(Files[idx], text))
		{
			continue;
		}
		auto included{IncludedFiles(text)};
		if (false == included.empty())
		{
			Found.emplace_back(FileKey(Files[idx].lexically_relative(Root).generic_string()), std::move(included));
		}
	}
}

} // namespace

Includers ReadIncluders(std::filesystem::path const &Root, std::vector<std::filesystem::path> const &Folders, std::stop_token const &Stop, ReadCounts &Counts)
{
	std::vector<std::filesystem::path> files;
	for (auto const &folder : Folders)
	{
		list_models(Root, folder, Stop, files);
	}
	Counts.found = files.size();
	// the files are read by several readers at once: opening a file the first time waits for the disk and the antivirus much more
	// than its reading takes, and those waits go on side by side
	auto const readers{std::clamp(std::thread::hardware_concurrency(), 1u, 16u)};
	std::vector<std::vector<found_includes>> found(readers);
	std::atomic<std::size_t> next{0};
	{
		std::vector<std::jthread> workers;
		for (std::size_t reader = 0; reader < readers; ++reader)
		{
			workers.emplace_back([&Root, &files, &next, &Stop, &Counts, &found, reader]() { read_files(Root, files, next, Stop, Counts, found[reader]); });
		}
	}
	Includers result;
	for (auto const &[name, included] : found | std::views::join)
	{
		for (auto const &target : included)
		{
			auto &users{result[FileKey(target)]};
			if (std::ranges::find(users, name) == users.end())
			{
				users.push_back(name);
			}
		}
	}
	return result;
}

std::vector<std::string> UsersOf(Includers const &Index, std::string_view const File)
{
	auto const start{FileKey(File)};
	std::set<std::string, std::less<>> users;
	std::vector<std::string> pending{start};
	while (false == pending.empty())
	{
		auto const current{std::move(pending.back())};
		pending.pop_back();
		auto const found{Index.find(current)};
		if (found == Index.end())
		{
			continue;
		}
		for (auto const &user : found->second)
		{
			// a file which includes itself through others is gone through once
			if ((user != start) && users.insert(user).second)
			{
				pending.push_back(user);
			}
		}
	}
	return {users.begin(), users.end()};
}

std::vector<std::string> DirectUsersOf(Includers const &Index, std::string_view const File)
{
	auto const found{Index.find(FileKey(File))};
	if (found == Index.end())
	{
		return {};
	}
	auto users{found->second};
	std::ranges::sort(users);
	return users;
}

void IncludeIndex::Start(std::filesystem::path Root, std::vector<std::filesystem::path> Folders)
{
	if (started)
	{
		return;
	}
	started = true;
	worker = std::jthread{[this, root = std::move(Root), folders = std::move(Folders)](std::stop_token const &Stop) { read(Stop, root, folders); }};
}

void IncludeIndex::read(std::stop_token const &Stop, std::filesystem::path const &Root, std::vector<std::filesystem::path> const &Folders)
{
	auto index{ReadIncluders(Root, Folders, Stop, counts)};
	if (Stop.stop_requested())
	{
		return;
	}
	{
		std::scoped_lock const held{lock};
		includers = std::move(index);
	}
	ready = true;
}

std::vector<std::string> IncludeIndex::Users(std::string_view const File) const
{
	if (false == Ready())
	{
		return {};
	}
	std::scoped_lock const held{lock};
	return UsersOf(includers, File);
}

std::vector<std::string> IncludeIndex::DirectUsers(std::string_view const File) const
{
	if (false == Ready())
	{
		return {};
	}
	std::scoped_lock const held{lock};
	return DirectUsersOf(includers, File);
}

} // namespace t3d_edit
