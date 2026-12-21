/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

// the version control of a scenery in the editor: the repository the game folder is in (git, or a working copy of svn), of which
// it reads and commits only the paths of the scenery (scenery_files::Collect), never the rest of the simulator. git and svn are
// run as programs, the ones in the PATH, with the settings and the credentials of the user; they never ask for anything
namespace scenery_vcs
{

enum class VcsTool
{
	git,
	svn
};

enum class ChangeKind
{
	modified,
	added, // scheduled to be added (svn add, git add)
	deleted, // gone from the disk, or scheduled to be removed
	untracked, // on the disk, unknown to the repository
	conflicted
};

// a changed file, named relative to the game folder with '/'
struct Change
{
	std::string path;
	ChangeKind kind{ChangeKind::modified};

	friend bool operator==(Change const &, Change const &) = default;
};

class Repository
{
  public:
	// the repository of the game folder: the nearest one in it or in a folder above it. nothing without one, or with Error when
	// it couldn't be told
	static std::optional<Repository> Find(std::filesystem::path const &GameFolder, std::string &Error);

	VcsTool Tool() const
	{
		return tool;
	}
	// the changes of Paths, files and folders (with a trailing '/') relative to the game folder; the files of a folder unknown to
	// the repository each on its own. nothing, with Error, when the tool failed
	std::optional<std::vector<Change>> Changes(std::span<std::string const> Paths, std::string &Error) const;
	// the files of Selected, as Changes gave them, in one commit with Message: those untracked added, those deleted removed first
	bool Commit(std::span<Change const> Selected, std::string_view Message, std::string &Error) const;

  private:
	Repository(VcsTool Tool, std::filesystem::path Folder, std::string Prefix);

	VcsTool tool;
	std::filesystem::path folder; // the game folder, where the tool runs
	std::string prefix; // git: the game folder relative to the root of the repository, with a trailing '/', or empty
};

// what the editor's window of the repository gets from one call in the background
struct Status
{
	std::optional<Repository> repository; // none: the game folder is in no repository, or Error tells why it couldn't be told
	std::vector<Change> changes;
	std::string error;
	std::size_t committed{0}; // the files of the commit made before the changes were read
};

// the repository of GameFolder looked for, Commit committed with Message when it isn't empty, then the changes of Paths read
Status Read(std::filesystem::path const &GameFolder, std::span<std::string const> Paths, std::span<Change const> Commit = {}, std::string_view Message = {});

// the output of "git status --porcelain=v1 -z --no-renames", its paths relative to the root of the repository with Prefix (the
// game folder there) taken off
std::vector<Change> ParseGitStatus(std::string_view Output, std::string_view Prefix);
// the output of "svn status --xml", its paths as svn gives them (relative to the game folder), with '/'
std::vector<Change> ParseSvnStatus(std::string_view Xml);

} // namespace scenery_vcs
