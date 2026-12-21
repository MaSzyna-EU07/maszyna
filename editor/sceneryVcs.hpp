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

// a changed file, named relative to the game folder with '/'. all the paths are UTF-8 text, as git and svn write them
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
	// the folder the repository was found in: the game folder or one above it, where the commits go
	std::filesystem::path const &Root() const
	{
		return root;
	}
	// the changes of Paths, files and folders (with a trailing '/') relative to the game folder; the files of a folder unknown to
	// the repository each on its own. nothing, with Error, when the tool failed
	std::optional<std::vector<Change>> Changes(std::span<std::string const> Paths, std::string &Error) const;
	// the files of Selected, as Changes gave them, in one commit with Message: those untracked added, those deleted removed first
	bool Commit(std::span<Change const> Selected, std::string_view Message, std::string &Error) const;
	// the commits of the remote brought in: git pull --ff-only, of the whole repository (git takes no part of one), refused when
	// git would have to merge; svn update of Paths, a file changed on both sides left in conflict
	bool Pull(std::span<std::string const> Paths, std::string &Error) const;
	// the commits not on the remote sent there: git push, with --set-upstream origin HEAD for a branch without an upstream. svn
	// has nothing to push, its commit goes to the server
	bool Push(std::string &Error) const;
	// git: the commits of the branch not on its upstream as it was last fetched; nothing without an upstream, and for svn
	std::optional<int> Unpushed() const;

  private:
	Repository(VcsTool Tool, std::filesystem::path Folder, std::filesystem::path Root, std::string Prefix);

	VcsTool tool;
	std::filesystem::path folder; // the game folder, where the tool runs
	std::filesystem::path root;
	std::string prefix; // git: the game folder relative to the root of the repository, with a trailing '/', or empty
};

// what the editor's window of the repository gets from one call in the background
struct Status
{
	std::optional<Repository> repository; // none: the game folder is in no repository, or Error tells why it couldn't be told
	std::vector<Change> changes;
	std::string error;
	std::size_t committed{0}; // the files of the commit made before the changes were read
	std::optional<int> unpushed; // as Repository::Unpushed()
	std::vector<std::string> updated; // the files of the paths a pull changed, made or removed: the scenery is to be loaded anew
};

// the repository of GameFolder looked for, Commit committed with Message when it isn't empty, then the changes of Paths read
Status Read(std::filesystem::path const &GameFolder, std::span<std::string const> Paths, std::span<Change const> Commit = {}, std::string_view Message = {});
// the repository of GameFolder pulled (Repository::Pull), then the changes of Paths read; Error is the one of the pull first
Status Pull(std::filesystem::path const &GameFolder, std::span<std::string const> Paths);
// the repository of GameFolder pushed (Repository::Push), then the changes of Paths read
Status Push(std::filesystem::path const &GameFolder, std::span<std::string const> Paths);

// the output of "git status --porcelain=v1 -z --no-renames", its paths relative to the root of the repository with Prefix (the
// game folder there) taken off
std::vector<Change> ParseGitStatus(std::string_view Output, std::string_view Prefix);
// the output of "svn status --xml", its paths as svn gives them (relative to the game folder), with '/'
std::vector<Change> ParseSvnStatus(std::string_view Xml);

} // namespace scenery_vcs
