/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/sceneryVcs.hpp"

#include "utilities/childprocess.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <format>
#include <set>
#include <utility>

namespace scenery_vcs
{

namespace
{

namespace fs = std::filesystem;

// git asks for nothing in a terminal (a password comes from its credential helper, if from anywhere); svn is told by
// --non-interactive
std::array<std::pair<std::string, std::string>, 1> const kQuiet{std::pair<std::string, std::string>{"GIT_TERMINAL_PROMPT", "0"}};

ChildProcessRun runTool(VcsTool const tool, fs::path const &folder, std::vector<std::string> const &arguments)
{
	return RunChildProcess(tool == VcsTool::git ? "git" : "svn", arguments, folder, kQuiet);
}

std::string trimmed(std::string_view text)
{
	while (false == text.empty() && std::isspace(static_cast<unsigned char>(text.back())))
		text.remove_suffix(1);
	return std::string{text};
}

bool succeeded(ChildProcessRun const &run, std::string_view const what, std::string &error)
{
	if (run.started && run.exitCode == 0)
		return true;
	if (false == run.started)
		error = run.failure;
	else
		error = std::format("{}: {}", what, trimmed(run.errors.empty() ? run.output : run.errors));
	return false;
}

std::string generic(std::string_view const text)
{
	std::string result{text};
	std::ranges::replace(result, '\\', '/');
	return result;
}

std::string withoutSlash(std::string path)
{
	while (path.size() > 1 && path.back() == '/')
		path.pop_back();
	return path;
}

// the arguments of a command, then the paths after "--"
std::vector<std::string> withPaths(std::vector<std::string> arguments, std::span<std::string const> const paths)
{
	arguments.emplace_back("--");
	arguments.insert(arguments.end(), paths.begin(), paths.end());
	return arguments;
}

ChangeKind gitKind(char const index, char const tree)
{
	if (index == '?')
		return ChangeKind::untracked;
	if (index == 'U' || tree == 'U' || (index == tree && (index == 'A' || index == 'D')))
		return ChangeKind::conflicted;
	if (index == 'D' || tree == 'D')
		return ChangeKind::deleted;
	if (index == 'A')
		return ChangeKind::added;
	return ChangeKind::modified;
}

std::string unescaped(std::string_view text)
{
	static constexpr std::array<std::pair<std::string_view, char>, 5> entities{{{"&amp;", '&'}, {"&lt;", '<'}, {"&gt;", '>'}, {"&quot;", '"'}, {"&apos;", '\''}}};
	std::string result;
	while (false == text.empty())
	{
		auto const entity{std::ranges::find_if(entities, [text](auto const &candidate) { return text.starts_with(candidate.first); })};
		if (entity == entities.end())
		{
			result += text.front();
			text.remove_prefix(1);
			continue;
		}
		result += entity->second;
		text.remove_prefix(entity->first.size());
	}
	return result;
}

// the value of an attribute of an xml tag (from its '<' to its '>'), entities resolved; empty without it
std::string attribute(std::string_view const tag, std::string_view const name)
{
	auto const key{std::format("{}=\"", name)};
	for (auto at{tag.find(key)}; at != std::string_view::npos; at = tag.find(key, at + 1))
	{
		// the name of this attribute, not the end of the name of another one
		if (at == 0 || false == std::isspace(static_cast<unsigned char>(tag[at - 1])))
			continue;
		auto const begin{at + key.size()};
		auto const end{tag.find('"', begin)};
		return end == std::string_view::npos ? std::string{} : unescaped(tag.substr(begin, end - begin));
	}
	return {};
}

// the tag from Begin, its '<', to its '>'
std::string_view tagAt(std::string_view const xml, std::size_t const begin)
{
	auto const end{xml.find('>', begin)};
	return xml.substr(begin, end == std::string_view::npos ? std::string_view::npos : end - begin + 1);
}

std::optional<ChangeKind> svnKind(std::string_view const status)
{
	static constexpr std::array<std::pair<std::string_view, ChangeKind>, 8> items{{{"modified", ChangeKind::modified},
	                                                                              {"replaced", ChangeKind::modified},
	                                                                              {"added", ChangeKind::added},
	                                                                              {"deleted", ChangeKind::deleted},
	                                                                              {"missing", ChangeKind::deleted},
	                                                                              {"unversioned", ChangeKind::untracked},
	                                                                              {"conflicted", ChangeKind::conflicted},
	                                                                              {"obstructed", ChangeKind::conflicted}}};
	auto const props{attribute(status, "props")};
	if (attribute(status, "tree-conflicted") == "true" || props == "conflicted")
		return ChangeKind::conflicted;
	auto const item{attribute(status, "item")};
	if (auto const found{std::ranges::find(items, item, &std::pair<std::string_view, ChangeKind>::first)}; found != items.end())
		return found->second;
	if (props == "modified")
		return ChangeKind::modified;
	return std::nullopt;
}

// the files under a folder svn knows nothing of, each on its own, as git gives them
void addFilesUnder(fs::path const &folder, std::string const &path, std::vector<Change> &changes)
{
	std::vector<std::string> files;
	std::error_code error;
	for (fs::recursive_directory_iterator item{folder / path, error}, end; item != end; item.increment(error))
	{
		if (std::error_code kind; item->is_regular_file(kind))
			files.emplace_back(item->path().lexically_relative(folder).generic_string());
	}
	std::ranges::sort(files);
	for (auto &file : files)
		changes.emplace_back(std::move(file), ChangeKind::untracked);
}

// the folders above the paths, up to the game folder, which svn add --parents may have added with them
std::vector<std::string> parentsOf(std::span<std::string const> const paths)
{
	std::set<std::string, std::less<>> parents;
	for (auto const &path : paths)
	{
		for (auto parent{fs::path{path}.parent_path()}; false == parent.empty(); parent = parent.parent_path())
			parents.insert(parent.generic_string());
	}
	return {parents.begin(), parents.end()};
}

std::vector<std::string> pathsOf(std::span<Change const> const changes, ChangeKind const kind)
{
	std::vector<std::string> paths;
	for (auto const &change : changes)
	{
		if (change.kind == kind)
			paths.emplace_back(change.path);
	}
	return paths;
}

} // namespace

std::vector<Change> ParseGitStatus(std::string_view const Output, std::string_view const Prefix)
{
	std::vector<Change> result;
	std::size_t at{0};
	while (at < Output.size())
	{
		auto end{Output.find('\0', at)};
		if (end == std::string_view::npos)
			end = Output.size();
		auto const entry{Output.substr(at, end - at)};
		at = end + 1;
		// "XY path": the state in the index, in the working tree, a space
		if (entry.size() < 4 || entry[2] != ' ' || false == entry.substr(3).starts_with(Prefix))
			continue;
		result.emplace_back(std::string{entry.substr(3 + Prefix.size())}, gitKind(entry[0], entry[1]));
	}
	return result;
}

std::vector<Change> ParseSvnStatus(std::string_view const Xml)
{
	std::vector<Change> result;
	for (auto at{Xml.find("<entry")}; at != std::string_view::npos; at = Xml.find("<entry", at + 1))
	{
		auto const entry{tagAt(Xml, at)};
		auto const status{Xml.find("<wc-status", at)};
		if (status == std::string_view::npos)
			break;
		if (auto const kind{svnKind(tagAt(Xml, status))}; kind.has_value())
			result.emplace_back(generic(attribute(entry, "path")), *kind);
	}
	return result;
}

Repository::Repository(VcsTool const Tool, std::filesystem::path Folder, std::string Prefix) : tool{Tool}, folder{std::move(Folder)}, prefix{std::move(Prefix)} {}

std::optional<Repository> Repository::Find(std::filesystem::path const &GameFolder, std::string &Error)
{
	std::error_code error;
	auto const game{fs::weakly_canonical(fs::absolute(GameFolder, error), error)};
	if (error)
	{
		Error = std::format("the game folder can't be read: {}", error.message());
		return std::nullopt;
	}
	auto folder{game};
	while (true)
	{
		if (std::error_code missing; fs::exists(folder / ".git", missing))
		{
			auto relative{game.lexically_relative(folder).generic_string()};
			relative = relative == "." ? std::string{} : relative + '/';
			return Repository{VcsTool::git, GameFolder, std::move(relative)};
		}
		if (std::error_code missing; fs::is_directory(folder / ".svn", missing))
			return Repository{VcsTool::svn, GameFolder, {}};
		if (folder.parent_path() == folder || folder.parent_path().empty())
			return std::nullopt;
		folder = folder.parent_path();
	}
}

std::optional<std::vector<Change>> Repository::Changes(std::span<std::string const> const Paths, std::string &Error) const
{
	if (Paths.empty())
		return std::vector<Change>{};
	if (tool == VcsTool::git)
	{
		auto const run{runTool(tool, folder, withPaths({"status", "--porcelain=v1", "-z", "--no-renames", "--untracked-files=all"}, Paths))};
		if (false == succeeded(run, "git status", Error))
			return std::nullopt;
		return ParseGitStatus(run.output, prefix);
	}
	std::vector<std::string> paths;
	for (auto const &path : Paths)
		paths.emplace_back(withoutSlash(path));
	auto const run{runTool(tool, folder, withPaths({"status", "--xml", "--non-interactive"}, paths))};
	if (false == succeeded(run, "svn status", Error))
		return std::nullopt;
	std::vector<Change> changes;
	for (auto &change : ParseSvnStatus(run.output))
	{
		if (std::error_code kind; change.kind == ChangeKind::untracked && fs::is_directory(folder / change.path, kind))
			addFilesUnder(folder, change.path, changes);
		else
			changes.emplace_back(std::move(change));
	}
	return changes;
}

bool Repository::Commit(std::span<Change const> const Selected, std::string_view const Message, std::string &Error) const
{
	std::vector<std::string> paths;
	for (auto const &change : Selected)
		paths.emplace_back(change.path);
	if (paths.empty())
	{
		Error = "nothing to commit";
		return false;
	}
	if (tool == VcsTool::git)
	{
		// the new files and the deletions go to the index with the changes, then only these paths are committed, whatever else
		// the index holds
		return succeeded(runTool(tool, folder, withPaths({"add", "--all"}, paths)), "git add", Error) &&
		       succeeded(runTool(tool, folder, withPaths({"commit", "--quiet", "-m", std::string{Message}}, paths)), "git commit", Error);
	}
	auto const untracked{pathsOf(Selected, ChangeKind::untracked)};
	if (false == untracked.empty() && false == succeeded(runTool(tool, folder, withPaths({"add", "--parents", "--quiet", "--non-interactive"}, untracked)), "svn add", Error))
		return false;
	if (auto const deleted{pathsOf(Selected, ChangeKind::deleted)}; false == deleted.empty() && false == succeeded(runTool(tool, folder, withPaths({"delete", "--quiet", "--non-interactive"}, deleted)), "svn delete", Error))
		return false;
	// the folders svn add put in with the files go into the commit with them
	if (auto const parents{parentsOf(untracked)}; false == parents.empty())
	{
		auto const run{runTool(tool, folder, withPaths({"status", "--xml", "--depth", "empty", "--non-interactive"}, parents))};
		if (false == succeeded(run, "svn status", Error))
			return false;
		for (auto const &change : ParseSvnStatus(run.output))
		{
			if (change.kind == ChangeKind::added)
				paths.emplace_back(change.path);
		}
	}
	return succeeded(runTool(tool, folder, withPaths({"commit", "--quiet", "--non-interactive", "-m", std::string{Message}}, paths)), "svn commit", Error);
}

Status Read(std::filesystem::path const &GameFolder, std::span<std::string const> const Paths, std::span<Change const> const Commit, std::string_view const Message)
{
	Status status;
	status.repository = Repository::Find(GameFolder, status.error);
	if (false == status.repository.has_value())
		return status;
	if (false == Commit.empty())
	{
		if (false == status.repository->Commit(Commit, Message, status.error))
			return status;
		status.committed = Commit.size();
	}
	if (auto changes{status.repository->Changes(Paths, status.error)}; changes.has_value())
		status.changes = std::move(*changes);
	return status;
}

} // namespace scenery_vcs
