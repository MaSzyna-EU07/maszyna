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
#include <charconv>
#include <chrono>
#include <format>
#include <fstream>
#include <map>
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
// how long a step may take before git or svn is stopped: what works in the repository on the disk, and what goes over the network
// (a pull, a push, a commit and an update of svn). a hook, a server which doesn't answer or a passphrase asked in a window behind
// the game would hold the window of the editor otherwise
std::chrono::minutes constexpr kLocalTime{2};
std::chrono::minutes constexpr kNetworkTime{15};

ChildProcessRun runTool(VcsTool const tool, fs::path const &folder, std::vector<std::string> const &arguments, std::chrono::milliseconds const timeout = kLocalTime)
{
	return RunChildProcess(tool == VcsTool::git ? "git" : "svn", arguments, folder, kQuiet, timeout);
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
	else if (run.timedOut)
		error = std::format("{}: stopped, it didn't end in time", what);
	else
		error = std::format("{}: {}", what, trimmed(run.errors.empty() ? run.output : run.errors));
	return false;
}

// the paths are UTF-8 text, as git and svn write them and the editor shows them; the file system is given them as such
fs::path utf8Path(std::string_view const name)
{
	return fs::path{std::u8string{reinterpret_cast<char8_t const *>(name.data()), name.size()}};
}

std::string utf8Name(fs::path const &path)
{
	auto const text{path.generic_u8string()};
	return {text.begin(), text.end()};
}

std::string lowered(std::string_view const text)
{
	std::string result{text};
	std::ranges::transform(result, result.begin(), [](unsigned char const character) { return static_cast<char>(std::tolower(character)); });
	return result;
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

// the paths as git is to take them: as names, not patterns ("[1]" doesn't stand for "1"), in any case, as the parser gives the
// names in lowercase and git tells the case apart, on Windows too
std::vector<std::string> gitPathspecs(std::span<std::string const> const paths)
{
	std::vector<std::string> result;
	for (auto const &path : paths)
		result.emplace_back(":(literal,icase)" + path);
	return result;
}

// the paths relative to a folder as its disk has them, each part found in any case: the parser gives the names in lowercase, svn
// and a file system of Linux tell the case apart. a part which isn't there is kept as given, and so is what follows it. the
// folders are read once for all the paths
class DiskCase
{
  public:
	explicit DiskCase(fs::path Folder) : folder{std::move(Folder)} {}

	std::string Of(std::string const &path)
	{
		fs::path resolved;
		auto found{true};
		for (auto const &piece : utf8Path(withoutSlash(path)))
		{
			auto const name{found ? entryOf(resolved, utf8Name(piece)) : std::string{}};
			found = false == name.empty();
			resolved /= found ? utf8Path(name) : piece;
		}
		auto result{utf8Name(resolved)};
		if (path.ends_with('/'))
			result += '/';
		return result;
	}

	std::vector<std::string> Of(std::span<std::string const> const paths)
	{
		std::vector<std::string> result;
		for (auto const &path : paths)
			result.emplace_back(Of(path));
		return result;
	}

  private:
	// the name of the entry of Parent which Name stands for, the same one before any other; empty without one
	std::string entryOf(fs::path const &parent, std::string const &name)
	{
		auto &entries{listings[utf8Name(parent)]};
		if (entries.empty())
			entries = listing(parent);
		if (std::ranges::find(entries, name) != entries.end())
			return name;
		auto const wanted{lowered(name)};
		auto const match{std::ranges::find(entries, wanted, [](std::string const &entry) { return lowered(entry); })};
		return match == entries.end() ? std::string{} : *match;
	}

	std::vector<std::string> listing(fs::path const &parent) const
	{
		std::vector<std::string> names;
		std::error_code error;
		for (fs::directory_iterator item{folder / parent, error}, end; item != end; item.increment(error))
			names.emplace_back(utf8Name(item->path().filename()));
		return names;
	}

	fs::path folder;
	std::map<std::string, std::vector<std::string>, std::less<>> listings;
};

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

// an entry of svn status: the path, and how it changed, nothing for an entry as the repository has it (svn status --verbose)
struct SvnEntry
{
	std::string path;
	std::optional<ChangeKind> kind;
};

std::vector<SvnEntry> svnEntries(std::string_view const xml)
{
	std::vector<SvnEntry> result;
	for (auto at{xml.find("<entry")}; at != std::string_view::npos; at = xml.find("<entry", at + 1))
	{
		auto const entry{tagAt(xml, at)};
		auto const status{xml.find("<wc-status", at)};
		if (status == std::string_view::npos)
			break;
		result.emplace_back(generic(attribute(entry, "path")), svnKind(tagAt(xml, status)));
	}
	return result;
}

// a change as the window lists it: a folder unknown to svn as the files under it, each on its own, as git gives them
void addChange(fs::path const &folder, Change change, std::vector<Change> &changes)
{
	if (std::error_code kind; change.kind != ChangeKind::untracked || false == fs::is_directory(folder / utf8Path(change.path), kind))
	{
		changes.emplace_back(std::move(change));
		return;
	}
	std::vector<std::string> files;
	std::error_code error;
	for (fs::recursive_directory_iterator item{folder / utf8Path(change.path), error}, end; item != end; item.increment(error))
	{
		if (std::error_code kind; item->is_regular_file(kind))
			files.emplace_back(utf8Name(item->path().lexically_relative(folder)));
	}
	std::ranges::sort(files);
	for (auto &file : files)
		changes.emplace_back(std::move(file), ChangeKind::untracked);
}

// each path once, in the order they came
void dropRepeated(std::vector<Change> &changes)
{
	std::set<std::string, std::less<>> seen;
	std::erase_if(changes, [&seen](Change const &change) { return false == seen.insert(change.path).second; });
}

// the folders above the paths, up to the game folder, which svn add --parents may have added with them
std::vector<std::string> parentsOf(std::span<std::string const> const paths)
{
	std::set<std::string, std::less<>> parents;
	for (auto const &path : paths)
	{
		for (auto parent{utf8Path(path).parent_path()}; false == parent.empty(); parent = parent.parent_path())
			parents.insert(utf8Name(parent));
	}
	return {parents.begin(), parents.end()};
}

// the files of the paths as the disk has them, by their size and the time they were written: what a pull changed
using Fingerprint = std::map<std::string, std::pair<std::uintmax_t, fs::file_time_type>, std::less<>>;

void addStamp(Fingerprint &fingerprint, fs::path const &folder, fs::path const &file)
{
	std::error_code error;
	auto const size{fs::file_size(file, error)};
	auto const time{fs::last_write_time(file, error)};
	fingerprint.try_emplace(utf8Name(file.lexically_relative(folder)), size, time);
}

Fingerprint fingerprintOf(fs::path const &folder, std::span<std::string const> const paths)
{
	Fingerprint result;
	for (auto const &path : paths)
	{
		auto const full{folder / utf8Path(withoutSlash(path))};
		std::error_code error;
		if (fs::is_regular_file(full, error))
			addStamp(result, folder, full);
		if (false == fs::is_directory(full, error))
			continue;
		for (fs::recursive_directory_iterator item{full, error}, end; item != end; item.increment(error))
		{
			if (std::error_code kind; item->is_regular_file(kind))
				addStamp(result, folder, item->path());
		}
	}
	return result;
}

std::vector<std::string> differences(Fingerprint const &before, Fingerprint const &after)
{
	std::set<std::string, std::less<>> names;
	for (auto const &[name, stamp] : before)
	{
		if (auto const now{after.find(name)}; now == after.end() || now->second != stamp)
			names.insert(name);
	}
	for (auto const &[name, stamp] : after)
	{
		if (false == before.contains(name))
			names.insert(name);
	}
	return {names.begin(), names.end()};
}

// the repository of the game folder, or none with what was found of it
Status opened(fs::path const &game)
{
	Status status;
	status.repository = Repository::Find(game, status.error);
	return status;
}

// the changes of the paths and the commits not pushed, as a step leaves them
void readChanges(Status &status, std::span<std::string const> const paths)
{
	if (auto changes{status.repository->Changes(paths, status.error)}; changes.has_value())
		status.changes = std::move(*changes);
	status.unpushed = status.repository->Unpushed();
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
	for (auto &entry : svnEntries(Xml))
	{
		if (entry.kind.has_value())
			result.emplace_back(std::move(entry.path), *entry.kind);
	}
	return result;
}

Repository::Repository(VcsTool const Tool, std::filesystem::path Folder, std::filesystem::path Root, std::string Prefix)
    : tool{Tool}, folder{std::move(Folder)}, root{std::move(Root)}, prefix{std::move(Prefix)}
{
}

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
			auto relative{utf8Name(game.lexically_relative(folder))};
			relative = relative == "." ? std::string{} : relative + '/';
			return Repository{VcsTool::git, GameFolder, folder, std::move(relative)};
		}
		if (std::error_code missing; fs::is_directory(folder / ".svn", missing))
			return Repository{VcsTool::svn, GameFolder, folder, {}};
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
		auto const run{runTool(tool, folder, withPaths({"status", "--porcelain=v1", "-z", "--no-renames", "--untracked-files=all"}, gitPathspecs(Paths)))};
		if (false == succeeded(run, "git status", Error))
			return std::nullopt;
		return ParseGitStatus(run.output, prefix);
	}
	std::vector<std::string> paths;
	DiskCase cases{folder};
	for (auto const &path : Paths)
		paths.emplace_back(withoutSlash(cases.Of(path)));
	// verbose: every entry svn knows is in the answer, as it is or changed
	auto const run{runTool(tool, folder, withPaths({"status", "--xml", "--verbose", "--non-interactive"}, paths))};
	if (false == succeeded(run, "svn status", Error))
		return std::nullopt;
	std::set<std::string, std::less<>> known;
	std::vector<Change> changes;
	for (auto &entry : svnEntries(run.output))
	{
		known.insert(lowered(entry.path));
		if (entry.kind.has_value())
			addChange(folder, Change{std::move(entry.path), *entry.kind}, changes);
	}
	// a path in a folder svn doesn't know either isn't in its answer at all: what the disk has of it is new
	for (auto const &path : paths)
	{
		if (std::error_code missing; false == known.contains(lowered(path)) && fs::exists(folder / utf8Path(path), missing))
			addChange(folder, Change{path, ChangeKind::untracked}, changes);
	}
	dropRepeated(changes);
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
		auto const pathspecs{gitPathspecs(paths)};
		return succeeded(runTool(tool, folder, withPaths({"add", "--all"}, pathspecs)), "git add", Error) &&
		       succeeded(runTool(tool, folder, withPaths({"commit", "--quiet", "-m", std::string{Message}}, pathspecs)), "git commit", Error);
	}
	DiskCase cases{folder};
	paths = cases.Of(paths);
	auto const untracked{cases.Of(pathsOf(Selected, ChangeKind::untracked))};
	if (false == untracked.empty() && false == succeeded(runTool(tool, folder, withPaths({"add", "--parents", "--quiet", "--non-interactive"}, untracked)), "svn add", Error))
		return false;
	if (auto const deleted{cases.Of(pathsOf(Selected, ChangeKind::deleted))}; false == deleted.empty() && false == succeeded(runTool(tool, folder, withPaths({"delete", "--quiet", "--non-interactive"}, deleted)), "svn delete", Error))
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
	// the message goes in a file read as UTF-8: svn on Windows reads its arguments in a code page of its own, and would garble the
	// Polish letters. the file is in the administrative folder of the working copy, named from the game folder: its path holds
	// nothing beyond ASCII, whoever the user is
	std::error_code error;
	auto const file{root / ".svn" / "tmp" / "eu07-commit-message.txt"};
	fs::create_directories(file.parent_path(), error);
	std::ofstream{file, std::ios::binary | std::ios::trunc}.write(Message.data(), static_cast<std::streamsize>(Message.size()));
	auto const named{utf8Name(file.lexically_relative(fs::weakly_canonical(fs::absolute(folder, error), error)))};
	auto const committed{succeeded(runTool(tool, folder, withPaths({"commit", "--quiet", "--non-interactive", "--encoding", "UTF-8", "-F", named}, paths), kNetworkTime), "svn commit", Error)};
	fs::remove(file, error);
	return committed;
}

bool Repository::Pull(std::span<std::string const> const Paths, std::string &Error) const
{
	if (tool == VcsTool::git)
	{
		// without autostash, whatever the settings of the user: git would put a change not committed back over what came in, with
		// the markers of a conflict in the scenery file. so it refuses, and the file stays as it was
		return succeeded(runTool(tool, folder, {"pull", "--ff-only", "--no-autostash", "--quiet"}, kNetworkTime), "git pull", Error);
	}
	// the folders holding the files of the scenery, with their files: a file added beside them (an include) comes in with them,
	// while svn updates only what it is given. the folders the scenery has whole come in with all they hold
	DiskCase cases{folder};
	std::set<std::string, std::less<>> parents;
	std::vector<std::string> folders;
	for (auto const &path : Paths)
	{
		auto const resolved{cases.Of(path)};
		if (resolved.ends_with('/'))
			folders.emplace_back(withoutSlash(resolved));
		else if (auto const parent{utf8Name(utf8Path(resolved).parent_path())}; parent.empty())
			parents.emplace(".");
		else
			parents.insert(parent);
	}
	std::vector<std::string> const holding{parents.begin(), parents.end()};
	std::vector<std::string> const update{"update", "--quiet", "--non-interactive", "--accept", "postpone"};
	auto withFiles{update};
	withFiles.insert(withFiles.end(), {"--depth", "files"});
	return (holding.empty() || succeeded(runTool(tool, folder, withPaths(withFiles, holding), kNetworkTime), "svn update", Error)) &&
	       (folders.empty() || succeeded(runTool(tool, folder, withPaths(update, folders), kNetworkTime), "svn update", Error));
}

bool Repository::Push(std::string &Error) const
{
	if (tool == VcsTool::svn)
		return true;
	std::vector<std::string> arguments{"push", "--quiet"};
	if (false == Unpushed().has_value())
		arguments.insert(arguments.end(), {"--set-upstream", "origin", "HEAD"});
	return succeeded(runTool(tool, folder, arguments, kNetworkTime), "git push", Error);
}

std::optional<int> Repository::Unpushed() const
{
	if (tool != VcsTool::git)
		return std::nullopt;
	auto const run{runTool(tool, folder, {"rev-list", "--count", "@{upstream}..HEAD"})};
	auto const text{trimmed(run.output)};
	int count{0};
	if (false == run.started || run.exitCode != 0 || std::from_chars(text.data(), text.data() + text.size(), count).ec != std::errc{})
		return std::nullopt;
	return count;
}

Status Read(std::filesystem::path const &GameFolder, std::span<std::string const> const Paths, std::span<Change const> const Commit, std::string_view const Message)
{
	auto status{opened(GameFolder)};
	if (false == status.repository.has_value())
		return status;
	if (false == Commit.empty())
	{
		if (false == status.repository->Commit(Commit, Message, status.error))
			return status;
		status.committed = Commit.size();
	}
	readChanges(status, Paths);
	return status;
}

Status Pull(std::filesystem::path const &GameFolder, std::span<std::string const> const Paths)
{
	auto status{opened(GameFolder)};
	if (false == status.repository.has_value())
		return status;
	auto const paths{DiskCase{GameFolder}.Of(Paths)};
	auto const before{fingerprintOf(GameFolder, paths)};
	std::string error;
	status.repository->Pull(Paths, error);
	status.updated = differences(before, fingerprintOf(GameFolder, DiskCase{GameFolder}.Of(Paths)));
	readChanges(status, Paths);
	if (false == error.empty())
		status.error = std::move(error);
	return status;
}

Status Push(std::filesystem::path const &GameFolder, std::span<std::string const> const Paths)
{
	auto status{opened(GameFolder)};
	if (false == status.repository.has_value())
		return status;
	std::string error;
	status.repository->Push(error);
	readChanges(status, Paths);
	if (false == error.empty())
		status.error = std::move(error);
	return status;
}

} // namespace scenery_vcs
