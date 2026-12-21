#include "stdafx.h"
#include "doctest.h"
#include "editor/sceneryVcs.hpp"
#include "utilities/childprocess.h"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace
{

namespace fs = std::filesystem;
using scenery_vcs::Change;
using scenery_vcs::ChangeKind;

// a folder of its own in the build folder, removed when the test ends
struct ScratchFolder
{
	fs::path path;
	explicit ScratchFolder(char const *name) : path{fs::path{EU07_UNIT_TESTS_SCRATCH} / name}
	{
		clear();
		fs::create_directories(path);
	}
	~ScratchFolder()
	{
		clear();
	}
	ScratchFolder(ScratchFolder const &) = delete;
	ScratchFolder &operator=(ScratchFolder const &) = delete;

  private:
	void clear() const
	{
		std::error_code error;
		// the files a version control keeps can be read-only, and remove_all doesn't remove those on Windows
		for (fs::recursive_directory_iterator item{path, error}, end; item != end; item.increment(error))
			fs::permissions(item->path(), fs::perms::owner_write, fs::perm_options::add, error);
		fs::remove_all(path, error);
	}
};

void write(fs::path const &path, std::string const &text)
{
	fs::create_directories(path.parent_path());
	std::ofstream{path, std::ios::binary | std::ios::trunc} << text;
}

bool run(fs::path const &folder, char const *program, std::vector<std::string> const &arguments)
{
	auto const ran{RunChildProcess(program, arguments, folder)};
	INFO(program << " " << (arguments.empty() ? std::string{} : arguments.front()) << ": " << ran.failure << ran.errors);
	CHECK(ran.started);
	CHECK(ran.exitCode == 0);
	return ran.started && ran.exitCode == 0;
}

bool available(char const *program)
{
	auto const ran{RunChildProcess(program, std::vector<std::string>{"--version"}, fs::path{EU07_UNIT_TESTS_SCRATCH})};
	return ran.started && ran.exitCode == 0;
}

std::vector<Change> sorted(std::vector<Change> changes)
{
	std::ranges::sort(changes, {}, &Change::path);
	return changes;
}

// the paths of a scenery as the editor gives them: its scenery file and the folder of its terrain
std::vector<std::string> const kScenery{"scenery/a.scn", "terrain/t/"};

std::string read(fs::path const &path)
{
	std::ifstream input{path, std::ios::binary};
	return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
}

// a clone of the bare repository Remote in Folder/Name, with the settings of the tests
fs::path cloneOf(fs::path const &folder, char const *remote, char const *name)
{
	REQUIRE(run(folder, "git", {"clone", "--quiet", remote, name}));
	auto const copy{folder / name};
	REQUIRE(run(copy, "git", {"config", "user.name", "test"}));
	REQUIRE(run(copy, "git", {"config", "user.email", "test@example.invalid"}));
	REQUIRE(run(copy, "git", {"config", "commit.gpgsign", "false"}));
	REQUIRE(run(copy, "git", {"config", "core.autocrlf", "false"}));
	REQUIRE(run(copy, "git", {"config", "core.hooksPath", "no-hooks"}));
	return copy;
}

// the changes of the scenery in Game committed with Message, as the window of the editor commits them
void commitAll(fs::path const &game, char const *message)
{
	auto const found{scenery_vcs::Read(game, kScenery)};
	REQUIRE(found.repository.has_value());
	REQUIRE(false == found.changes.empty());
	auto const committed{scenery_vcs::Read(game, kScenery, found.changes, message)};
	REQUIRE(committed.error.empty());
	REQUIRE(committed.committed == found.changes.size());
}


// the changes of the scenery, made and committed as the editor does it, the rest of the game folder left alone
void commitScenery(scenery_vcs::Repository const &repository, fs::path const &game)
{
	std::string error;
	write(game / "scenery/a.scn", "node a\n");
	write(game / "terrain/t/0_0.tch", "chunk 0");
	write(game / "data/other.txt", "not a part of the scenery");
	auto changes{repository.Changes(kScenery, error)};
	REQUIRE(changes.has_value());
	CHECK(sorted(*changes) == std::vector<Change>{{"scenery/a.scn", ChangeKind::untracked}, {"terrain/t/0_0.tch", ChangeKind::untracked}});
	REQUIRE(repository.Commit(*changes, "the first version", error));
	CHECK(error.empty());
	changes = repository.Changes(kScenery, error);
	REQUIRE(changes.has_value());
	CHECK(changes->empty());

	write(game / "scenery/a.scn", "node a\nnode b\n");
	fs::remove(game / "terrain/t/0_0.tch");
	write(game / "terrain/t/0_1.tch", "chunk 1");
	changes = repository.Changes(kScenery, error);
	REQUIRE(changes.has_value());
	CHECK(sorted(*changes) == std::vector<Change>{{"scenery/a.scn", ChangeKind::modified}, {"terrain/t/0_0.tch", ChangeKind::deleted}, {"terrain/t/0_1.tch", ChangeKind::untracked}});
	REQUIRE(repository.Commit(*changes, "the second version\n\nwith a body of\ntwo lines", error));
	changes = repository.Changes(kScenery, error);
	REQUIRE(changes.has_value());
	CHECK(changes->empty());
}

} // namespace

TEST_CASE("child process: the output, the errors and the exit code of a program run in a folder")
{
	ScratchFolder folder{"child_process_test"};
#ifdef _WIN32
	auto const ran{RunChildProcess("cmd", std::vector<std::string>{"/c", "cd & echo to the errors 1>&2 & exit 3"}, folder.path)};
#else
	auto const ran{RunChildProcess("sh", std::vector<std::string>{"-c", "pwd; echo to the errors 1>&2; exit 3"}, folder.path)};
#endif
	REQUIRE(ran.started);
	CHECK(ran.exitCode == 3);
	CHECK(fs::equivalent(fs::path{ran.output.substr(0, ran.output.find_first_of("\r\n"))}, folder.path));
	CHECK(ran.errors.starts_with("to the errors"));
}

TEST_CASE("child process: the arguments reach the program as they are, with spaces, quotes and backslashes, and the variables given")
{
	// git runs its aliases with a shell of its own, on Windows too
	if (false == available("git"))
		return;
	ScratchFolder folder{"child_process_arguments"};
	std::vector<std::string> const arguments{"a b", "say \"hi\"", "back\\slash\\", ""};
	std::vector<std::string> command{"-c", "alias.eu07args=!printf '<%s>' \"$EU07_TEST_VALUE\"", "eu07args"};
	command.insert(command.end(), arguments.begin(), arguments.end());
	auto const ran{RunChildProcess("git", command, folder.path, std::vector<std::pair<std::string, std::string>>{{"EU07_TEST_VALUE", "set for it"}})};
	REQUIRE(ran.started);
	CHECK(ran.output == "<set for it><a b><say \"hi\"><back\\slash\\><>");
}

TEST_CASE("child process: a program which isn't there isn't started")
{
	ScratchFolder folder{"child_process_missing"};
	auto const ran{RunChildProcess("eu07-no-such-program", std::vector<std::string>{}, folder.path)};
	CHECK_FALSE(ran.started);
	CHECK_FALSE(ran.failure.empty());
}

TEST_CASE("scenery vcs: the changes of git status, named from the game folder")
{
	std::string const output{std::string{"?? game/scenery/a.scn"} + '\0' + " M game/scenery/b.scm" + '\0' + "D  game/terrain/x/0_0.tch" + '\0' + "UU game/scenery/c.scm" + '\0' +
	                         "A  game/scenery/d.ctn" + '\0' + "MM game/scenery/e.scm" + '\0'};
	CHECK(scenery_vcs::ParseGitStatus(output, "game/") == std::vector<Change>{{"scenery/a.scn", ChangeKind::untracked},
	                                                                           {"scenery/b.scm", ChangeKind::modified},
	                                                                           {"terrain/x/0_0.tch", ChangeKind::deleted},
	                                                                           {"scenery/c.scm", ChangeKind::conflicted},
	                                                                           {"scenery/d.ctn", ChangeKind::added},
	                                                                           {"scenery/e.scm", ChangeKind::modified}});
	CHECK(scenery_vcs::ParseGitStatus(std::string{" D scenery/a.scn"} + '\0', "").front() == Change{"scenery/a.scn", ChangeKind::deleted});
}

TEST_CASE("scenery vcs: the changes of svn status --xml, with the entities and the separators of the system")
{
	std::string_view const xml{R"(<?xml version="1.0" encoding="UTF-8"?>
<status>
<target path="scenery">
<entry path="scenery\a&amp;b.scn"><wc-status item="modified" props="none" revision="5"><commit revision="5"/></wc-status></entry>
<entry path="scenery/new.scm"><wc-status props="none" item="unversioned"></wc-status></entry>
<entry path="scenery/gone.scm"><wc-status item="missing" props="none" revision="5"></wc-status></entry>
<entry path="scenery/props.scm"><wc-status item="normal" props="modified" revision="5"></wc-status></entry>
<entry path="scenery/same.scm"><wc-status item="normal" props="none" revision="5"></wc-status></entry>
<entry path="scenery/tree.scm"><wc-status item="normal" props="none" tree-conflicted="true" revision="5"></wc-status></entry>
<entry path="scenery/added.scm"><wc-status item="added" props="none" revision="-1"></wc-status></entry>
<entry path="scenery/removed.scm"><wc-status item="deleted" props="none" revision="5"></wc-status></entry>
</target>
</status>
)"};
	CHECK(scenery_vcs::ParseSvnStatus(xml) == std::vector<Change>{{"scenery/a&b.scn", ChangeKind::modified},
	                                                              {"scenery/new.scm", ChangeKind::untracked},
	                                                              {"scenery/gone.scm", ChangeKind::deleted},
	                                                              {"scenery/props.scm", ChangeKind::modified},
	                                                              {"scenery/tree.scm", ChangeKind::conflicted},
	                                                              {"scenery/added.scm", ChangeKind::added},
	                                                              {"scenery/removed.scm", ChangeKind::deleted}});
}

TEST_CASE("scenery vcs: git, a repository above the game folder, the files of the scenery committed and nothing else")
{
	if (false == available("git"))
		return;
	ScratchFolder folder{"scenery_vcs_git"};
	REQUIRE(run(folder.path, "git", {"init", "--quiet"}));
	// the settings of whoever runs the tests (signing, hooks, line ends) stay out of the commits of the test
	REQUIRE(run(folder.path, "git", {"config", "user.name", "test"}));
	REQUIRE(run(folder.path, "git", {"config", "user.email", "test@example.invalid"}));
	REQUIRE(run(folder.path, "git", {"config", "commit.gpgsign", "false"}));
	REQUIRE(run(folder.path, "git", {"config", "core.autocrlf", "false"}));
	REQUIRE(run(folder.path, "git", {"config", "core.hooksPath", "no-hooks"}));
	auto const game{folder.path / "game"};
	fs::create_directories(game);

	std::string error;
	auto const repository{scenery_vcs::Repository::Find(game, error)};
	REQUIRE(repository.has_value());
	CHECK(repository->Tool() == scenery_vcs::VcsTool::git);
	commitScenery(*repository, game);

	// what the window of the editor runs in the background: the repository found, the changes committed, then read again
	write(game / "scenery/a.scn", "node c\n");
	auto const before{scenery_vcs::Read(game, kScenery)};
	REQUIRE(before.repository.has_value());
	REQUIRE(before.changes == std::vector<Change>{{"scenery/a.scn", ChangeKind::modified}});
	auto const after{scenery_vcs::Read(game, kScenery, before.changes, "the third version")};
	CHECK(after.error.empty());
	CHECK(after.committed == 1);
	CHECK(after.changes.empty());

	auto const log{RunChildProcess("git", std::vector<std::string>{"log", "--format=%s"}, folder.path)};
	CHECK(log.output == "the third version\nthe second version\nthe first version\n");
	// the message goes whole, its lines as they were
	auto const body{RunChildProcess("git", std::vector<std::string>{"log", "-1", "--skip=1", "--format=%b"}, folder.path)};
	CHECK(body.output == "with a body of\ntwo lines\n\n");
	// the rest of the game folder isn't in any commit
	auto const other{RunChildProcess("git", std::vector<std::string>{"status", "--porcelain", "--", "game/data"}, folder.path)};
	CHECK(other.output == "?? game/data/\n");
}

TEST_CASE("scenery vcs: svn, a working copy of the game folder, the files of the scenery committed and nothing else")
{
	if (false == available("svn") || false == available("svnadmin"))
		return;
	ScratchFolder folder{"scenery_vcs_svn"};
	REQUIRE(run(folder.path, "svnadmin", {"create", "repository"}));
	auto const absolute{fs::absolute(folder.path / "repository").generic_string()};
	auto const url{std::string{"file://"} + (absolute.starts_with('/') ? "" : "/") + absolute};
	REQUIRE(run(folder.path, "svn", {"checkout", "--quiet", url, "game"}));
	auto const game{folder.path / "game"};
	// the folders of the game data are there already in a working copy of it
	fs::create_directories(game / "scenery");
	fs::create_directories(game / "terrain");
	REQUIRE(run(game, "svn", {"add", "--quiet", "scenery", "terrain"}));
	REQUIRE(run(game, "svn", {"commit", "--quiet", "-m", "the folders"}));

	std::string error;
	auto const repository{scenery_vcs::Repository::Find(game, error)};
	REQUIRE(repository.has_value());
	CHECK(repository->Tool() == scenery_vcs::VcsTool::svn);
	commitScenery(*repository, game);

	REQUIRE(run(game, "svn", {"update", "--quiet"}));
	auto const log{RunChildProcess("svn", std::vector<std::string>{"log", "--quiet", "--xml"}, game)};
	CHECK(std::ranges::count(log.output, '\n') > 0);
	CHECK(log.output.find("revision=\"3\"") != std::string::npos);
	auto const other{RunChildProcess("svn", std::vector<std::string>{"status", "data"}, game)};
	CHECK(other.output.starts_with("?"));
}

TEST_CASE("scenery vcs: git, a commit pushed, the commits of another clone pulled, a pull git can't fast-forward refused")
{
	if (false == available("git"))
		return;
	ScratchFolder folder{"scenery_vcs_git_remote"};
	REQUIRE(run(folder.path, "git", {"init", "--quiet", "--bare", "remote.git"}));
	auto const game{cloneOf(folder.path, "remote.git", "game")};

	// the first commit of the game folder goes to the remote, the branch gets its upstream
	write(game / "scenery/a.scn", "node a\n");
	commitAll(game, "the first version");
	std::string error;
	auto const repository{scenery_vcs::Repository::Find(game, error)};
	REQUIRE(repository.has_value());
	CHECK_FALSE(repository->Unpushed().has_value());
	auto const pushed{scenery_vcs::Push(game, kScenery)};
	CHECK(pushed.error.empty());
	CHECK(pushed.unpushed == std::optional<int>{0});

	// another clone changes the scenery and pushes it: the pull brings it in, and tells which files of the scenery it changed
	auto const other{cloneOf(folder.path, "remote.git", "other")};
	write(other / "scenery/a.scn", "node a\nnode b\n");
	REQUIRE(run(other, "git", {"commit", "--quiet", "-am", "from the other clone"}));
	REQUIRE(run(other, "git", {"push", "--quiet"}));
	auto const pulled{scenery_vcs::Pull(game, kScenery)};
	CHECK(pulled.error.empty());
	CHECK(pulled.updated == std::vector<std::string>{"scenery/a.scn"});
	CHECK(read(game / "scenery/a.scn") == "node a\nnode b\n");
	CHECK(pulled.changes.empty());

	// both commit: the branches part, git doesn't merge them on its own, and the game folder stays as it was
	write(other / "scenery/a.scn", "node a\nnode c\n");
	REQUIRE(run(other, "git", {"commit", "--quiet", "-am", "the other one again"}));
	REQUIRE(run(other, "git", {"push", "--quiet"}));
	write(game / "scenery/a.scn", "node a\nnode d\n");
	commitAll(game, "the game folder again");
	auto const refused{scenery_vcs::Pull(game, kScenery)};
	CHECK_FALSE(refused.error.empty());
	CHECK(refused.updated.empty());
	CHECK(read(game / "scenery/a.scn") == "node a\nnode d\n");
	CHECK(refused.unpushed == std::optional<int>{1});
}

TEST_CASE("scenery vcs: svn, the commits of another working copy updated, a change of both in conflict")
{
	if (false == available("svn") || false == available("svnadmin"))
		return;
	ScratchFolder folder{"scenery_vcs_svn_remote"};
	REQUIRE(run(folder.path, "svnadmin", {"create", "repository"}));
	auto const absolute{fs::absolute(folder.path / "repository").generic_string()};
	auto const url{std::string{"file://"} + (absolute.starts_with('/') ? "" : "/") + absolute};
	REQUIRE(run(folder.path, "svn", {"checkout", "--quiet", url, "game"}));
	auto const game{folder.path / "game"};
	fs::create_directories(game / "scenery");
	fs::create_directories(game / "terrain");
	REQUIRE(run(game, "svn", {"add", "--quiet", "scenery", "terrain"}));
	REQUIRE(run(game, "svn", {"commit", "--quiet", "-m", "the folders"}));
	write(game / "scenery/a.scn", "node a\n");
	commitAll(game, "the first version");
	REQUIRE(run(folder.path, "svn", {"checkout", "--quiet", url, "other"}));
	auto const other{folder.path / "other"};

	write(other / "scenery/a.scn", "node a\nnode b\n");
	REQUIRE(run(other, "svn", {"commit", "--quiet", "-m", "from the other copy"}));
	auto const pulled{scenery_vcs::Pull(game, kScenery)};
	CHECK(pulled.error.empty());
	CHECK(pulled.updated == std::vector<std::string>{"scenery/a.scn"});
	CHECK(read(game / "scenery/a.scn") == "node a\nnode b\n");
	CHECK_FALSE(pulled.unpushed.has_value());

	// the same line changed in both: the update leaves the file in conflict, which the window shows and won't commit
	write(other / "scenery/a.scn", "node a\nnode c\n");
	REQUIRE(run(other, "svn", {"commit", "--quiet", "-m", "the other one again"}));
	write(game / "scenery/a.scn", "node a\nnode d\n");
	auto const conflict{scenery_vcs::Pull(game, kScenery)};
	CHECK(conflict.error.empty());
	CHECK(conflict.changes == std::vector<Change>{{"scenery/a.scn", ChangeKind::conflicted}});
}
