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
