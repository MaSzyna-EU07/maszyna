"""Makes a new git worktree (or clone) of the repository buildable: fills the submodules, nested ones too, from a checkout
that already has them (no download where it can), and copies the DLLs the unit tests need (lua51.dll) into the build folder.

  python tools/agent/setup_worktree.py [--target <worktree>] [--source <checkout with submodules>] [--runtime-from <folder>]

Defaults: --target the repository this script is in; --source the main worktree of the repository (the first of
`git worktree list`); --runtime-from <source>/<EU07_BUILD_DIR or build>/bin/<EU07_BUILD_CONFIG or RelWithDebInfo>.
A submodule whose commit the source doesn't have is downloaded from its own URL; when that fails too, its files are
copied from the source.
"""

import argparse
import shutil
import sys
from pathlib import Path

from agentcommon import REPO, git, setting  # also makes the output UTF-8


def submodules(repo):
    """(name, path) of the submodules the .gitmodules of the repository lists."""
    if not (repo / ".gitmodules").exists():
        return []
    listing = git("config", "-f", ".gitmodules", "--get-regexp", r"^submodule\..*\.path$", cwd=repo, check=False)
    result = []
    for line in listing.splitlines():
        key, path = line.split(" ", 1)
        result.append((key[len("submodule."):-len(".path")], path))
    return result


def is_empty(folder):
    return not folder.exists() or not any(p.name != ".git" for p in folder.iterdir())


def fill(repo, source, report):
    for name, path in submodules(repo):
        target, local = repo / path, source / path if source else None
        git("submodule", "init", "--", path, cwd=repo, check=False)
        done = False
        if local and (local / ".git").exists():
            git("config", f"submodule.{name}.url", local.as_posix(), cwd=repo)
            git("-c", "protocol.file.allow=always", "submodule", "update", "--", path, cwd=repo, check=False)
            done = not is_empty(target)
            git("submodule", "sync", "--", path, cwd=repo, check=False)  # the URL of .gitmodules again
            if done:
                report.append(f"{path}: from {local}")
        if not done:
            git("submodule", "update", "--", path, cwd=repo, check=False)
            done = not is_empty(target)
            if done:
                report.append(f"{path}: downloaded")
        if not done and local and not is_empty(local):
            shutil.copytree(local, target, dirs_exist_ok=True, ignore=shutil.ignore_patterns(".git"))
            stray = target / ".git"
            if stray.is_file():
                stray.unlink()  # a gitfile pointing nowhere breaks `git status` in it
            report.append(f"{path}: COPIED from {local} (not a git checkout)")
            continue
        if not done:
            report.append(f"{path}: EMPTY, fill it by hand")
            continue
        fill(target, local if local and local.exists() else None, report)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--target", default=str(REPO))
    parser.add_argument("--source")
    parser.add_argument("--runtime-from")
    args = parser.parse_args()

    target = Path(args.target).resolve()
    if args.source:
        source = Path(args.source).resolve()
    else:
        first = git("worktree", "list", "--porcelain", cwd=target).splitlines()[0]
        source = Path(first.split(" ", 1)[1]).resolve()
    if source == target:
        source = None
        print("this is the main worktree: the submodules are downloaded")

    report = []
    fill(target, source, report)
    for line in report:
        print("  " + line)

    build, config = setting("BUILD_DIR", "build"), setting("BUILD_CONFIG", "RelWithDebInfo")
    if Path(build).is_absolute():
        # the same folder for the source and the target: give the build folder relative to the checkout
        print(f"EU07_BUILD_DIR is absolute ({build}), so the build folder of this worktree isn't known: no DLLs copied. "
              "Set it relative (such as build), or copy lua51.dll into <build>/bin/<config> by hand")
        build = None
    runtime = None
    if args.runtime_from:
        runtime = Path(args.runtime_from)
    elif build is not None and source is not None:
        runtime = source / build / "bin" / config
    if build is not None and runtime and runtime.is_dir():
        bin_dir = target / build / "bin" / config
        bin_dir.mkdir(parents=True, exist_ok=True)
        copied = [dll.name for dll in runtime.glob("*.dll") if not (bin_dir / dll.name).exists()]
        for name in copied:
            shutil.copy2(runtime / name, bin_dir / name)
        print(f"DLLs copied into {bin_dir}: {', '.join(copied) if copied else 'none needed'}")
    elif build is not None and sys.platform == "win32":
        print("no folder to take the DLLs from: put lua51.dll into <build>/bin/<config>, or the unit tests end with 0xC0000135")
    return 1 if any("EMPTY" in line for line in report) else 0


if __name__ == "__main__":
    sys.exit(main())
