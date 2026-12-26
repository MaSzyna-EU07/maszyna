"""Installs MaSzyna on macOS from the GOG offline installer (setup_maszyna_*.exe with its .bin parts next to it): unpacks the
game data with innoextract, leaves out what only Windows runs (the simulator with its DLLs, the Windows Python, the
redistributables and the Windows tools) and puts the macOS package (MaSzyna.app and what goes with it) into the game folder.

  python3 tools/macos/install_gog.py --installer <setup_maszyna_*.exe> --target <game folder> [--package <package-macos>]

--package is build/package-macos of this repository by default (cmake --build build --target macos_package). The game folder
has to be new or empty, so an installation already there is never touched. innoextract comes from Homebrew
(brew install innoextract). The full installer is the newest build, so the GOG patches aren't needed.
"""

import argparse
import shutil
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]

# what of the game folder only Windows runs: whole folders, and files at its top
WINDOWS_FOLDERS = {"python64", "__redist", "commonappdata", "programy_na_potrzeby_symulatora", "tmp"}
WINDOWS_FILES = {"bin_win_x64.zip", "bin_linux_x64.zip"}
WINDOWS_SUFFIXES = {".exe", ".dll", ".pdb", ".map", ".bat"}


def windows_only(relative):
    """Whether the entry of the game folder at this path (relative to it) is of no use on macOS."""
    top = relative.parts[0].lower()
    if top in WINDOWS_FOLDERS:
        return True
    return len(relative.parts) == 1 and (top in WINDOWS_FILES or relative.suffix.lower() in WINDOWS_SUFFIXES)


def merge(source, target):
    """Moves what source has and target doesn't into target, folder by folder; what both have stays as target has it."""
    for entry in source.iterdir():
        there = target / entry.name
        if not there.exists():
            shutil.move(str(entry), str(there))
        elif entry.is_dir() and there.is_dir():
            merge(entry, there)


def size_of(path):
    if path.is_file() or path.is_symlink():
        return path.lstat().st_size
    return sum(p.lstat().st_size for p in path.rglob("*") if p.is_file())



def leave_out_windows_only(target):
    removed = 0
    for entry in sorted(target.iterdir()):
        if not windows_only(entry.relative_to(target)):
            continue
        removed += size_of(entry)
        if entry.is_dir() and not entry.is_symlink():
            shutil.rmtree(entry)
        else:
            entry.unlink()
    return removed


def copy_package(package, target):
    for entry in package.iterdir():
        if entry.is_dir():
            shutil.copytree(entry, target / entry.name, symlinks=True, dirs_exist_ok=True)
        else:
            shutil.copy2(entry, target / entry.name)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--installer", required=True, type=Path, help="setup_maszyna_*.exe of GOG")
    parser.add_argument("--target", required=True, type=Path, help="the game folder to make")
    parser.add_argument("--package", type=Path, default=REPO / "build" / "package-macos", help="the macOS package")
    args = parser.parse_args()

    target = args.target.expanduser().resolve()
    # resolved, the path starts with "/", so innoextract can't take it for an option
    installer = args.installer.expanduser().resolve()
    if not installer.is_file():
        sys.exit(f"no installer {installer}")
    if not (args.package / "MaSzyna.app").is_dir():
        sys.exit(f"no MaSzyna.app in {args.package}: cmake --build build --target macos_package makes it")
    if target.exists() and (not target.is_dir() or any(target.iterdir())):
        sys.exit(f"{target} isn't an empty folder: give a new one")
    innoextract = shutil.which("innoextract")
    if innoextract is None:
        sys.exit("no innoextract: brew install innoextract")

    print(f"Unpacking {installer.name} into {target} (a few minutes)...", flush=True)
    target.mkdir(parents=True, exist_ok=True)
    # the temporary files of the installer (its own tools) aren't extracted at all
    subprocess.run([innoextract, "--gog", "--exclude-temp", "--quiet", "--output-dir", str(target), "--", str(installer)],  # NOSONAR(S8705) the path is resolved and after --, the user runs it on their own machine
                   check=True)

    # files the installer puts into {app}\app go to the game folder as well (scripts/kilometry, which a cab screen writes to)
    if (target / "app").is_dir():
        merge(target / "app", target)
        shutil.rmtree(target / "app")

    removed = leave_out_windows_only(target)
    print(f"Left out what only Windows runs: {removed / 2**20:.0f} MiB")

    copy_package(args.package, target)
    print(f"MaSzyna is installed: open {target / 'MaSzyna.app'}")


if __name__ == "__main__":
    main()
