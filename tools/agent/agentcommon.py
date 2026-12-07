"""What the scripts of tools/agent share: the settings taken from EU07_* variables, finding cmake, short paths.

Every setting of these scripts is a command line option, and has an EU07_* variable as its default, so each user sets
the paths of their own machine once (for Claude Code: the "env" of .claude/settings.local.json) and none is written
into the scripts.
"""

import glob
import os
import shutil
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]

# a pipe is written in the ANSI code page by default on Windows, and a character outside it (or the U+FFFD of a byte
# read with errors="replace") would stop the script instead of being printed
for stream in (sys.stdout, sys.stderr):
    stream.reconfigure(encoding="utf-8", errors="replace")


def setting(name, default=None):
    """The value of the variable EU07_<name>, or the default when it isn't set or is empty."""
    value = os.environ.get("EU07_" + name, "").strip()
    return value if value else default


def find_cmake():
    """cmake from EU07_CMAKE, the PATH, or the usual places of an installation on Windows."""
    given = setting("CMAKE")
    if given:
        return given
    found = shutil.which("cmake")
    if found:
        return found
    if sys.platform == "win32":
        patterns = [
            os.path.expandvars(r"%LOCALAPPDATA%\Microsoft\WinGet\Packages\Kitware.CMake_*\*\bin\cmake.exe"),
            os.path.expandvars(r"%ProgramFiles%\CMake\bin\cmake.exe"),
            os.path.expandvars(r"%ProgramFiles%\Microsoft Visual Studio\*\*\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe"),
        ]
        for pattern in patterns:
            hits = sorted(glob.glob(pattern))
            if hits:
                return hits[-1]
    sys.exit("cmake not found: put it on the PATH or set EU07_CMAKE")


def short(path, base=REPO):
    """The path relative to base when it is under it, with forward slashes, to keep the output short."""
    text = str(path).replace("\\", "/")
    root = str(base).replace("\\", "/").rstrip("/") + "/"
    if text.lower().startswith(root.lower()):
        return text[len(root):]
    return text


def git(*args, cwd=REPO, check=True):
    """Runs git and returns its standard output, stripped."""
    result = subprocess.run(["git", *args], cwd=cwd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if check and result.returncode != 0:
        raise RuntimeError(f"git {' '.join(args)} failed in {cwd}: {result.stderr.strip()}")
    return result.stdout.strip()
