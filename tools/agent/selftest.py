"""Runs a script of the editor self-test (EU07_EDITOR_SELFTEST) safely and returns only its outcome: the exit code, the
screenshots, the lines the test logged and a summary of the log.

  python tools/agent/selftest.py --script case.txt --scenery td.scn [--exe ...] [--game-dir ...] [--timeout 600] [--max-mem-gb 8]

- The exe has to be built with -DWITH_EDITOR_SELFTESTS=ON. Defaults: EU07_SELFTEST_EXE (else EU07_EXE), EU07_GAME_DIR.
- The scenery is copied to scenery/zz_agent_<time>.scn and the copy is deleted afterwards. Files it includes aren't copied: the
  scenery files changed by the run, apart from the copy, are listed at the end, so a `save` that reached one is seen.
- The run gets an extra settings file (-ini): its own logs in logs/ (multiplelogs, so log.txt stays as it is), screenshots
  into a folder of its own, convertmodels 0 (nothing written into the data). --ini adds a file of your own on top.
- The run is stopped after --timeout seconds or when it takes more than --max-mem-gb of memory.
- Logs and screenshots are moved to --out (default: a new folder in the temporary folder), outside the game folder.
"""

import argparse
import ctypes
import os
import shutil
import subprocess
import sys
import tempfile
import time
from datetime import datetime
from pathlib import Path

from agentcommon import setting

HERE = Path(__file__).resolve().parent


def memory_of(pid):
    """The working set of the process in bytes, 0 when it can't be read."""
    if sys.platform == "win32":
        class Counters(ctypes.Structure):
            _fields_ = [("cb", ctypes.c_ulong), ("PageFaultCount", ctypes.c_ulong)] + [
                (name, ctypes.c_size_t) for name in ("PeakWorkingSetSize", "WorkingSetSize", "QuotaPeakPagedPoolUsage",
                                                     "QuotaPagedPoolUsage", "QuotaPeakNonPagedPoolUsage",
                                                     "QuotaNonPagedPoolUsage", "PagefileUsage", "PeakPagefileUsage")]
        handle = ctypes.windll.kernel32.OpenProcess(0x1000 | 0x0010, False, pid)  # query limited information, vm read
        if not handle:
            return 0
        counters = Counters()
        counters.cb = ctypes.sizeof(Counters)
        ok = ctypes.windll.psapi.GetProcessMemoryInfo(handle, ctypes.byref(counters), counters.cb)
        ctypes.windll.kernel32.CloseHandle(handle)
        return counters.WorkingSetSize if ok else 0
    try:
        for line in Path(f"/proc/{pid}/status").read_text().splitlines():
            if line.startswith("VmRSS:"):
                return int(line.split()[1]) * 1024
    except OSError:
        pass
    return 0


def scenery_state(folder):
    return {path: (stat.st_mtime_ns, stat.st_size) for path in folder.rglob("*") if path.is_file() for stat in [path.stat()]}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--script", required=True, help="the self-test script: one command per line, # for comments")
    parser.add_argument("--scenery", help="the scenery file under scenery/ (copied); none: the editor without a scenery")
    parser.add_argument("--exe", default=setting("SELFTEST_EXE", setting("EXE")))
    parser.add_argument("--game-dir", default=setting("GAME_DIR"))
    parser.add_argument("--ini", help="a settings file of your own, read on top of the one the run gets")
    parser.add_argument("--timeout", type=int, default=600, help="seconds")
    parser.add_argument("--max-mem-gb", type=float, default=float(setting("SELFTEST_MAX_MEM_GB", "8")))
    parser.add_argument("--out", help="where logs and screenshots go")
    parser.add_argument("--hidden", action="store_true", help="the window not shown (EU07_EDITOR_SELFTEST_HIDDEN)")
    args = parser.parse_args()
    if not args.exe or not args.game_dir:
        sys.exit("give --exe and --game-dir, or set EU07_SELFTEST_EXE (or EU07_EXE) and EU07_GAME_DIR")

    exe = Path(args.exe).resolve()
    game = Path(args.game_dir).resolve()
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out = Path(args.out).resolve() if args.out else Path(tempfile.gettempdir()) / f"eu07-selftest-{stamp}"
    if out.is_relative_to(game):
        sys.exit("--out has to be outside the game folder")
    out.mkdir(parents=True, exist_ok=True)

    shots = game / f"zz_agent_shots_{stamp}"  # relative in the settings: a path with spaces wouldn't parse
    settings = out / "selftest.ini"
    settings.write_text(f"multiplelogs yes\ndebuglog 1\nconvertmodels 0\nscreenshotsdir {shots.name}\n", encoding="utf-8")
    shots.mkdir()

    scenery_dir = game / "scenery"
    copy = None
    command = [str(exe), "-ini", str(settings)]
    if args.ini:
        command += ["-ini", str(Path(args.ini).resolve())]
    if args.scenery:
        source = scenery_dir / args.scenery
        if not source.exists():
            sys.exit(f"no {source}")
        copy = scenery_dir / f"zz_agent_{stamp}{source.suffix}"
        shutil.copy2(source, copy)
        command += ["-edit", copy.name]
    else:
        command += ["-edit"]
    before = scenery_state(scenery_dir) if scenery_dir.exists() else {}
    logs_before = set((game / "logs").glob("*.txt"))

    env = dict(os.environ)
    env["EU07_EDITOR_SELFTEST"] = str(Path(args.script).resolve())
    if args.hidden:
        env["EU07_EDITOR_SELFTEST_HIDDEN"] = "1"
    env["PATH"] = os.pathsep.join([str(exe.parent), str(game), env.get("PATH", "")])  # the DLLs of the game

    started = time.monotonic()
    stopped = None
    peak = 0
    stdout_path = out / "stdout.txt"
    try:
        with open(stdout_path, "w", encoding="utf-8", errors="replace") as stdout:
            process = subprocess.Popen(command, cwd=game, env=env, stdout=stdout, stderr=subprocess.STDOUT)
            while process.poll() is None:
                time.sleep(1)
                peak = max(peak, memory_of(process.pid))
                if time.monotonic() - started > args.timeout:
                    stopped = f"timeout of {args.timeout} s"
                elif peak > args.max_mem_gb * 2**30:
                    stopped = f"memory over {args.max_mem_gb} GB"
                if stopped:
                    process.kill()  # only the process this script started
                    process.wait()
            code = process.returncode
    finally:
        changed = []
        if scenery_dir.exists():
            after = scenery_state(scenery_dir)
            changed = [p for p, s in after.items() if before.get(p) != s and p != copy]
        if copy and copy.exists():
            copy.unlink()
        for shot in shots.glob("*"):
            shutil.move(str(shot), out / shot.name)
        shutil.rmtree(shots, ignore_errors=True)
        new_logs = [p for p in (game / "logs").glob("*.txt") if p not in logs_before] if (game / "logs").exists() else []
        for log in new_logs:
            shutil.move(str(log), out / log.name)

    print(f"exit {code} (0x{code & 0xFFFFFFFF:08X}) after {int(time.monotonic() - started)} s, peak memory {peak / 2**30:.1f} GB"
          + (f", STOPPED: {stopped}" if stopped else ""))
    if code & 0xFFFFFFFF == 0xC0000135:
        print("  0xC0000135: a DLL is missing; put the game's *.dll next to the exe or in the game folder")
    print(f"output: {out}")
    for shot in sorted(out.glob("*.png")):
        print(f"  screenshot {shot}")
    for path in changed:
        print(f"  WARNING: the run changed {path}")
    log = next(iter(sorted(out.glob("log*.txt"))), None)
    if log:
        print("--- lines of the self-test:")
        subprocess.run([sys.executable, str(HERE / "gamelog.py"), str(log), "--grep", "selftest|self-test", "--limit", "60"])
        print("--- log:")
        subprocess.run([sys.executable, str(HERE / "gamelog.py"), str(log), "--limit", "25", "--tail", "10"])
    else:
        print("no log written: did the game start at all? see " + str(stdout_path))
    return 0 if code == 0 and not stopped else 1


if __name__ == "__main__":
    sys.exit(main())
