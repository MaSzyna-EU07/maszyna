"""Runs a script of the editor self-test (EU07_EDITOR_SELFTEST) safely and returns only its outcome: the exit code, the
screenshots, the lines the test logged and a summary of the log.

  python tools/agent/selftest.py --script case.txt --scenery td.scn [--exe ...] [--game-dir ...] [--timeout 600] [--max-mem-gb 8]

- The exe has to be built with -DWITH_EDITOR_SELFTESTS=ON. Defaults: EU07_SELFTEST_EXE (else EU07_EXE), EU07_GAME_DIR.
- The scenery is copied to scenery/zz_agent_<time>.scn and the copy is deleted afterwards.
- A script that writes scenery files (save, layermerge, terrainconvert, btfcheck) runs only with --allow-save. Then the
  files the scenery includes are backed up first and put back afterwards; what the run wrote into them is kept in
  <out>/saved/. Any other scenery file the run changed is listed.
- The run gets an extra settings file (-ini): its own logs in logs/ (multiplelogs, so log.txt stays as it is), screenshots
  into a folder of its own, convertmodels 0 (nothing written into the data). --ini adds a file of your own on top.
- The run is stopped after --timeout seconds or when its private memory passes --max-mem-gb. On Windows the game is in
  a job object, so it ends with this script however the script ends; on Linux it gets a signal when the script dies.
- Logs and screenshots are moved to --out (default: a new folder in the temporary folder), outside the game folder.
"""

import argparse
import ctypes
import filecmp
import os
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import time
from datetime import datetime
from pathlib import Path

from agentcommon import setting

HERE = Path(__file__).resolve().parent
WRITING = re.compile(r"^\s*(save|layermerge|terrainconvert|btfcheck)\b", re.MULTILINE)
INCLUDE = re.compile(r"\binclude\s+([^\s;]+)", re.IGNORECASE)


class _Counters(ctypes.Structure):
    _fields_ = [("cb", ctypes.c_ulong), ("PageFaultCount", ctypes.c_ulong)] + [
        (name, ctypes.c_size_t) for name in ("PeakWorkingSetSize", "WorkingSetSize", "QuotaPeakPagedPoolUsage",
                                             "QuotaPagedPoolUsage", "QuotaPeakNonPagedPoolUsage", "QuotaNonPagedPoolUsage",
                                             "PagefileUsage", "PeakPagefileUsage")]


class _BasicLimits(ctypes.Structure):
    _fields_ = [("PerProcessUserTimeLimit", ctypes.c_int64), ("PerJobUserTimeLimit", ctypes.c_int64),
                ("LimitFlags", ctypes.c_uint32), ("MinimumWorkingSetSize", ctypes.c_size_t),
                ("MaximumWorkingSetSize", ctypes.c_size_t), ("ActiveProcessLimit", ctypes.c_uint32),
                ("Affinity", ctypes.c_size_t), ("PriorityClass", ctypes.c_uint32), ("SchedulingClass", ctypes.c_uint32)]


class _ExtendedLimits(ctypes.Structure):
    _fields_ = [("BasicLimitInformation", _BasicLimits), ("IoInfo", ctypes.c_uint64 * 6),
                ("ProcessMemoryLimit", ctypes.c_size_t), ("JobMemoryLimit", ctypes.c_size_t),
                ("PeakProcessMemoryUsed", ctypes.c_size_t), ("PeakJobMemoryUsed", ctypes.c_size_t)]


def windows_job(process, memory_limit):
    """Puts the process into a job that kills it when the job's handle closes (this script ending in any way), with a
    hard limit of its memory. The handle is returned so it stays open as long as the script runs."""
    kernel32 = ctypes.windll.kernel32
    kernel32.CreateJobObjectW.restype = ctypes.c_void_p
    job = kernel32.CreateJobObjectW(None, None)
    if not job:
        return None
    limits = _ExtendedLimits()
    limits.BasicLimitInformation.LimitFlags = 0x2000 | 0x100  # kill on job close, process memory
    limits.ProcessMemoryLimit = memory_limit
    kernel32.SetInformationJobObject(ctypes.c_void_p(job), 9, ctypes.byref(limits), ctypes.sizeof(limits))
    kernel32.AssignProcessToJobObject(ctypes.c_void_p(job), ctypes.c_void_p(int(process._handle)))
    return job


def die_with_parent():
    """Linux: the game gets SIGKILL when this script dies (prctl PR_SET_PDEATHSIG)."""
    try:
        ctypes.CDLL("libc.so.6").prctl(1, signal.SIGKILL)
    except OSError:
        pass


def memory_of(pid):
    """The private memory of the process in bytes (what fills the machine), 0 when it can't be read."""
    if sys.platform == "win32":
        handle = ctypes.windll.kernel32.OpenProcess(0x1000 | 0x0010, False, pid)  # query limited information, vm read
        if not handle:
            return 0
        counters = _Counters()
        counters.cb = ctypes.sizeof(_Counters)
        ok = ctypes.windll.psapi.GetProcessMemoryInfo(handle, ctypes.byref(counters), counters.cb)
        ctypes.windll.kernel32.CloseHandle(handle)
        return counters.PagefileUsage if ok else 0
    try:
        for line in Path(f"/proc/{pid}/status").read_text().splitlines():
            if line.startswith("VmRSS:"):
                return int(line.split()[1]) * 1024
    except OSError:
        pass
    return 0


def scenery_state(folder):
    return {path: (stat.st_mtime_ns, stat.st_size) for path in folder.rglob("*") if path.is_file() for stat in [path.stat()]}


def included_files(scenery_dir, top):
    """The files the scenery includes, those they include too, as far as they exist under scenery/ or the game folder."""
    found, pending = [], [top]
    while pending:
        text = pending.pop().read_text(encoding="cp1250", errors="replace")
        for name in INCLUDE.findall(text):
            for base in (scenery_dir, scenery_dir.parent):
                # not resolve(): scenery/ may be a link into a data working copy, and the paths have to stay comparable
                path = Path(os.path.normpath(base / name.replace("\\", "/")))
                if path.is_file() and path not in found:
                    found.append(path)
                    pending.append(path)
                    break
    return found


def move_out(source, target):
    try:
        shutil.move(str(source), target)
    except OSError as error:
        print(f"  could not move {source}: {error}")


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
    parser.add_argument("--allow-save", action="store_true", help="let the script write scenery files (see above)")
    parser.add_argument("--hidden", action="store_true", help="the window not shown (EU07_EDITOR_SELFTEST_HIDDEN)")
    args = parser.parse_args()
    if not args.exe or not args.game_dir:
        sys.exit("give --exe and --game-dir, or set EU07_SELFTEST_EXE (or EU07_EXE) and EU07_GAME_DIR")
    script = Path(args.script).resolve()
    if WRITING.search(script.read_text(encoding="utf-8", errors="replace")) and not args.allow_save:
        sys.exit("the script writes scenery files (save, layermerge, terrainconvert or btfcheck): give --allow-save, "
                 "which backs up the included files and puts them back afterwards")

    exe = Path(args.exe).resolve()
    game = Path(args.game_dir).resolve()
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out = Path(args.out).resolve() if args.out else Path(tempfile.gettempdir()) / f"eu07-selftest-{stamp}"
    if out.is_relative_to(game):
        sys.exit("--out has to be outside the game folder")
    if out.is_dir() and any(out.iterdir()):
        # checked before anything is copied into the game folder; a folder of an earlier run would mix with this one
        sys.exit(f"--out {out} is not empty")
    out.mkdir(parents=True, exist_ok=True)

    shots = game / f"zz_agent_shots_{stamp}"  # relative in the settings: a path with spaces wouldn't parse
    settings = out / "selftest.ini"
    settings.write_text(f"multiplelogs yes\ndebuglog 1\nconvertmodels 0\nscreenshotsdir {shots.name}\n", encoding="utf-8")
    shots.mkdir()

    scenery_dir = game / "scenery"
    copy = None
    backups = []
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
        if args.allow_save:
            (out / "backup").mkdir()
            for index, path in enumerate(included_files(scenery_dir, source)):
                backup = out / "backup" / f"{index}_{path.name}"
                shutil.copy2(path, backup)
                backups.append((path, backup))
    else:
        command += ["-edit"]
    before = scenery_state(scenery_dir) if scenery_dir.exists() else {}
    logs_before = set((game / "logs").glob("*.txt"))

    env = dict(os.environ)
    env["EU07_EDITOR_SELFTEST"] = str(script)
    if args.hidden:
        env["EU07_EDITOR_SELFTEST_HIDDEN"] = "1"
    env["PATH"] = os.pathsep.join([str(exe.parent), str(game), env.get("PATH", "")])  # the DLLs of the game

    limit = int(args.max_mem_gb * 2**30)
    started = time.monotonic()
    stopped = None
    peak = 0
    code = None
    process = None
    stdout_path = out / "stdout.txt"
    try:
        with open(stdout_path, "w", encoding="utf-8", errors="replace") as stdout:
            extra = {} if sys.platform == "win32" else {"preexec_fn": die_with_parent}
            process = subprocess.Popen(command, cwd=game, env=env, stdout=stdout, stderr=subprocess.STDOUT, **extra)
            job = windows_job(process, limit + limit // 4) if sys.platform == "win32" else None  # noqa: F841, kept open
            while process.poll() is None:
                time.sleep(1)
                peak = max(peak, memory_of(process.pid))
                if time.monotonic() - started > args.timeout:
                    stopped = f"timeout of {args.timeout} s"
                elif peak > limit:
                    stopped = f"memory over {args.max_mem_gb} GB"
                if stopped:
                    break
    finally:
        # however the loop ended (a limit, Ctrl+C, an exception), the game this script started doesn't outlive it
        if process is not None and process.poll() is None:
            process.kill()
        if process is not None:
            code = process.wait()
        changed = []
        if scenery_dir.exists():
            after = scenery_state(scenery_dir)
            changed = [p for p, s in after.items() if before.get(p) != s and p != copy]
        restored = set()
        for path, backup in backups:
            # by content: only a file the run really changed is put back
            if path.exists() and filecmp.cmp(path, backup, shallow=False):
                continue
            (out / "saved").mkdir(exist_ok=True)
            if path.exists():
                shutil.copy2(path, out / "saved" / backup.name)
            shutil.copy2(backup, path)
            restored.add(path)
        if copy and copy.exists() and args.allow_save:
            (out / "saved").mkdir(exist_ok=True)
            shutil.copy2(copy, out / "saved" / copy.name)
        if copy:
            # the copy and what the game made of it (the binary cache .sbt), and what the editor keeps beside it: the journal
            # of its versions (.scn.history, a folder) and its description (.scn.notes.txt)
            for own in scenery_dir.glob(f"{copy.stem}.*"):
                if own.is_dir() and not own.is_symlink():
                    shutil.rmtree(own, ignore_errors=True)
                else:
                    own.unlink(missing_ok=True)
            # the heightmap terrain the editor saves for the copy (editorTerrainStreamer: terrain/<scenery stem>)
            terrain = game / "terrain" / copy.stem
            if terrain.is_dir():
                if args.allow_save:
                    shutil.copytree(terrain, out / "saved" / "terrain" / copy.stem, dirs_exist_ok=True)
                shutil.rmtree(terrain, ignore_errors=True)
            changed = [p for p in changed if not p.name.startswith(copy.stem + ".")]
        for shot in shots.glob("*"):
            move_out(shot, out / shot.name)
        shutil.rmtree(shots, ignore_errors=True)
        # only the logs of this run: another game may be running in the same folder and writing its own there
        mark = f"({copy.stem})" if copy else None
        new_logs = [p for p in (game / "logs").glob("*.txt")
                    if p not in logs_before and (mark is None or mark in p.name)] if (game / "logs").exists() else []
        for log in new_logs:
            move_out(log, out / log.name)

    print(f"exit {code} (0x{code & 0xFFFFFFFF:08X}) after {int(time.monotonic() - started)} s, peak private memory "
          f"{peak / 2**30:.1f} GB" + (f", STOPPED: {stopped}" if stopped else ""))
    if code & 0xFFFFFFFF == 0xC0000135:
        print("  0xC0000135: a DLL is missing; put the game's *.dll next to the exe or in the game folder")
    print(f"output: {out}")
    for shot in sorted(out.glob("*.png")):
        print(f"  screenshot {shot}")
    if backups:
        print(f"  {len(backups)} included files backed up, {len(restored)} changed by the run and put back"
              + (f" (what it wrote is in {out / 'saved'})" if restored else ""))
        for path in sorted(restored)[:10]:
            print(f"    {path}")
        if len(restored) > 10:
            print(f"    ... {len(restored) - 10} more")
    for path in changed:
        if path not in restored:
            print(f"  WARNING: the run changed {path}, NOT restored")
    log = next(iter(sorted(out.glob("log*.txt"))), None)
    sys.stdout.flush()  # before the lines of the subprocesses
    if log:
        print("--- lines of the self-test:", flush=True)
        subprocess.run([sys.executable, str(HERE / "gamelog.py"), str(log), "--grep", "selftest|self-test", "--limit", "60"])
        print("--- log:", flush=True)
        subprocess.run([sys.executable, str(HERE / "gamelog.py"), str(log), "--limit", "25", "--tail", "10"])
    else:
        print("no log written: did the game start at all? see " + str(stdout_path))
    return 0 if code == 0 and not stopped else 1


if __name__ == "__main__":
    sys.exit(main())
