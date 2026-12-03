"""What the crash tools share: reading a report, walking its dump with minidump-stackwalk, and the signature a crash is
grouped by.

A report is the folder the simulator writes (crashdumps/crash_<date>_<time>_<short id>/, see utilities/crashdump.cpp)
with crash.json (eu07.crash/1) and crash.dmp, or a .zip of one, as the starter sends it.

The signature of a crash is made of the topmost frames of the crashed thread that are in our own modules: where it
crashed in a library or a driver (nvoglv64.dll), the frames above ours are kept apart, as the module the crash happened
in, so that the same fault of ours called from different places of a driver groups together, and the module a
crash happened in isn't taken for its cause.
"""

from __future__ import annotations

import json
import os
import re
import shutil
import subprocess
import tempfile
import zipfile
from dataclasses import dataclass, field
from pathlib import Path

# the frames of our modules the signature is made of
SIGNATURE_FRAMES = 3
# our modules: the simulator (eu07.exe, eu07-x64_<date>_<hash>.exe...), the starter and the libraries built with it
OUR_MODULES = re.compile(r"^(eu07|maszyna|libmaszyna)[^/\\]*\.(exe|dll)$", re.IGNORECASE)
MICROSOFT_SYMBOLS = "https://msdl.microsoft.com/download/symbols"


@dataclass
class Frame:
    index: int
    module: str
    function: str
    file: str
    line: int | None
    offset: str
    trust: str

    @property
    def ours(self) -> bool:
        return bool(OUR_MODULES.match(self.module))

    def describe(self) -> str:
        where = self.function or f"{self.module}+{self.offset}"
        if self.file:
            where += f"  [{Path(self.file.replace(chr(92), '/')).name}:{self.line}]"
        return f"#{self.index:<3} {self.module:<28} {where}"


@dataclass
class Walk:
    """What minidump-stackwalk made of a dump."""

    crash_type: str = ""
    crash_address: str = ""
    crashing_thread: int | None = None
    frames: list[Frame] = field(default_factory=list)
    modules: list[dict] = field(default_factory=list)
    missing_symbols: list[str] = field(default_factory=list)


@dataclass
class Signature:
    text: str
    crash_module: str
    our_frames: list[str]
    external_modules: list[str]
    in_our_code: bool


@dataclass
class Report:
    folder: Path
    data: dict
    dump: Path | None

    @property
    def short_id(self) -> str:
        return self.data.get("short_id", "")

    def get(self, *path: str, default=None):
        value = self.data
        for key in path:
            if not isinstance(value, dict) or key not in value:
                return default
            value = value[key]
        return value


def inside(path: str | os.PathLike, root: str | os.PathLike | None = None) -> Path:
    """path made absolute and kept inside root (the working folder by default): a path from the command line or from a
    report can't reach a file outside the folder the tool works in."""
    base = os.path.realpath(root if root is not None else os.getcwd())
    resolved = os.path.realpath(os.path.join(base, path))
    if resolved != base and not resolved.startswith(base + os.sep):
        raise ValueError(f"{path}: outside {base}")
    return Path(resolved)


DUMP_NAMES = {"full": "crash.dmp", "upload": "crash.upload.dmp"}


def open_report(source: Path, dump: str | None = None) -> Report:
    """The report of a folder, a crash.json, or a .zip of a report (unpacked into a temporary folder). dump picks the
    dump to walk ("full" crash.dmp, "upload" crash.upload.dmp, the one people send); by default the first there is."""
    if source.is_file() and source.suffix.lower() == ".zip":
        folder = Path(tempfile.mkdtemp(prefix="eu07-crash-"))
        with zipfile.ZipFile(source) as archive:
            for member in archive.namelist():
                target = (folder / member).resolve()
                if folder.resolve() not in target.parents and target != folder.resolve():
                    raise ValueError(f"{source}: {member} points out of the report")
            archive.extractall(folder)
        candidates = list(folder.rglob("crash.json")) or list(folder.rglob("report.json"))
        if not candidates:
            raise FileNotFoundError(f"{source}: no crash.json in it")
        source = candidates[0].parent
    if source.is_file():
        source = source.parent
    json_path = source / "crash.json"
    if not json_path.is_file():
        json_path = source / "report.json"
    data = json.loads(json_path.read_text(encoding="utf-8")) if json_path.is_file() else {}
    if dump is not None:
        chosen = source / DUMP_NAMES[dump]
        return Report(source, data, chosen if chosen.is_file() else None)
    dumps = sorted(source.glob("*.dmp"))
    return Report(source, data, dumps[0] if dumps else None)


def _frame(entry: dict, index: int) -> Frame:
    line = entry.get("line")
    return Frame(
        index=entry.get("frame", index),
        module=entry.get("module") or "",
        function=entry.get("function") or "",
        file=entry.get("file") or "",
        line=int(line) if isinstance(line, (int, str)) and str(line).isdigit() else None,
        offset=entry.get("module_offset") or entry.get("offset") or "",
        trust=entry.get("trust") or "",
    )


def parse_walk(output: dict) -> Walk:
    """The parts of minidump-stackwalk's --json output the tools use."""
    walk = Walk()
    crash = output.get("crash_info") or {}
    walk.crash_type = crash.get("type") or ""
    walk.crash_address = crash.get("address") or ""
    walk.crashing_thread = crash.get("crashing_thread")
    thread = output.get("crashing_thread")
    if thread is None and walk.crashing_thread is not None:
        threads = output.get("threads") or []
        if 0 <= walk.crashing_thread < len(threads):
            thread = threads[walk.crashing_thread]
    for index, entry in enumerate((thread or {}).get("frames") or []):
        walk.frames.append(_frame(entry, index))
    walk.modules = output.get("modules") or []
    walk.missing_symbols = [module.get("filename", "") for module in walk.modules if module.get("missing_symbols")]
    return walk


def stackwalk(dump: Path, symbol_paths: list[str], symbol_urls: list[str], tool: str | None = None) -> Walk:
    """Walks the stacks of the dump with minidump-stackwalk (rust-minidump) and the symbols given."""
    tool = tool or shutil.which("minidump-stackwalk")
    if tool is None:
        raise FileNotFoundError("minidump-stackwalk not found: cargo install --locked minidump-stackwalk")
    command = [tool, "--json", "--pretty"]
    for path in symbol_paths:
        command += ["--symbols-path", path]
    for url in symbol_urls:
        command += ["--symbols-url", url]
    command.append(str(dump))
    result = subprocess.run(command, capture_output=True, text=True, check=False)
    if result.returncode != 0 and not result.stdout.strip():
        raise RuntimeError(f"minidump-stackwalk failed: {result.stderr.strip()[-2000:]}")
    return parse_walk(json.loads(result.stdout))


_TEMPLATE = re.compile(r"<[^<>]*>")
_PARAMETERS = re.compile(r"\(.*\)\s*(const)?\s*$")


def normalize_function(name: str) -> str:
    """A function's name without what changes between builds or calls: its parameters, template arguments and offsets."""
    name = re.sub(r"\s*\+\s*0x[0-9a-fA-F]+$", "", name.strip())
    name = _PARAMETERS.sub("", name)
    # the innermost argument lists first, each left as a mark without brackets until the outer ones are gone too
    previous = None
    while previous != name:
        previous = name
        name = _TEMPLATE.sub("\x00", name)
    name = name.replace("\x00", "<T>").replace("`anonymous namespace'", "(anonymous namespace)")
    return name


def signature_of(frames: list[Frame], depth: int = SIGNATURE_FRAMES) -> Signature:
    """The signature of a crash from the frames of its thread, the top one first."""
    crash_module = frames[0].module if frames else ""
    ours: list[str] = []
    external: list[str] = []
    for frame in frames:
        if frame.ours:
            if frame.function:
                ours.append(normalize_function(frame.function))
            else:
                ours.append(f"{frame.module}+{frame.offset}")
            if len(ours) >= depth:
                break
        elif not ours and frame.module and frame.module not in external:
            # the modules above the first frame of ours: where the crash happened, not what caused it
            external.append(frame.module)
    in_ours = bool(frames) and frames[0].ours
    if ours:
        text = " | ".join(ours)
        if not in_ours and crash_module:
            text = f"{crash_module.lower()} > {text}"
    elif crash_module:
        text = f"{crash_module.lower()} (no frame of ours)"
    else:
        text = "(no stack)"
    return Signature(text=text, crash_module=crash_module, our_frames=ours, external_modules=external, in_our_code=in_ours)


def signature_without_dump(report: Report) -> Signature:
    """A report with no dump (one the starter made from the exit code) is grouped by how and where the run ended."""
    phase = report.get("session", "phase", default="unknown")
    code = report.get("exception", "code", default=None) or report.get("exit_code", default="unknown")
    text = f"no dump: {code} in {phase}"
    return Signature(text=text, crash_module="", our_frames=[], external_modules=[], in_our_code=False)
