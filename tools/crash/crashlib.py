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
import lzma
import os
import re
import shutil
import subprocess
import tempfile
import urllib.parse
import zipfile
import zlib
from dataclasses import dataclass, field
from pathlib import Path

try:
    from compression.zstd import ZstdError
except ImportError:
    # before Python 3.14 zipfile doesn't read zstd at all, and says so with a RuntimeError
    class ZstdError(Exception):
        pass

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


# the report server and its maintainers' token come from the environment only: a token on the command line is in the list of
# the processes for anyone to read
SERVER_VARIABLE = "EU07_CRASH_SERVER"
TOKEN_VARIABLE = "EU07_CRASH_TOKEN"
LOCAL_HOSTS = {"localhost", "127.0.0.1", "::1"}
UUID = re.compile(r"^[0-9a-f]{8}-[0-9a-f]{4}-4[0-9a-f]{3}-[89ab][0-9a-f]{3}-[0-9a-f]{12}\Z")
SHORT_ID = re.compile(r"^MSZ-[0-9A-HJKMNP-TV-Z]{5}-[0-9A-HJKMNP-TV-Z]{5}\Z")
# where the CI and `cargo install --root ~/crash-tools` put the tools, beside the PATH
TOOL_FOLDERS = (Path.home() / "crash-tools" / "bin", Path.home() / ".cargo" / "bin")


def checked_url(url: str) -> str:
    """url, when it is one the tools may talk to: https, or http to this computer (a server under test); no user, no
    query, no fragment. ValueError otherwise."""
    parts = urllib.parse.urlsplit(url.strip())
    local = parts.hostname in LOCAL_HOSTS
    if parts.scheme != "https" and not (parts.scheme == "http" and local):
        raise ValueError(f"{url}: https only (http only to this computer)")
    if not parts.hostname or parts.username or parts.password or parts.query or parts.fragment:
        raise ValueError(f"{url}: a plain address of a server, without a user, a query or a fragment")
    return urllib.parse.urlunsplit((parts.scheme, parts.netloc, parts.path.rstrip("/"), "", ""))


def checked_report_id(report_id: str) -> str:
    """report_id, when it is a crash id (UUID) or a short id (MSZ-...); ValueError otherwise."""
    if not (UUID.match(report_id) or SHORT_ID.match(report_id)):
        raise ValueError(f"{report_id!r}: neither a crash id nor a short id")
    return report_id


def server_from_environment() -> tuple[str, str] | None:
    """The report server and the token from EU07_CRASH_SERVER and EU07_CRASH_TOKEN, None without a server."""
    server = os.environ.get(SERVER_VARIABLE, "").strip()
    if not server:
        return None
    return checked_url(server), os.environ.get(TOKEN_VARIABLE, "").strip()


def scratch_folder() -> Path:
    """A new folder in .crash-work of the working folder, for an unpacked or downloaded report: the dumps the tools walk
    stay inside the working folder."""
    work = inside(".crash-work")
    work.mkdir(exist_ok=True)
    return Path(tempfile.mkdtemp(prefix="eu07-crash-", dir=work))


def find_tool(name: str) -> str | None:
    """A tool by its name, on the PATH or where the CI installs it; never a path given on the command line."""
    found = shutil.which(name)
    if found:
        return found
    for folder in TOOL_FOLDERS:
        candidate = shutil.which(name, path=str(folder))
        if candidate:
            return candidate
    return None


DUMP_NAMES = {"full": "crash.dmp", "upload": "crash.upload.dmp"}


def open_report(source: Path, dump: str | None = None) -> Report:
    """The report of a folder, a crash.json, or a .zip of a report (unpacked into a temporary folder). dump picks the
    dump to walk ("full" crash.dmp, "upload" crash.upload.dmp, the one people send); by default the first there is.
    ValueError when it can't be read as a report."""
    source = inside(source)
    if source.is_file() and source.suffix.lower() == ".zip":
        source = _unpacked(source)
    if source.is_file():
        source = source.parent
    json_path = source / "crash.json"
    if not json_path.is_file():
        json_path = source / "report.json"
    data = json.loads(json_path.read_text(encoding="utf-8")) if json_path.is_file() else {}
    if not isinstance(data, dict):
        raise ValueError(f"{json_path}: not a report")
    if dump is not None:
        chosen = source / DUMP_NAMES[dump]
        return Report(source, data, chosen if chosen.is_file() else None)
    dumps = sorted(source.glob("*.dmp"))
    return Report(source, data, dumps[0] if dumps else None)


def _unpacked(archive_path: Path) -> Path:
    """The folder of the report a .zip holds, unpacked into a temporary folder. ValueError when the .zip can't be read."""
    folder = scratch_folder()
    try:
        with zipfile.ZipFile(archive_path) as archive:
            for member in archive.namelist():
                target = (folder / member).resolve()
                if folder.resolve() not in target.parents and target != folder.resolve():
                    raise ValueError(f"{archive_path}: {member} points out of the report")
            archive.extractall(folder)
    except (zipfile.BadZipFile, zlib.error, lzma.LZMAError, ZstdError, OSError, EOFError, RuntimeError) as error:
        # cut short, damaged (each compression has an error of its own, that of bzip2 is an OSError), or packed in a way
        # (a password, a compression) this doesn't read
        raise ValueError(f"{archive_path}: can't be unpacked: {error}") from error
    candidates = list(folder.rglob("crash.json")) or list(folder.rglob("report.json"))
    if not candidates:
        raise FileNotFoundError(f"{archive_path}: no crash.json in it")
    return candidates[0].parent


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


def stackwalk(dump: Path, symbol_paths: list[str], symbol_urls: list[str]) -> Walk:
    """Walks the stacks of the dump with minidump-stackwalk (rust-minidump) and the symbols given. The dump and the local
    symbol stores are kept inside the working folder, the symbol servers to https (see checked_url)."""
    tool = find_tool("minidump-stackwalk")
    if tool is None:
        raise FileNotFoundError("minidump-stackwalk not found: cargo install --locked minidump-stackwalk")
    command = [tool, "--json", "--pretty"]
    for path in symbol_paths:
        command += ["--symbols-path", str(inside(path))]
    for url in symbol_urls:
        command += ["--symbols-url", checked_url(url)]
    command += ["--", str(inside(dump))]
    result = subprocess.run(command, capture_output=True, text=True, check=False)
    if result.returncode != 0 and not result.stdout.strip():
        raise RuntimeError(f"minidump-stackwalk failed: {result.stderr.strip()[-2000:]}")
    return parse_walk(json.loads(result.stdout))


_TEMPLATE = re.compile(r"<[^<>]*>")
_HEX_DIGITS = set("0123456789abcdefABCDEF")


def _without_offset(name: str) -> str:
    """name without a trailing "+0x1a2b" (spaces around the + allowed)."""
    head, plus, tail = name.rpartition("+")
    tail = tail.strip()
    if plus and tail.startswith("0x") and len(tail) > 2 and set(tail[2:]) <= _HEX_DIGITS:
        return head.rstrip()
    return name


def _without_parameters(name: str) -> str:
    """name without its parameter list (and a const after it): from the first "(" when the name ends with ")"."""
    end = name.rstrip()
    if end.endswith("const"):
        end = end[: -len("const")].rstrip()
    if end.endswith(")") and "(" in end:
        return name[: end.index("(")]
    return name


def normalize_function(name: str) -> str:
    """A function's name without what changes between builds or calls: its parameters, template arguments and offsets."""
    name = _without_parameters(_without_offset(name.strip()))
    # the innermost argument lists first, each left as a mark without brackets until the outer ones are gone too
    previous = None
    while previous != name:
        previous = name
        name = _TEMPLATE.sub("\x00", name)
    name = name.replace("\x00", "<T>").replace("`anonymous namespace'", "(anonymous namespace)")
    return name


def _frames_of_ours(frames: list[Frame], depth: int) -> tuple[list[str], list[str]]:
    """The topmost frames of ours (normalized, at most depth), and the modules above the first of them."""
    ours: list[str] = []
    external: list[str] = []
    for frame in frames:
        if frame.ours:
            ours.append(normalize_function(frame.function) if frame.function else f"{frame.module}+{frame.offset}")
            if len(ours) >= depth:
                break
        elif not ours and frame.module and frame.module not in external:
            # the modules above the first frame of ours: where the crash happened, not what caused it
            external.append(frame.module)
    return ours, external


def _signature_text(ours: list[str], crash_module: str, in_ours: bool) -> str:
    if ours:
        text = " | ".join(ours)
        return text if in_ours or not crash_module else f"{crash_module.lower()} > {text}"
    if crash_module:
        return f"{crash_module.lower()} (no frame of ours)"
    return "(no stack)"


def signature_of(frames: list[Frame], depth: int = SIGNATURE_FRAMES) -> Signature:
    """The signature of a crash from the frames of its thread, the top one first."""
    crash_module = frames[0].module if frames else ""
    ours, external = _frames_of_ours(frames, depth)
    in_ours = bool(frames) and frames[0].ours
    return Signature(text=_signature_text(ours, crash_module, in_ours), crash_module=crash_module, our_frames=ours,
                     external_modules=external, in_our_code=in_ours)


def signature_without_dump(report: Report) -> Signature:
    """A report with no dump (one the starter made from the exit code) is grouped by how and where the run ended."""
    phase = report.get("session", "phase", default="unknown")
    code = report.get("exception", "code", default=None) or report.get("exit_code", default="unknown")
    text = f"no dump: {code} in {phase}"
    return Signature(text=text, crash_module="", our_frames=[], external_modules=[], in_our_code=False)
