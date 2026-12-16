#!/usr/bin/env python3
"""The names of the modules a minidump lists, and a check that no forbidden text (a user's folder, the folder the
simulator ran from) is among them or anywhere in the dump as text.

    dump_paths.py crashdumps/crash_.../crash.upload.dmp
    dump_paths.py crash.upload.dmp --forbid 'C:\\Users\\Jan' --forbid 'D:\\Games\\MaSzyna'

The CI runs it right after the crash self-test on the dump people send (crash.upload.dmp), with the folders of that run
(the build's, the working one, the user's profile): what it lists should be names, not paths, and each hit says where
it lies (the stack or the context of which thread, the name or debug record of which module, which stream). The standard library
only.
"""

from __future__ import annotations

import argparse
import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from crashlib import inside  # noqa: E402

SIGNATURE = b"MDMP"
THREAD_LIST_STREAM = 3
MODULE_LIST_STREAM = 4
EXCEPTION_STREAM = 6
MODULE_SIZE = 108
THREAD_SIZE = 48
STREAM_NAMES = {3: "thread list", 4: "module list", 5: "memory list", 6: "exception", 7: "system info", 15: "misc info",
                16: "memory info list", 17: "thread info list"}


def module_names(dump: bytes) -> list[str]:
    """The module names of a minidump's module list, as written (a full path unless filtered)."""
    if dump[:4] != SIGNATURE or len(dump) < 32:
        raise ValueError("not a minidump")
    streams, directory = struct.unpack_from("<II", dump, 8)
    for index in range(streams):
        kind, _size, rva = struct.unpack_from("<III", dump, directory + index * 12)
        if kind != MODULE_LIST_STREAM:
            continue
        (count,) = struct.unpack_from("<I", dump, rva)
        names = []
        for module in range(count):
            (name_rva,) = struct.unpack_from("<I", dump, rva + 4 + module * MODULE_SIZE + 20)
            (length,) = struct.unpack_from("<I", dump, name_rva)
            names.append(dump[name_rva + 4:name_rva + 4 + length].decode("utf-16-le", errors="replace"))
        return names
    return []


def forbidden_in(dump: bytes, names: list[str], forbidden: list[str]) -> list[str]:
    """What of forbidden is in the module names or anywhere in the dump, in UTF-16 or in 8-bit text, case ignored."""
    found = []
    lowered = dump.lower()
    for text in forbidden:
        needle = text.lower()
        if any(needle in name.lower() for name in names) or needle.encode("utf-16-le") in lowered or needle.encode("utf-8") in lowered:
            found.append(text)
    return found


def _streams(dump: bytes) -> list[tuple[int, int, int]]:
    """(type, size, rva) of each stream of the directory."""
    count, directory = struct.unpack_from("<II", dump, 8)
    return [struct.unpack_from("<III", dump, directory + index * 12) for index in range(count)]


def _stacks(dump: bytes) -> list[tuple[int, int, int]]:
    """(thread id, rva, size) of each thread's stack memory."""
    stacks = []
    for kind, _size, rva in _streams(dump):
        if kind == THREAD_LIST_STREAM:
            (count,) = struct.unpack_from("<I", dump, rva)
            for index in range(count):
                thread = rva + 4 + index * THREAD_SIZE
                (thread_id,) = struct.unpack_from("<I", dump, thread)
                size, stack_rva = struct.unpack_from("<II", dump, thread + 32)
                stacks.append((thread_id, stack_rva, size))
    return stacks


def _contexts(dump: bytes) -> list[tuple[str, int, int]]:
    """(what, rva, size) of the context of the exception and of each thread's, which lie outside the streams pointing at them."""
    contexts = []
    for kind, _size, rva in _streams(dump):
        if kind == EXCEPTION_STREAM:
            size, context_rva = struct.unpack_from("<II", dump, rva + 160)
            contexts.append(("context of the exception", context_rva, size))
        elif kind == THREAD_LIST_STREAM:
            (count,) = struct.unpack_from("<I", dump, rva)
            for index in range(count):
                thread = rva + 4 + index * THREAD_SIZE
                (thread_id,) = struct.unpack_from("<I", dump, thread)
                size, context_rva = struct.unpack_from("<II", dump, thread + 40)
                contexts.append((f"context of thread {thread_id}", context_rva, size))
    return contexts


def _module_records(dump: bytes) -> list[tuple[str, int, int]]:
    """(what, rva, size) of each module's name and debug record (the PDB path the linker wrote), which lie outside the
    module list stream."""
    records = []
    for kind, _size, rva in _streams(dump):
        if kind == MODULE_LIST_STREAM:
            (count,) = struct.unpack_from("<I", dump, rva)
            for index in range(count):
                module = rva + 4 + index * MODULE_SIZE
                (name_rva,) = struct.unpack_from("<I", dump, module + 20)
                (length,) = struct.unpack_from("<I", dump, name_rva)
                name = dump[name_rva + 4:name_rva + 4 + length].decode("utf-16-le", errors="replace")
                records.append((f"name of module {name}", name_rva, 4 + length))
                cv_size, cv_rva = struct.unpack_from("<II", dump, module + 76)
                records.append((f"debug record of module {name}", cv_rva, cv_size))
    return records


def places(dump: bytes, text: str) -> list[str]:
    """Where text is in the dump, in UTF-16 or 8-bit, case ignored: its offset and what is there: a thread's stack or context,
    a record of a module or a stream."""
    lowered = dump.lower()
    offsets = set()
    for needle in (text.lower().encode("utf-16-le"), text.lower().encode("utf-8")):
        start = lowered.find(needle)
        while start >= 0:
            offsets.add(start)
            start = lowered.find(needle, start + 1)
    found = []
    for offset in sorted(offsets):
        where = next((f"stack of thread {thread}" for thread, rva, size in _stacks(dump) if rva <= offset < rva + size), None)
        if where is None:
            where = next((what for what, rva, size in _contexts(dump) + _module_records(dump) if rva <= offset < rva + size), None)
        if where is None:
            where = next((STREAM_NAMES.get(kind, f"stream {kind}") for kind, size, rva in _streams(dump) if rva <= offset < rva + size),
                         "outside every stream")
        found.append(f"{offset:#x} ({where})")
    return found


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("dump", help="a minidump, inside the working folder")
    parser.add_argument("--forbid", action="append", default=[], help="text that must not be in the dump")
    args = parser.parse_args(argv)
    dump = inside(args.dump).read_bytes()
    names = module_names(dump)
    for name in names:
        print(name)
    found = forbidden_in(dump, names, args.forbid)
    for text in found:
        print(f"the dump holds {text!r} at {', '.join(places(dump, text))}", file=sys.stderr)
    return 1 if found else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
