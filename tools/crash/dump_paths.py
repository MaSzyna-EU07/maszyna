#!/usr/bin/env python3
"""The names of the modules a minidump lists, and a check that no forbidden text (a user's folder, the folder the
simulator ran from) is among them or anywhere in the dump as text.

    dump_paths.py crashdumps/crash_.../crash.upload.dmp
    dump_paths.py crash.upload.dmp --forbid 'C:\\Users\\' --forbid 'D:\\a\\'

The CI runs it on the dump people send (crash.upload.dmp), written with the module paths filtered: what it lists
should be names, not paths. The standard library only.
"""

from __future__ import annotations

import argparse
import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from crashlib import inside  # noqa: E402

SIGNATURE = b"MDMP"
MODULE_LIST_STREAM = 4
MODULE_SIZE = 108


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
        print(f"the dump holds {text!r}", file=sys.stderr)
    return 1 if found else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
