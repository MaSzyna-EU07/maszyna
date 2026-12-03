"""dump_paths.py on minidumps made here: the module names read, the forbidden text found in UTF-16 and 8-bit."""

from __future__ import annotations

import os
import struct
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import dump_paths  # noqa: E402
from crashlib import inside  # noqa: E402


def minidump(names: list[str], extra: bytes = b"") -> bytes:
    """A minidump with a module list of the given names and nothing else of use."""
    header_size, directory_size = 32, 12
    module_list = header_size + directory_size
    strings = module_list + 4 + len(names) * dump_paths.MODULE_SIZE
    body = bytearray(struct.pack("<I", len(names)))
    blobs = bytearray()
    for index, name in enumerate(names):
        encoded = name.encode("utf-16-le")
        module = bytearray(dump_paths.MODULE_SIZE)
        struct.pack_into("<QIII", module, 0, 0x140000000 + index * 0x1000000, 0x1000, 0, 0)
        struct.pack_into("<I", module, 20, strings + len(blobs))
        body += module
        blobs += struct.pack("<I", len(encoded)) + encoded
    header = bytearray(header_size)
    header[:4] = b"MDMP"
    struct.pack_into("<II", header, 8, 1, header_size)
    directory = struct.pack("<III", dump_paths.MODULE_LIST_STREAM, len(body), module_list)
    return bytes(header) + directory + bytes(body) + bytes(blobs) + extra


class DumpPathsTest(unittest.TestCase):
    def test_the_module_names_are_read(self) -> None:
        dump = minidump(["eu07.exe", "ntdll.dll"])
        self.assertEqual(dump_paths.module_names(dump), ["eu07.exe", "ntdll.dll"])

    def test_a_path_is_found_in_the_names_and_in_the_rest(self) -> None:
        dump = minidump(["C:\\Users\\Jan\\Games\\MaSzyna\\eu07.exe"])
        self.assertEqual(dump_paths.forbidden_in(dump, dump_paths.module_names(dump), ["c:\\users\\"]), ["c:\\users\\"])
        stray = minidump(["eu07.exe"], "D:\\a\\maszyna".encode("utf-16-le") + b" D:\\a\\other")
        self.assertEqual(dump_paths.forbidden_in(stray, ["eu07.exe"], ["D:\\a\\"]), ["D:\\a\\"])
        self.assertEqual(dump_paths.forbidden_in(minidump(["eu07.exe"]), ["eu07.exe"], ["D:\\a\\"]), [])

    def test_not_a_minidump_is_refused(self) -> None:
        with self.assertRaises(ValueError):
            dump_paths.module_names(b"ELF\x00" + bytes(40))

    def test_a_path_outside_the_working_folder_is_refused(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            self.assertEqual(inside("crash.dmp", folder), Path(os.path.realpath(folder)) / "crash.dmp")
            with self.assertRaises(ValueError):
                inside("../elsewhere/crash.dmp", folder)
            with self.assertRaises(ValueError):
                inside("/etc/passwd", folder)


if __name__ == "__main__":
    unittest.main()
