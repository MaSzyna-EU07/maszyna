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


def minidump(names: list[str], extra: bytes = b"", stack: bytes = b"") -> bytes:
    """A minidump with a module list of the given names, and with a stack a thread list of one thread (id 7) when given."""
    header_size, directory_size = 32, 12 * (2 if stack else 1)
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
    struct.pack_into("<II", header, 8, 2 if stack else 1, header_size)
    directory = struct.pack("<III", dump_paths.MODULE_LIST_STREAM, len(body), module_list)
    if not stack:
        return bytes(header) + directory + bytes(body) + bytes(blobs) + extra
    threads = module_list + len(body) + len(blobs)
    stack_rva = threads + 4 + dump_paths.THREAD_SIZE
    thread = struct.pack("<IIIIQQII", 7, 0, 0, 0, 0, 0x10000, len(stack), stack_rva) + bytes(8)
    directory += struct.pack("<III", dump_paths.THREAD_LIST_STREAM, 4 + len(thread), threads)
    return bytes(header) + directory + bytes(body) + bytes(blobs) + struct.pack("<I", 1) + thread + stack + extra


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

    def test_each_hit_says_where_it_lies(self) -> None:
        dump = minidump(["C:\\Users\\Jan\\eu07.exe"], "C:\\Users\\Jan".encode("utf-8"),
                        stack=b"\0" * 8 + "C:\\Users\\Jan\\crashdumps".encode("utf-16-le"))
        places = dump_paths.places(dump, "c:\\users\\jan")
        self.assertEqual([place.split(" ", 1)[1] for place in places],
                         ["(name of module C:\\Users\\Jan\\eu07.exe)", "(stack of thread 7)", "(outside every stream)"])
        self.assertTrue(all(place.startswith("0x") for place in places))
        self.assertEqual(dump_paths.places(minidump(["eu07.exe"]), "c:\\users\\"), [])

    def test_a_hit_in_a_context_is_named_after_it(self) -> None:
        text = "D:\\a\\_temp".encode("utf-16-le")
        # a thread list of one thread (id 7) and an exception stream, each with a context behind them
        directory, threads = 32, 32 + 2 * 12
        exception = threads + 4 + dump_paths.THREAD_SIZE
        contexts = exception + 168
        dump = bytearray(contexts) + text + text
        dump[:4] = b"MDMP"
        struct.pack_into("<II", dump, 8, 2, directory)
        struct.pack_into("<IIIIII", dump, directory, dump_paths.THREAD_LIST_STREAM, 4 + dump_paths.THREAD_SIZE, threads,
                         dump_paths.EXCEPTION_STREAM, 168, exception)
        struct.pack_into("<II", dump, threads, 1, 7)
        struct.pack_into("<II", dump, threads + 4 + 40, len(text), contexts)
        struct.pack_into("<II", dump, exception + 160, len(text), contexts + len(text))
        self.assertEqual([place.split(" ", 1)[1] for place in dump_paths.places(bytes(dump), "d:\\a\\_temp")],
                         ["(context of thread 7)", "(context of the exception)"])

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
