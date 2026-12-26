"""The identifiers symbol stores file a Windows image and its PDB under, read from the image itself.

An image (an .exe or a .dll) is filed under its code id, the TimeDateStamp of its file header followed by the
SizeOfImage of its optional header ("%08X%x"). Its PDB is filed under its debug id, the GUID of the CodeView (RSDS)
record of the image's debug directory followed by the age ("%08X%04X%04X" and the eight bytes of the GUID, then the
age as "%X"). These are the paths of Microsoft's SymStore, which cdb, WinDbg, Visual Studio, Sentry and
minidump-stackwalk all read:

    <exe name>/<code id>/<exe name>
    <pdb name>/<debug id>/<pdb name>
    <pdb name>/<debug id>/<pdb name without .pdb>.sym    (Breakpad, made by dump_syms)

Only the standard library is used, so the CI and a maintainer's machine run it as they are.
"""

from __future__ import annotations

import struct
import uuid
from dataclasses import dataclass
from pathlib import Path

IMAGE_DEBUG_TYPE_CODEVIEW = 2
DEBUG_DIRECTORY_INDEX = 6
RSDS = b"RSDS"


@dataclass(frozen=True)
class ImageIds:
    """What a symbol store needs to know of an image."""

    name: str
    code_id: str
    debug_id: str | None
    pdb_name: str | None


class NotAnImage(ValueError):
    """The file isn't a PE image this module can read."""


def _sections(data: bytes, nt_offset: int, optional_size: int, count: int) -> list[tuple[int, int, int, int]]:
    """(virtual address, virtual size, raw pointer, raw size) of each section."""
    first = nt_offset + 24 + optional_size
    sections = []
    for index in range(count):
        offset = first + index * 40
        virtual_size, virtual_address, raw_size, raw_pointer = struct.unpack_from("<IIII", data, offset + 8)
        sections.append((virtual_address, virtual_size, raw_pointer, raw_size))
    return sections


def _file_offset(sections: list[tuple[int, int, int, int]], rva: int) -> int | None:
    for virtual_address, virtual_size, raw_pointer, raw_size in sections:
        if virtual_address <= rva < virtual_address + max(virtual_size, raw_size):
            return raw_pointer + (rva - virtual_address)
    return None


def read_ids(path: Path) -> ImageIds:
    """The code id of the image at path, and the debug id and name of its PDB when it has a CodeView record."""
    data = path.read_bytes()
    if len(data) < 0x40 or data[:2] != b"MZ":
        raise NotAnImage(f"{path}: no MZ header")
    nt_offset = struct.unpack_from("<I", data, 0x3C)[0]
    if data[nt_offset:nt_offset + 4] != b"PE\0\0":
        raise NotAnImage(f"{path}: no PE signature")
    section_count = struct.unpack_from("<H", data, nt_offset + 6)[0]
    timestamp = struct.unpack_from("<I", data, nt_offset + 8)[0]
    optional_size = struct.unpack_from("<H", data, nt_offset + 20)[0]
    optional = nt_offset + 24
    magic = struct.unpack_from("<H", data, optional)[0]
    if magic == 0x20B:  # PE32+
        size_of_image = struct.unpack_from("<I", data, optional + 56)[0]
        directories = optional + 112
    elif magic == 0x10B:  # PE32
        size_of_image = struct.unpack_from("<I", data, optional + 56)[0]
        directories = optional + 96
    else:
        raise NotAnImage(f"{path}: unknown optional header magic {magic:#x}")
    code_id = f"{timestamp:08X}{size_of_image:x}"

    debug_rva, debug_size = struct.unpack_from("<II", data, directories + DEBUG_DIRECTORY_INDEX * 8)
    sections = _sections(data, nt_offset, optional_size, section_count)
    debug_offset = _file_offset(sections, debug_rva) if debug_rva else None
    if debug_offset is not None:
        for index in range(debug_size // 28):
            entry = debug_offset + index * 28
            entry_type, raw_size, _, raw_pointer = struct.unpack_from("<IIII", data, entry + 12)
            if entry_type != IMAGE_DEBUG_TYPE_CODEVIEW or data[raw_pointer:raw_pointer + 4] != RSDS:
                continue
            guid = uuid.UUID(bytes_le=data[raw_pointer + 4:raw_pointer + 20])
            age = struct.unpack_from("<I", data, raw_pointer + 20)[0]
            pdb_path = data[raw_pointer + 24:raw_pointer + raw_size].split(b"\0", 1)[0].decode("utf-8", "replace")
            pdb_name = pdb_path.replace("\\", "/").rsplit("/", 1)[-1]
            return ImageIds(path.name, code_id, f"{guid.hex.upper()}{age:X}", pdb_name)
    return ImageIds(path.name, code_id, None, None)
