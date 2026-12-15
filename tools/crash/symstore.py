#!/usr/bin/env python3
"""Lays the images and PDBs of a build out as a symbol store, with the Breakpad symbols and a manifest of the build.

    symstore.py --images build/bin/RelWithDebInfo --pdbs build/pdb/RelWithDebInfo --out store \\
        --sha <commit> --branch staging --run <run id> --channel staging --variant avx2

For each image of the build whose PDB is there (the libraries brought in without one are left out):

    store/symbols/<exe>/<code id>/<exe>
    store/symbols/<pdb>/<debug id>/<pdb>
    store/symbols/<pdb>/<debug id>/<pdb stem>.sym     (with --dump-syms, the Breakpad text minidump-stackwalk reads)
    store/builds/<sha>[-<variant>].json               (the manifest: what was built from which commit, and its ids)

The store is a tree of files that any static HTTP server, a bucket of R2 or S3 or a folder serves as it is: cdb takes
it as srv*<cache>*<url>/symbols, minidump-stackwalk as --symbols-url <url>/symbols.
"""

from __future__ import annotations

import argparse
import json
import shutil
import subprocess
import sys
import tempfile
from datetime import datetime, timezone
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from crashlib import find_tool  # noqa: E402
from pe_ids import ImageIds, NotAnImage, read_ids  # noqa: E402

MANIFEST_SCHEMA = "eu07.build/1"


def image_files(folder: Path) -> list[Path]:
    return sorted(path for path in folder.iterdir() if path.suffix.lower() in (".exe", ".dll") and path.is_file())


def find_pdb(pdb_dirs: list[Path], name: str) -> Path | None:
    """The PDB of that name in the folders or under them (an artifact keeps the folders it was made from); the file
    systems the PDBs were written on don't tell case apart, so neither does this."""
    for folder in pdb_dirs:
        for candidate in sorted(folder.rglob("*.pdb")):
            if candidate.name.lower() == name.lower() and candidate.is_file():
                return candidate
    return None


def place(source: Path, target: Path) -> None:
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(source, target)


def breakpad_symbols(dump_syms: str, image: Path, pdb: Path, target: Path) -> str | None:
    """Writes the .sym of the image and its PDB; the error, if any.

    dump_syms is given the image, not the PDB alone: the unwind information of x64 (.pdata, the STACK CFI lines the stack
    is walked by where a frame has no frame pointer) is in the image. It looks for the PDB beside the image, so both are
    put in a folder of their own first.
    """
    target.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="eu07-dump-syms-") as folder:
        shutil.copy2(image, Path(folder) / image.name)
        shutil.copy2(pdb, Path(folder) / pdb.name)
        result = subprocess.run([dump_syms, str(Path(folder) / image.name), "--output", str(target)], capture_output=True, text=True, check=False)
    if result.returncode != 0:
        return (result.stderr or result.stdout).strip()[-2000:]
    return None


def add_build(args: argparse.Namespace) -> dict:
    # dump_syms found by its name (the PATH, ~/crash-tools/bin), never a path from the command line
    dump_syms = find_tool("dump_syms")
    store = args.out / "symbols"
    modules = []
    for image in image_files(args.images):
        try:
            ids: ImageIds = read_ids(image)
        except NotAnImage as error:
            print(f"skipped {image.name}: {error}", file=sys.stderr)
            continue
        if ids.debug_id is None or ids.pdb_name is None:
            continue
        pdb = find_pdb(args.pdbs, ids.pdb_name)
        if pdb is None:
            # a library brought in as it is, not built here
            continue
        place(image, store / ids.name / ids.code_id / ids.name)
        place(pdb, store / ids.pdb_name / ids.debug_id / ids.pdb_name)
        module = {"image": ids.name, "code_id": ids.code_id, "pdb": ids.pdb_name, "debug_id": ids.debug_id}
        if dump_syms:
            stem = Path(ids.pdb_name).stem
            error = breakpad_symbols(dump_syms, image, pdb, store / ids.pdb_name / ids.debug_id / f"{stem}.sym")
            module["breakpad"] = error is None
            if error:
                print(f"dump_syms failed for {ids.pdb_name}: {error}", file=sys.stderr)
        modules.append(module)
        print(f"{ids.name} {ids.code_id} -> {ids.pdb_name} {ids.debug_id}")

    manifest = {
        "schema": MANIFEST_SCHEMA,
        "git_sha": args.sha,
        "branch": args.branch,
        "ci_run": args.run,
        "channel": args.channel,
        "variant": args.variant,
        "stored_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "modules": modules,
    }
    name = args.sha if not args.variant else f"{args.sha}-{args.variant}"
    target = args.out / "builds" / f"{name}.json"
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    return manifest


def parse_arguments(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--images", type=Path, required=True, help="the folder of the built .exe and .dll")
    parser.add_argument("--pdbs", type=Path, action="append", required=True, help="a folder of the PDBs, may be given more than once")
    parser.add_argument("--out", type=Path, required=True, help="the store, created or added to")
    parser.add_argument("--sha", required=True, help="the commit the build was made from")
    parser.add_argument("--branch", default="")
    parser.add_argument("--run", default="")
    parser.add_argument("--channel", default="local")
    parser.add_argument("--variant", default="")
    parser.add_argument("--require", action="append", default=[], help="an image that has to be in the store, or it fails")
    return parser.parse_args(argv)


def main(argv: list[str]) -> int:
    args = parse_arguments(argv)
    manifest = add_build(args)
    stored = {module["image"].lower() for module in manifest["modules"]}
    missing = [name for name in args.require if not any(image.startswith(name.lower()) for image in stored)]
    if missing:
        print(f"not in the store: {', '.join(missing)}", file=sys.stderr)
        return 1
    if find_tool("dump_syms") is None:
        print("dump_syms not found: no Breakpad symbols, cdb and Visual Studio still read the PDBs", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
