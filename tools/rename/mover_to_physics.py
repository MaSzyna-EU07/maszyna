#!/usr/bin/env python3
"""Renames the physics of a vehicle from TMoverParameters, "the mover", to physics::Vehicle.

Run it from the root of the repository, on any branch, before merging a branch made before the rename into one
made after it (or the other way round): it turns the old names of the branch into the new ones, so the merge
doesn't conflict over them. Running it again changes nothing.

    python tools/rename/mover_to_physics.py            # rename
    python tools/rename/mover_to_physics.py --check    # only list what it would change, exit 1 if anything

What it renames, in the code and in the comments (never inside string literals, whose text the game shows, logs or
looks up):

    physics/mover.h                 physics/vehicle.h
    TMoverParameters                physics::Vehicle (the class is in namespace physics)
    TDynamicObject::MoverParameters physics
    mvOccupied, mvControlled        occupied, controlled
    mvSecond, mvThird               secondUnit, thirdUnit
    mvPantographUnit                pantographUnit
    mover, Mover, movers            physics, Physics, vehicles (the locals and the parameters)
    m_mover, othermover, ...        m_physics, otherPhysics, ...

The "movers" of the editor, the tracks a slide moves, keep their name (EDITOR_MOVERS below).

One case is left to the hand: a member function of TDynamicObject whose local `mover` is its own `MoverParameters`
(`auto &mover { *MoverParameters };`) becomes `auto &physics { *physics };`, which the compiler stops at ("cannot be
used before it is initialized"). Drop the line and write `physics->` for `physics.` in the rest of the function.
"""

import re
import subprocess
import sys
from pathlib import Path

OLD_HEADER = "physics/mover.h"
NEW_HEADER = "physics/vehicle.h"
EXTENSIONS = (".cpp", ".h", ".hpp", ".inl", ".md", ".txt", ".cmake")
SKIP_PREFIXES = ("ref/", "build/", "tools/rename/")
# where a mover is a track moved by a slide of the editor, not the physics of a vehicle
EDITOR_MOVERS = {"application/editormode.h", "application/editormodeswitchslide.cpp"}

# in the order they apply: the longer and the special forms first
RENAMES = [
    (r"\bmover\.h\b", "vehicle.h"),
    (r"\bTMoverParameters::TMoverParameters\b", "physics::Vehicle::Vehicle"),
    (r"\bTMoverParameters::~TMoverParameters\b", "physics::Vehicle::~Vehicle"),
    (r"\bclass TMoverParameters;", "namespace physics { class Vehicle; }"),
    (r"\bT_MoverParameters\b", "physics::Vehicle"),
    (r"\bTMoverParameters\b", "physics::Vehicle"),
    (r"\bMoverParameters\b", "physics"),
    (r"\bmvOccupied\b", "occupied"),
    (r"\bmvControlled\b", "controlled"),
    (r"\bmvSecond\b", "secondUnit"),
    (r"\bmvThird\b", "thirdUnit"),
    (r"\bmvPantographUnit\b", "pantographUnit"),
    (r"\bm_mover\b", "m_physics"),
    (r"\bothermover\b", "otherPhysics"),
    (r"\bcurrentMover\b", "currentPhysics"),
    (r"\bfrom_movers\b", "from_vehicles"),
    (r"\brenderMoverEventSounds\b", "renderPhysicsEventSounds"),
    (r"\bmoverparam\b", "the physics"),
    (r"\b_mover__(\d)\b", r"_vehicle__\1"),
]
LOCAL_RENAMES = [
    (r"\bmover's\b", "physics'"),
    (r"\bmovers\b", "vehicles"),
    (r"\bmover\b", "physics"),
    (r"\bMover\b", "Physics"),
]

# a comment, or a string or a character literal (raw strings included): the comments come first, so an apostrophe in
# one doesn't start a character literal
TOKEN = re.compile(
    "|".join(
        (
            r"//[^\n]*",
            r"/\*.*?\*/",
            r'R"([^()\\\s]{0,16})\(.*?\)\1"',
            r'"(?:\\.|[^"\\\n])*"',
            r"'(?:\\.|[^'\\\n])*'",
        )
    ),
    re.S,
)


def tracked_files():
    names = subprocess.run(["git", "ls-files"], capture_output=True, text=True, check=True).stdout.split("\n")
    for name in names:
        if not name or name.startswith(SKIP_PREFIXES):
            continue
        if name.endswith(EXTENSIONS) or Path(name).name == "CMakeLists.txt":
            yield name


def rename_outside_literals(text, renames):
    """applies the renames to the code and the comments, not to the string and character literals"""
    out = []
    last = 0
    for token in TOKEN.finditer(text):
        out.append(apply(text[last:token.start()], renames))
        is_comment = token.group(0).startswith(("//", "/*"))
        out.append(apply(token.group(0), renames) if is_comment else token.group(0))
        last = token.end()
    out.append(apply(text[last:], renames))
    return "".join(out)


def apply(chunk, renames):
    for pattern, replacement in renames:
        chunk = re.sub(pattern, replacement, chunk)
    return chunk


def rename_file(name, text):
    is_code = name.endswith((".cpp", ".h", ".hpp", ".inl"))
    # the header where it is included or listed
    text = text.replace('"' + OLD_HEADER + '"', '"' + NEW_HEADER + '"')
    text = text.replace(OLD_HEADER, NEW_HEADER)
    renames = RENAMES + ([] if name in EDITOR_MOVERS else LOCAL_RENAMES)
    if is_code:
        text = rename_outside_literals(text, renames)
    else:
        text = apply(text, renames)
    if name == NEW_HEADER:
        text = wrap_in_namespace(text)
    return text


def wrap_in_namespace(text):
    """puts the class of the physics of a vehicle into namespace physics, once"""
    if "\nnamespace physics\n{\n\nclass Vehicle\n" in text.replace("\r\n", "\n"):
        return text
    nl = "\r\n" if "\r\n" in text else "\n"
    head = "class physics::Vehicle" + nl + "{"
    start = text.find(head)
    if start < 0:
        return text
    # the end of the class: the brace that closes the one after its name, the braces of the comments and the literals
    # not counted
    depth = 0
    end = None
    i = start + len(head) - 1
    while i < len(text):
        token = TOKEN.match(text, i)
        if token is not None:
            i = token.end()
            continue
        if text[i] == "{":
            depth += 1
        elif text[i] == "}":
            depth -= 1
            if depth == 0:
                end = text.index(";", i) + 1
                break
        i += 1
    if end is None:
        raise SystemExit("the end of class physics::Vehicle not found in " + NEW_HEADER)
    body = text[start + len(head):end]
    # inside the class it is just Vehicle: the constructor and the destructor
    body = re.sub(r"(\n\s*)physics::Vehicle\(", r"\1Vehicle(", body)
    body = re.sub(r"(\n\s*)~physics::Vehicle\(", r"\1~Vehicle(", body)
    wrapped = "namespace physics" + nl + "{" + nl + nl + "class Vehicle" + nl + "{" + body + nl + nl + "} // namespace physics"
    text = text[:start] + wrapped + text[end:]
    # the types before the class point at it
    forward = "namespace physics" + nl + "{" + nl + "class Vehicle;" + nl + "}" + nl
    anchor = "class cParser;" + nl
    if forward not in text and anchor in text:
        text = text.replace(anchor, anchor + forward, 1)
    return text


def rename_in(name, check):
    """Renames in the file of the name; True when that changes it (with check only found out, not written)"""
    path = Path(name)
    if not path.exists():
        return False
    raw = path.read_bytes()
    try:
        text = raw.decode("utf-8")
    except UnicodeDecodeError:
        return False
    renamed = rename_file(name, text)
    if renamed == text:
        return False
    if not check:
        path.write_bytes(renamed.encode("utf-8"))
    return True


def main():
    check = "--check" in sys.argv
    changed = []
    if Path(OLD_HEADER).exists():
        changed.append(OLD_HEADER + " -> " + NEW_HEADER)
        if not check:
            subprocess.run(["git", "mv", OLD_HEADER, NEW_HEADER], check=True)
    for name in tracked_files():
        if rename_in(name, check):
            changed.append(name)
    for name in changed:
        print(name)
    print(f"{len(changed)} file(s) {'to change' if check else 'changed'}")
    return 1 if check and changed else 0


if __name__ == "__main__":
    sys.exit(main())
