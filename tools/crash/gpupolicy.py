#!/usr/bin/env python3
"""The GPU policy (eu07.gpupolicy/1): checking it, signing it, and trying it on a card before it is published.

    gpupolicy.py check gpupolicy.json
    gpupolicy.py match gpupolicy.json --vendor-id 0x10de --device-id 0x13c2 --driver 576.02 --renderer vulkan --os windows
    gpupolicy.py sign gpupolicy.json --key policy-key.pem        writes gpupolicy.json.sig
    gpupolicy.py verify gpupolicy.json --public policy-key.pub.pem
    gpupolicy.py keygen policy-key.pem                           a new key pair (the private key stays with its holder)

The simulator reads the policy (utilities/gpupolicy.cpp) from the installation and from the starter's folder; StarterNG
fetches the published one, checks its signature against the public keys built into it, refuses a version older than the
one it has, and keeps it in starter/gpupolicy.json. The signature is ECDSA P-256 over SHA-256 of the file's bytes, DER,
in base64 in <file>.sig, made with openssl so that no Python package is needed.

A rule:

    {"id": "maxwell-vulkan-old-driver",
     "match": {"vendor": "nvidia", "arch": ["maxwell"], "device_ids": ["0x1380-0x13ff"], "driver_below": "580.00",
               "driver_at_least": "...", "renderer": "vulkan", "os": "windows"},
     "action": "use_opengl" | "unsupported" | "warn",
     "note": "what the player and the reader of a report should know", "link": "https://..."}

Every field of the match may be left out and then matches anything. The version must grow with every published policy.
"""

from __future__ import annotations

import argparse
import base64
import json
import re
import subprocess
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from crashlib import inside  # noqa: E402

SCHEMA = "eu07.gpupolicy/1"
ACTIONS = {"warn": 1, "unsupported": 2, "use_opengl": 3}
RULE_FIELDS = {"id", "match", "action", "note", "link"}
MATCH_FIELDS = {"vendor", "arch", "device_ids", "driver_below", "driver_at_least", "renderer", "os"}
RANGE = re.compile(r"^(0[xX])?[0-9A-Fa-f]+(-(0[xX])?[0-9A-Fa-f]+)?$")
# crashdump::GpuVendorName
VENDORS = {0x10DE: "nvidia", 0x1002: "amd", 0x1022: "amd", 0x8086: "intel", 0x5143: "qualcomm", 0x106B: "apple",
           0x1414: "microsoft", 0x10005: "mesa"}
# the nvidia ranges of utilities/crashdump_format.cpp, the narrow ones first
NVIDIA = [(0x1D81, 0x1D81, "volta"), (0x1DB0, 0x1DBF, "volta"), (0x1DF0, 0x1DF6, "volta"), (0x15F0, 0x15FF, "pascal"),
          (0x0F00, 0x12FF, "kepler"), (0x1300, 0x14FF, "maxwell"), (0x1600, 0x17FF, "maxwell"), (0x1B00, 0x1DFF, "pascal"),
          (0x1E00, 0x1FFF, "turing"), (0x2180, 0x21FF, "turing"), (0x2000, 0x20FF, "ampere"), (0x2200, 0x25FF, "ampere"),
          (0x2600, 0x28FF, "ada"), (0x2900, 0x2FFF, "blackwell")]


def parse_range(text: str) -> tuple[int, int]:
    first, _, last = text.partition("-")
    low, high = int(first, 16), int(last or first, 16)
    if high < low:
        raise ValueError(f"{text}: the range runs backwards")
    return low, high


def check(policy: object) -> list[str]:
    """What is wrong with a policy; nothing when the simulator will take it."""
    if not isinstance(policy, dict):
        return ["not a JSON object"]
    problems = []
    if policy.get("schema") != SCHEMA:
        problems.append(f"schema {policy.get('schema')!r}, not {SCHEMA}")
    version = policy.get("version")
    if not isinstance(version, int) or isinstance(version, bool) or version < 1:
        problems.append("version: a whole number from 1")
    if "issued_utc" in policy and not isinstance(policy["issued_utc"], str):
        problems.append("issued_utc: text")
    rules = policy.get("rules")
    if not isinstance(rules, list):
        return problems + ["rules: a list"]
    seen: set[str] = set()
    for index, rule in enumerate(rules):
        problems += [f"rule {index}: {problem}" for problem in check_rule(rule, seen)]
    return problems


def check_id(rule: dict, seen: set[str]) -> list[str]:
    ident = rule.get("id")
    if not isinstance(ident, str) or not ident:
        return ["no id"]
    if ident in seen:
        return [f"the id {ident} twice"]
    seen.add(ident)
    return []


def check_device_ids(device_ids: object) -> list[str]:
    if not isinstance(device_ids, list):
        return ["device_ids: a list"]
    problems = []
    for text in device_ids:
        valid = isinstance(text, str) and bool(RANGE.match(text))
        try:
            if valid:
                parse_range(text)
        except ValueError:
            valid = False
        if not valid:
            problems.append(f'device_ids: {text!r}, not "0x1380" or "0x1380-0x13ff"')
    return problems


def check_match(match: dict) -> list[str]:
    problems = [f"unknown match field {name}" for name in match if name not in MATCH_FIELDS]
    problems += [f"{name}: text" for name in ("vendor", "driver_below", "driver_at_least", "renderer", "os")
                 if name in match and not isinstance(match[name], str)]
    if not isinstance(match.get("arch", []), list):
        problems.append("arch: a list")
    return problems + check_device_ids(match.get("device_ids", []))


def check_rule(rule: object, seen: set[str]) -> list[str]:
    if not isinstance(rule, dict):
        return ["an object"]
    problems = [f"unknown field {name}" for name in rule if name not in RULE_FIELDS]
    problems += check_id(rule, seen)
    problems += [f"{name}: text" for name in ("note", "link") if name in rule and not isinstance(rule[name], str)]
    if rule.get("action") not in ACTIONS:
        problems.append(f"action {rule.get('action')!r}: one of {', '.join(ACTIONS)}")
    match = rule.get("match")
    if not isinstance(match, dict):
        return problems + ["no match"]
    return problems + check_match(match)


def compare_parts(left: str, right: str) -> int:
    """-1, 0 or 1 for one part of two versions: as numbers when both are (an empty part is 0), as text otherwise."""
    if (left or "0").isdigit() and (right or "0").isdigit():
        left_number, right_number = int(left or 0), int(right or 0)
        return (left_number > right_number) - (left_number < right_number)
    return (left > right) - (left < right)


def compare_versions(left: str, right: str) -> int:
    a, b = left.split(".") if left else [], right.split(".") if right else []
    for index in range(max(len(a), len(b))):
        order = compare_parts(a[index] if index < len(a) else "", b[index] if index < len(b) else "")
        if order:
            return order
    return 0


def architecture(vendor_id: int, device_id: int) -> str:
    if vendor_id != 0x10DE:
        return "unknown"
    return next((name for low, high, name in NVIDIA if low <= device_id <= high), "unknown")


def matches(rule: dict, card: dict) -> bool:
    match = rule["match"]
    if match.get("vendor") and match["vendor"].lower() != VENDORS.get(card["vendor_id"], "unknown"):
        return False
    if match.get("arch") and architecture(card["vendor_id"], card["device_id"]) not in [name.lower() for name in match["arch"]]:
        return False
    if match.get("device_ids") and not any(low <= card["device_id"] <= high for low, high in map(parse_range, match["device_ids"])):
        return False
    for name, key in (("renderer", "renderer"), ("os", "os")):
        if match.get(name) and match[name].lower() != card[key]:
            return False
    return driver_matches(match, card["driver"])


def driver_matches(match: dict, driver: str) -> bool:
    below, at_least = match.get("driver_below"), match.get("driver_at_least")
    if not below and not at_least:
        return True
    if not driver:
        return False
    if below and compare_versions(driver, below) >= 0:
        return False
    return not at_least or compare_versions(driver, at_least) >= 0


def openssl(*arguments: str, data: bytes | None = None) -> bytes:
    result = subprocess.run(["openssl", *arguments], input=data, capture_output=True, check=False)
    if result.returncode != 0:
        raise SystemExit(f"openssl {' '.join(arguments)}: {result.stderr.decode(errors='replace').strip()}")
    return result.stdout


def load(path: Path) -> dict:
    policy = json.loads(path.read_text(encoding="utf-8"))
    problems = check(policy)
    if problems:
        raise SystemExit(f"{path}:\n  " + "\n  ".join(problems))
    return policy


def make_keys(args: argparse.Namespace) -> None:
    key = inside(args.key)
    openssl("ecparam", "-name", "prime256v1", "-genkey", "-noout", "-out", str(key))
    public = key.with_name(key.stem + ".pub.pem")
    openssl("ec", "-in", str(key), "-pubout", "-out", str(public))
    print(f"private {key} (keep it away from the repository), public {public} (for StarterNG's trusted keys)")


def check_command(args: argparse.Namespace) -> None:
    path = inside(args.policy)
    policy = load(path)
    print(f"{path}: version {policy['version']}, {len(policy['rules'])} rules, fine")


def match_command(args: argparse.Namespace) -> None:
    policy = load(inside(args.policy))
    card = {"vendor_id": args.vendor_id, "device_id": args.device_id, "driver": args.driver, "renderer": args.renderer, "os": args.os}
    hits = [rule for rule in policy["rules"] if matches(rule, card)]
    for rule in hits:
        print(f"{rule['id']}: {rule['action']}  {rule.get('note', '')}")
    # as the simulator does: marked by an unsupported rule, moved to opengl by a use_opengl rule, each on its own
    effects = []
    for action in ("unsupported", "use_opengl"):
        first = next((rule for rule in hits if rule["action"] == action), None)
        if first:
            effects.append(f"{action} ({first['id']})")
    print(f"=> {', '.join(effects) or ('warn' if hits else 'none')}")


def sign_command(args: argparse.Namespace) -> None:
    path = inside(args.policy)
    load(path)
    signature = openssl("dgst", "-sha256", "-sign", str(inside(args.key)), data=path.read_bytes())
    target = path.with_name(path.name + ".sig")
    target.write_text(base64.b64encode(signature).decode("ascii") + "\n", encoding="ascii")
    print(f"signed: {target}")


def verify_command(args: argparse.Namespace) -> None:
    path = inside(args.policy)
    load(path)
    signature = base64.b64decode(path.with_name(path.name + ".sig").read_text(encoding="ascii"))
    # written and closed before openssl reads it: Windows doesn't let another program open a file still open here
    with tempfile.TemporaryDirectory() as folder:
        file = Path(folder) / "policy.sig"
        file.write_bytes(signature)
        print(openssl("dgst", "-sha256", "-verify", str(inside(args.public)), "-signature", str(file), data=path.read_bytes()).decode().strip())


def parse_arguments(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)
    checking = commands.add_parser("check")
    checking.add_argument("policy", type=Path)
    checking.set_defaults(run=check_command)
    matching = commands.add_parser("match")
    matching.add_argument("policy", type=Path)
    matching.add_argument("--vendor-id", type=lambda text: int(text, 16), required=True)
    matching.add_argument("--device-id", type=lambda text: int(text, 16), default=0)
    matching.add_argument("--driver", default="")
    matching.add_argument("--renderer", default="vulkan", choices=["vulkan", "opengl"])
    matching.add_argument("--os", default="windows", choices=["windows", "wine", "linux"])
    matching.set_defaults(run=match_command)
    signing = commands.add_parser("sign")
    signing.add_argument("policy", type=Path)
    signing.add_argument("--key", type=Path, required=True)
    signing.set_defaults(run=sign_command)
    verifying = commands.add_parser("verify")
    verifying.add_argument("policy", type=Path)
    verifying.add_argument("--public", type=Path, required=True)
    verifying.set_defaults(run=verify_command)
    keys = commands.add_parser("keygen")
    keys.add_argument("key", type=Path)
    keys.set_defaults(run=make_keys)
    return parser.parse_args(argv)


def main(argv: list[str]) -> None:
    """Every path given is read and written inside the working folder."""
    args = parse_arguments(argv)
    args.run(args)


if __name__ == "__main__":
    main(sys.argv[1:])
