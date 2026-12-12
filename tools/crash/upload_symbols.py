#!/usr/bin/env python3
"""Sends a symbol store (tools/crash/symstore.py) to the symbol server of eu07.ingest/1.

    EU07_SYMBOL_SERVER=https://crash.example EU07_SYMBOL_TOKEN=<the CI's token> upload_symbols.py store

The server and the token come from the environment only: on the command line the token would be in the list of the
processes. The server is https only.

Each file goes up as PUT /v1/symbols/<path in store/symbols> and each manifest as PUT /v1/builds/<name>; a file the
server already has (HEAD answers 200) isn't sent again, so a store can be sent whole after every build. A failure is
retried three times, then the script fails: a build whose symbols didn't get there is a build whose crashes can't be
read, which the CI has to show.
"""

from __future__ import annotations

import argparse
import os
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from crashlib import checked_url, inside  # noqa: E402

ATTEMPTS = 3


def request(method: str, url: str, token: str, body: bytes | None = None) -> int:
    message = urllib.request.Request(url, data=body, method=method)
    message.add_header("Authorization", f"Bearer {token}")
    if body is not None:
        message.add_header("Content-Type", "application/octet-stream")
    try:
        with urllib.request.urlopen(message, timeout=300) as response:
            return response.status
    except urllib.error.HTTPError as error:
        return error.code


def send(path: Path, url: str, token: str) -> bool:
    if request("HEAD", url, token) == 200:
        return True
    body = path.read_bytes()
    for attempt in range(ATTEMPTS):
        status = request("PUT", url, token, body)
        if 200 <= status < 300:
            return True
        print(f"{url}: {status}, attempt {attempt + 1} of {ATTEMPTS}", file=sys.stderr)
        time.sleep(2 ** attempt)
    return False


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("store", type=Path, help="the symbol store, inside the working folder")
    args = parser.parse_args(argv)
    token = os.environ.get("EU07_SYMBOL_TOKEN", "").strip()
    if not os.environ.get("EU07_SYMBOL_SERVER") or not token:
        print("the server and the token are needed: EU07_SYMBOL_SERVER and EU07_SYMBOL_TOKEN", file=sys.stderr)
        return 2
    base = checked_url(os.environ["EU07_SYMBOL_SERVER"])
    store = inside(args.store)
    failed = []
    for root, prefix in ((store / "symbols", "symbols"), (store / "builds", "builds")):
        if not root.is_dir():
            continue
        for path in sorted(p for p in root.rglob("*") if p.is_file()):
            relative = path.relative_to(root).as_posix()
            if not send(path, f"{base}/v1/{prefix}/{urllib.parse.quote(relative)}", token):
                failed.append(relative)
    if failed:
        print(f"not sent: {', '.join(failed)}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
