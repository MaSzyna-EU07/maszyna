#!/usr/bin/env python3
"""Sends a symbol store (tools/crash/symstore.py) to the symbol server of eu07.ingest/1.

    upload_symbols.py store --server https://crash.example --token <the CI's token>

Each file goes up as PUT /v1/symbols/<path in store/symbols> and each manifest as PUT /v1/builds/<name>; a file the
server already has (HEAD answers 200) isn't sent again, so a store can be sent whole after every build. A failure is
retried three times, then the script fails: a build whose symbols didn't get there is a build whose crashes can't be
read, which the CI has to show.
"""

from __future__ import annotations

import argparse
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

ATTEMPTS = 3


def request(method: str, url: str, token: str, body: bytes | None = None) -> int:
    message = urllib.request.Request(url, data=body, method=method)
    message.add_header("Authorization", f"Bearer {token}")
    if body is not None:
        message.add_header("Content-Type", "application/octet-stream")
    try:
        with urllib.request.urlopen(message, timeout=300) as response:  # noqa: S310 - the server is the one given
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
    parser.add_argument("store", type=Path)
    parser.add_argument("--server", required=True)
    parser.add_argument("--token", required=True)
    args = parser.parse_args(argv)
    base = args.server.rstrip("/")
    failed = []
    for root, prefix in ((args.store / "symbols", "symbols"), (args.store / "builds", "builds")):
        if not root.is_dir():
            continue
        for path in sorted(p for p in root.rglob("*") if p.is_file()):
            relative = path.relative_to(root).as_posix()
            if not send(path, f"{base}/v1/{prefix}/{relative}", args.token):
                failed.append(relative)
    if failed:
        print(f"not sent: {', '.join(failed)}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
