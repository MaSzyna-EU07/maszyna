#!/usr/bin/env python3
"""Sends a symbol store (tools/crash/symstore.py) to the symbol server of eu07.ingest/1.

    EU07_SYMBOL_SERVER=https://crash.example EU07_SYMBOL_TOKEN=<the CI's token> upload_symbols.py store

The server and the token come from the environment only: on the command line the token would be in the list of the
processes. The server is https only.

Each file goes up as PUT /v1/symbols/<path in store/symbols> and each manifest as PUT /v1/builds/<name>; a file the
server already has (HEAD answers 200) isn't sent again, so a store can be sent whole after every build. A failure is
retried three times, then the script fails: a build whose symbols didn't get there is a build whose crashes can't be
read, which the CI has to show. When the server gives no answer at all, the files after that one aren't tried.
"""

from __future__ import annotations

import argparse
import http.client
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
# the status of a request the server gave no answer to
NO_ANSWER = 0


def request(method: str, url: str, token: str, body: bytes | None = None) -> int:
    """The status the server answered with, NO_ANSWER when the connection failed or broke."""
    message = urllib.request.Request(url, data=body, method=method)
    message.add_header("Authorization", f"Bearer {token}")
    if body is not None:
        message.add_header("Content-Type", "application/octet-stream")
    try:
        with urllib.request.urlopen(message, timeout=300) as response:
            return response.status
    except urllib.error.HTTPError as error:
        with error:
            return error.code
    except (OSError, http.client.HTTPException) as error:
        print(f"{method} {url}: {error}", file=sys.stderr)
        return NO_ANSWER


def send(path: Path, url: str, token: str) -> int:
    """The status of the last request: 200 to 299 when the server has the file."""
    status = request("HEAD", url, token)
    if status == 200:
        return status
    body = path.read_bytes()
    for attempt in range(ATTEMPTS):
        if attempt > 0:
            time.sleep(2 ** (attempt - 1))
        status = request("PUT", url, token, body)
        if 200 <= status < 300:
            return status
        print(f"{url}: {status or 'no answer'}, attempt {attempt + 1} of {ATTEMPTS}", file=sys.stderr)
    return status


def files_of(store: Path) -> list[tuple[Path, str]]:
    """The files of the store, each with the path it goes to under /v1."""
    files = []
    for prefix in ("symbols", "builds"):
        root = store / prefix
        files += [(path, f"{prefix}/{path.relative_to(root).as_posix()}") for path in sorted(root.rglob("*")) if path.is_file()]
    return files


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("store", type=Path, help="the symbol store, inside the working folder")
    args = parser.parse_args(argv)
    token = os.environ.get("EU07_SYMBOL_TOKEN", "").strip()
    if not os.environ.get("EU07_SYMBOL_SERVER") or not token:
        print("the server and the token are needed: EU07_SYMBOL_SERVER and EU07_SYMBOL_TOKEN", file=sys.stderr)
        return 2
    base = checked_url(os.environ["EU07_SYMBOL_SERVER"])
    files = files_of(inside(args.store))
    failed = []
    for index, (path, target) in enumerate(files):
        status = send(path, f"{base}/v1/{urllib.parse.quote(target)}", token)
        if 200 <= status < 300:
            continue
        failed.append(target)
        if status == NO_ANSWER:
            print(f"the server doesn't answer, {len(files) - index - 1} files after this one not tried", file=sys.stderr)
            break
    if failed:
        print(f"not sent: {', '.join(failed)}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
