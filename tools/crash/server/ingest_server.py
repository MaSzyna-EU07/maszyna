#!/usr/bin/env python3
"""The crash report server of MaSzyna, eu07.ingest/1, as one file with the standard library only: for any machine with
Python (a VPS, a home server) until Sentry or the Cloudflare Worker (tools/crash/worker) takes over, and for the tests.

    ingest_server.py --data /srv/eu07-crash --listen 127.0.0.1:8707 --maintainer-token-file ... --ci-token-file ...

Put it behind a reverse proxy that does the TLS (nginx, Caddy); it speaks plain HTTP itself.

The protocol (the same for every implementation):

    PUT  /v1/reports/{crash id}      a report package (.zip), from the starter         201 new, 200 already there
    GET  /v1/reports/{crash or short id}   the package back                            maintainers
    GET  /v1/reports?since=<unix>     the reports received since, newest last          maintainers
    PUT  /v1/symbols/{path}           a file of a symbol store (tools/crash/symstore.py) CI
    HEAD /v1/symbols/{path}           whether it is there                               CI
    PUT  /v1/builds/{name}.json       the manifest of a build                           CI
    GET  /symbols/{path}              the symbol store, for cdb and minidump-stackwalk  anyone
    GET  /builds/{name}.json          a manifest                                        anyone
    GET  /v1/health

A package is a .zip of report.json (eu07.crash/1 as the starter anonymized it, with install_id and the consent),
crash.upload.dmp and log.txt. The server checks what it can without trusting the sender: the size, the id, that the
zip holds only those names, that report.json names the same crash, that the dump is a minidump. The same crash id sent
again is accepted and not stored twice, so the starter may retry a broken upload whole. Uploads are limited per
address and per install. Nothing identifying is kept beyond the report itself: the address is used for the limits only,
as a salted hash, in memory.
"""

from __future__ import annotations

import argparse
import hashlib
import hmac
import io
import json
import os
import re
import secrets
import sys
import threading
import time
import zipfile
from dataclasses import dataclass, field
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, unquote, urlsplit

PROTOCOL = "eu07.ingest/1"
UUID = re.compile(r"^[0-9a-f]{8}-[0-9a-f]{4}-4[0-9a-f]{3}-[89ab][0-9a-f]{3}-[0-9a-f]{12}$")
SHORT_ID = re.compile(r"^MSZ-[0-9A-HJKMNP-TV-Z]{5}-[0-9A-HJKMNP-TV-Z]{5}$")
PACKAGE_NAMES = {"report.json", "crash.upload.dmp", "log.txt"}
SYMBOL_PATH = re.compile(r"^[A-Za-z0-9._+\-]+/[A-Fa-f0-9]+/[A-Za-z0-9._+\-]+$")
BUILD_NAME = re.compile(r"^[A-Za-z0-9._\-]+\.json$")


@dataclass
class Limits:
    max_package: int = 32 * 1024 * 1024
    max_symbol: int = 1024 * 1024 * 1024
    per_address_per_hour: int = 30
    per_install_per_day: int = 20
    max_unpacked: int = 512 * 1024 * 1024


@dataclass
class Config:
    data: Path
    maintainer_token: str
    ci_token: str
    limits: Limits = field(default_factory=Limits)


class RateLimiter:
    """Counts events per key in a sliding window, in memory: a restart forgets, which errs on letting reports in."""

    def __init__(self) -> None:
        self._events: dict[str, list[float]] = {}
        self._lock = threading.Lock()
        self._salt = secrets.token_bytes(16)

    def key(self, text: str) -> str:
        return hmac.new(self._salt, text.encode("utf-8"), hashlib.sha256).hexdigest()[:24]

    def allow(self, key: str, limit: int, window: float) -> bool:
        now = time.monotonic()
        with self._lock:
            events = [stamp for stamp in self._events.get(key, []) if now - stamp < window]
            if len(events) >= limit:
                self._events[key] = events
                return False
            events.append(now)
            self._events[key] = events
            return True


class PackageError(ValueError):
    pass


def check_package(body: bytes, crash_id: str, limits: Limits) -> dict:
    """The report.json of a package, once the package passes; PackageError says why it doesn't."""
    try:
        archive = zipfile.ZipFile(io.BytesIO(body))
    except zipfile.BadZipFile as error:
        raise PackageError("not a zip") from error
    with archive:
        names = set()
        unpacked = 0
        for info in archive.infolist():
            if info.filename not in PACKAGE_NAMES or info.is_dir():
                raise PackageError(f"unexpected entry {info.filename!r}")
            names.add(info.filename)
            unpacked += info.file_size
        if unpacked > limits.max_unpacked:
            raise PackageError("unpacks too large")
        if "report.json" not in names:
            raise PackageError("no report.json")
        try:
            report = json.loads(archive.read("report.json").decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError) as error:
            raise PackageError("report.json is no JSON") from error
        if not isinstance(report, dict) or not str(report.get("schema", "")).startswith("eu07.crash/"):
            raise PackageError("report.json is no eu07.crash report")
        if report.get("crash_id") != crash_id:
            raise PackageError("report.json names another crash")
        if "crash.upload.dmp" in names and archive.read("crash.upload.dmp")[:4] != b"MDMP":
            raise PackageError("crash.upload.dmp is no minidump")
        return report


class Store:
    """The reports and the symbol store on disk.

        reports/<yyyy-mm>/<crash id>.zip      the package as received
        reports/<yyyy-mm>/<crash id>.json     what the server noted: received, size, short id, install
        index/<short id>                      the crash id of a short id
        symbols/..., builds/...               the symbol store, as symstore.py lays it out
    """

    def __init__(self, root: Path) -> None:
        self.root = root
        self._lock = threading.Lock()
        for folder in ("reports", "index", "symbols", "builds"):
            (root / folder).mkdir(parents=True, exist_ok=True)

    def _find(self, crash_id: str) -> Path | None:
        for month in sorted((self.root / "reports").iterdir(), reverse=True):
            candidate = month / f"{crash_id}.zip"
            if candidate.is_file():
                return candidate
        return None

    def resolve(self, report_id: str) -> str | None:
        if UUID.match(report_id):
            return report_id
        if SHORT_ID.match(report_id):
            index = self.root / "index" / report_id
            return index.read_text(encoding="ascii").strip() if index.is_file() else None
        return None

    def put_report(self, crash_id: str, body: bytes, report: dict) -> bool:
        """True when stored now, False when it was there already."""
        with self._lock:
            if self._find(crash_id) is not None:
                return False
            month = self.root / "reports" / time.strftime("%Y-%m", time.gmtime())
            month.mkdir(parents=True, exist_ok=True)
            temporary = month / f"{crash_id}.zip.part"
            temporary.write_bytes(body)
            temporary.replace(month / f"{crash_id}.zip")
            note = {
                "crash_id": crash_id,
                "short_id": report.get("short_id"),
                "install_id": report.get("install_id"),
                "received_unix": int(time.time()),
                "bytes": len(body),
            }
            (month / f"{crash_id}.json").write_text(json.dumps(note), encoding="utf-8")
            short_id = report.get("short_id")
            if isinstance(short_id, str) and SHORT_ID.match(short_id):
                (self.root / "index" / short_id).write_text(crash_id, encoding="ascii")
            return True

    def get_report(self, crash_id: str) -> bytes | None:
        path = self._find(crash_id)
        return path.read_bytes() if path else None

    def list_reports(self, since: int) -> list[dict]:
        notes = []
        for month in sorted((self.root / "reports").iterdir()):
            for note in month.glob("*.json"):
                data = json.loads(note.read_text(encoding="utf-8"))
                if data.get("received_unix", 0) >= since:
                    notes.append(data)
        return sorted(notes, key=lambda data: data.get("received_unix", 0))

    def remove_older_than(self, days: int) -> int:
        """The retention: packages received more than days ago go, with their notes and index entries."""
        limit = time.time() - days * 86400
        removed = 0
        for month in (self.root / "reports").iterdir():
            for note in list(month.glob("*.json")):
                data = json.loads(note.read_text(encoding="utf-8"))
                if data.get("received_unix", 0) >= limit:
                    continue
                (month / f"{data['crash_id']}.zip").unlink(missing_ok=True)
                note.unlink()
                if data.get("short_id"):
                    (self.root / "index" / data["short_id"]).unlink(missing_ok=True)
                removed += 1
        return removed

    def file_path(self, area: str, relative: str) -> Path:
        return self.root / area / relative


def make_handler(config: Config, store: Store, limiter: RateLimiter):
    class Handler(BaseHTTPRequestHandler):
        server_version = "eu07-ingest/1"
        protocol_version = "HTTP/1.1"

        def log_message(self, format: str, *args) -> None:  # noqa: A002 - the name of the base class
            # no addresses in the log
            sys.stderr.write(f"{self.log_date_time_string()} {self.command} {self.path.split('?')[0]} {args[1] if len(args) > 1 else ''}\n")

        # answers

        def answer(self, status: HTTPStatus, payload: dict | None = None, body: bytes | None = None, content_type: str = "application/json") -> None:
            data = body if body is not None else json.dumps(payload or {"status": status.phrase}).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("X-EU07-Protocol", PROTOCOL)
            if status >= HTTPStatus.BAD_REQUEST:
                # a refusal may come before the body is read: what's left of it must not be taken for the next request
                self.send_header("Connection", "close")
                self.close_connection = True
            self.end_headers()
            if self.command != "HEAD":
                try:
                    self.wfile.write(data)
                except (BrokenPipeError, ConnectionResetError):
                    self.close_connection = True

        def refuse(self, status: HTTPStatus, reason: str) -> None:
            self.answer(status, {"error": reason})

        def authorized(self, token: str) -> bool:
            given = self.headers.get("Authorization", "")
            return bool(token) and hmac.compare_digest(given, f"Bearer {token}")

        def read_body(self, limit: int) -> bytes | None:
            length = self.headers.get("Content-Length")
            if length is None or not length.isdigit():
                self.refuse(HTTPStatus.LENGTH_REQUIRED, "Content-Length required")
                return None
            if int(length) > limit:
                self.refuse(HTTPStatus.REQUEST_ENTITY_TOO_LARGE, f"at most {limit} bytes")
                return None
            return self.rfile.read(int(length))

        def address(self) -> str:
            # behind a proxy the client is in X-Forwarded-For, which only the proxy may set
            forwarded = self.headers.get("X-Forwarded-For", "")
            return forwarded.split(",")[0].strip() if forwarded else self.client_address[0]

        # routes

        def do_PUT(self) -> None:  # noqa: N802 - the name http.server calls
            path = unquote(urlsplit(self.path).path)
            if path.startswith("/v1/reports/"):
                self.put_report(path.removeprefix("/v1/reports/"))
            elif path.startswith("/v1/symbols/"):
                self.put_file("symbols", path.removeprefix("/v1/symbols/"), SYMBOL_PATH)
            elif path.startswith("/v1/builds/"):
                self.put_file("builds", path.removeprefix("/v1/builds/"), BUILD_NAME)
            else:
                self.refuse(HTTPStatus.NOT_FOUND, "no such route")

        def do_HEAD(self) -> None:  # noqa: N802
            path = unquote(urlsplit(self.path).path)
            if path.startswith("/v1/symbols/") or path.startswith("/v1/builds/"):
                if not self.authorized(config.ci_token):
                    self.refuse(HTTPStatus.UNAUTHORIZED, "token required")
                    return
                area, relative = path.removeprefix("/v1/").split("/", 1)
                pattern = SYMBOL_PATH if area == "symbols" else BUILD_NAME
                present = bool(pattern.match(relative)) and store.file_path(area, relative).is_file()
                self.answer(HTTPStatus.OK if present else HTTPStatus.NOT_FOUND)
            else:
                self.refuse(HTTPStatus.NOT_FOUND, "no such route")

        def do_GET(self) -> None:  # noqa: N802
            parts = urlsplit(self.path)
            path = unquote(parts.path)
            if path == "/v1/health":
                self.answer(HTTPStatus.OK, {"protocol": PROTOCOL, "status": "ok"})
            elif path == "/v1/reports":
                self.list_reports(parse_qs(parts.query))
            elif path.startswith("/v1/reports/"):
                self.get_report(path.removeprefix("/v1/reports/"))
            elif path.startswith("/symbols/"):
                self.get_file("symbols", path.removeprefix("/symbols/"), SYMBOL_PATH)
            elif path.startswith("/builds/"):
                self.get_file("builds", path.removeprefix("/builds/"), BUILD_NAME)
            else:
                self.refuse(HTTPStatus.NOT_FOUND, "no such route")

        def put_report(self, crash_id: str) -> None:
            if not UUID.match(crash_id):
                self.refuse(HTTPStatus.BAD_REQUEST, "the crash id is a version 4 UUID")
                return
            if not limiter.allow("address:" + limiter.key(self.address()), config.limits.per_address_per_hour, 3600):
                self.refuse(HTTPStatus.TOO_MANY_REQUESTS, "too many reports from here, try later")
                return
            body = self.read_body(config.limits.max_package)
            if body is None:
                return
            try:
                report = check_package(body, crash_id, config.limits)
            except PackageError as error:
                self.refuse(HTTPStatus.BAD_REQUEST, str(error))
                return
            install = str(report.get("install_id", ""))
            if install and not limiter.allow("install:" + limiter.key(install), config.limits.per_install_per_day, 86400):
                self.refuse(HTTPStatus.TOO_MANY_REQUESTS, "too many reports from this installation today")
                return
            stored = store.put_report(crash_id, body, report)
            self.answer(HTTPStatus.CREATED if stored else HTTPStatus.OK,
                        {"crash_id": crash_id, "short_id": report.get("short_id"), "received_unix": int(time.time()), "stored": stored})

        def get_report(self, report_id: str) -> None:
            if not self.authorized(config.maintainer_token):
                self.refuse(HTTPStatus.UNAUTHORIZED, "maintainers only")
                return
            crash_id = store.resolve(report_id)
            body = store.get_report(crash_id) if crash_id else None
            if body is None:
                self.refuse(HTTPStatus.NOT_FOUND, "no such report")
                return
            self.answer(HTTPStatus.OK, body=body, content_type="application/zip")

        def list_reports(self, query: dict) -> None:
            if not self.authorized(config.maintainer_token):
                self.refuse(HTTPStatus.UNAUTHORIZED, "maintainers only")
                return
            since = int(query.get("since", ["0"])[0]) if query.get("since", ["0"])[0].isdigit() else 0
            self.answer(HTTPStatus.OK, {"reports": store.list_reports(since)})

        def put_file(self, area: str, relative: str, pattern: re.Pattern) -> None:
            if not self.authorized(config.ci_token):
                self.refuse(HTTPStatus.UNAUTHORIZED, "token required")
                return
            if not pattern.match(relative):
                self.refuse(HTTPStatus.BAD_REQUEST, "not a path of the store")
                return
            body = self.read_body(config.limits.max_symbol)
            if body is None:
                return
            target = store.file_path(area, relative)
            target.parent.mkdir(parents=True, exist_ok=True)
            temporary = target.with_name(target.name + ".part")
            temporary.write_bytes(body)
            temporary.replace(target)
            self.answer(HTTPStatus.CREATED, {"stored": f"{area}/{relative}"})

        def get_file(self, area: str, relative: str, pattern: re.Pattern) -> None:
            if not pattern.match(relative):
                self.refuse(HTTPStatus.NOT_FOUND, "not a path of the store")
                return
            target = store.file_path(area, relative)
            if not target.is_file():
                # the tools ask in different cases; the store keeps the ids upper case and the names as built
                name, ident, file = relative.split("/") if area == "symbols" else ("", "", "")
                if area == "symbols" and store.file_path(area, f"{name}/{ident.upper()}/{file}").is_file():
                    target = store.file_path(area, f"{name}/{ident.upper()}/{file}")
                else:
                    self.refuse(HTTPStatus.NOT_FOUND, "not in the store")
                    return
            self.answer(HTTPStatus.OK, body=target.read_bytes(), content_type="application/octet-stream")

    return Handler


def read_token(path: str | None, variable: str) -> str:
    if path:
        return Path(path).read_text(encoding="utf-8").strip()
    return os.environ.get(variable, "").strip()


def parse_arguments(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--data", type=Path, required=True, help="where the reports and the symbol store are kept")
    parser.add_argument("--listen", default="127.0.0.1:8707", help="address:port, behind the proxy that does the TLS")
    parser.add_argument("--maintainer-token-file", help="the token that reads reports (or EU07_MAINTAINER_TOKEN)")
    parser.add_argument("--ci-token-file", help="the token that writes symbols (or EU07_CI_TOKEN)")
    parser.add_argument("--retention-days", type=int, default=90, help="how long a report is kept")
    parser.add_argument("--purge", action="store_true", help="remove the reports past the retention and end")
    return parser.parse_args(argv)


def main(argv: list[str]) -> int:
    args = parse_arguments(argv)
    store = Store(args.data)
    if args.purge:
        print(f"removed {store.remove_older_than(args.retention_days)} reports")
        return 0
    config = Config(args.data, read_token(args.maintainer_token_file, "EU07_MAINTAINER_TOKEN"), read_token(args.ci_token_file, "EU07_CI_TOKEN"))
    if not config.maintainer_token or not config.ci_token:
        print("both tokens are needed: --maintainer-token-file and --ci-token-file (or the variables)", file=sys.stderr)
        return 2
    host, port = args.listen.rsplit(":", 1)
    server = ThreadingHTTPServer((host, int(port)), make_handler(config, store, RateLimiter()))
    print(f"{PROTOCOL} on {args.listen}, data in {args.data}")
    server.serve_forever()
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
