#!/usr/bin/env python3
"""The crash report server of MaSzyna, eu07.ingest/1, as one file with the standard library only: for any machine with
Python (a VPS, a home server) until Sentry or the Cloudflare Worker (tools/crash/worker) takes over, and for the tests.

    EU07_MAINTAINER_TOKEN=... EU07_CI_TOKEN=... EU07_TLS_CERT=cert.pem EU07_TLS_KEY=key.pem \\
        ingest_server.py --data /srv/eu07-crash --listen 0.0.0.0:8707

It speaks HTTPS only (a certificate of Let's Encrypt will do, or of the proxy in front of it). Behind one proxy that adds
the client's address to X-Forwarded-For (nginx's $proxy_add_x_forwarded_for, Caddy), --behind-proxy makes the
per-address limit go by that address, the last of the header; without a proxy it stays off, as a client could set the
header itself. The tokens and the
certificate come from the environment (a systemd EnvironmentFile, for one), never from the command line, where every
user of the machine could read them in the list of the processes.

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
address, per install and in all, and stop while the disk is nearly full. Nothing identifying is kept beyond the report itself: the address is used for the limits only,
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
import shutil
import ssl
import sys
import threading
import time
import zipfile
import zlib
from dataclasses import dataclass, field
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, unquote, urlsplit

PROTOCOL = "eu07.ingest/1"
UUID = re.compile(r"^[0-9a-f]{8}-[0-9a-f]{4}-4[0-9a-f]{3}-[89ab][0-9a-f]{3}-[0-9a-f]{12}$")
SHORT_ID = re.compile(r"^MSZ-[0-9A-HJKMNP-TV-Z]{5}-[0-9A-HJKMNP-TV-Z]{5}$")


def valid_short_id(value: object) -> str | None:
    """The short id a report names, or None for anything else: it is a file name in the index."""
    return value if isinstance(value, str) and SHORT_ID.match(value) else None
REPORT_JSON = "report.json"
UPLOAD_DUMP = "crash.upload.dmp"
PACKAGE_NAMES = {REPORT_JSON, UPLOAD_DUMP, "log.txt"}
# module/debug id/file; a name starts with a letter, a digit or _ (ASCII), so "." and ".." never lead out of the area
SYMBOL_PATH = re.compile(r"^\w[\w.+\-]*/[A-Fa-f0-9]+/\w[\w.+\-]*$", re.ASCII)
BUILD_NAME = re.compile(r"^[A-Za-z0-9._\-]+\.json$")
AREA_PATTERNS = {"symbols": SYMBOL_PATH, "builds": BUILD_NAME}


@dataclass
class Limits:
    max_package: int = 32 * 1024 * 1024
    max_symbol: int = 1024 * 1024 * 1024
    per_address_per_hour: int = 30
    per_install_per_day: int = 20
    # of all the senders together: the addresses and the install ids are the sender's to change
    total_per_hour: int = 300
    # no report is taken once the disk of the data has less free than this
    min_free_disk: int = 2 * 1024 * 1024 * 1024
    max_unpacked: int = 512 * 1024 * 1024
    # report.json is the one entry read whole: the dump is checked by its first bytes, the log not at all
    max_report: int = 1024 * 1024


@dataclass
class Config:
    data: Path
    maintainer_token: str
    ci_token: str
    limits: Limits = field(default_factory=Limits)
    # behind a proxy that sets X-Forwarded-For (--behind-proxy): the client's address is taken from it
    behind_proxy: bool = False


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


def write_whole(path: Path, content: bytes) -> None:
    """The file whole or not at all: written beside it, then put in its place."""
    temporary = path.with_name(path.name + ".part")
    temporary.write_bytes(content)
    temporary.replace(path)


def read_note(path: Path) -> dict | None:
    """A note of a report, none for one that can't be read (a disk that failed under it): it is passed over, not the end of
    the list or of the retention."""
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    return data if isinstance(data, dict) and isinstance(data.get("crash_id"), str) and UUID.match(data["crash_id"]) else None


# what a damaged entry raises as it unpacks: a bad deflate stream, a bad checksum, a method zipfile can't read
DAMAGED = (zipfile.BadZipFile, zlib.error, NotImplementedError, EOFError, RuntimeError)


def package_entries(archive: zipfile.ZipFile, limits: Limits) -> set[str]:
    """The names of the entries of a package, once they are the ones a package has and none is too large."""
    names = {}
    unpacked = 0
    for info in archive.infolist():
        if info.filename not in PACKAGE_NAMES or info.is_dir():
            raise PackageError("an unexpected entry in the package")
        names[info.filename] = info
        unpacked += info.file_size
    if unpacked > limits.max_unpacked:
        raise PackageError("unpacks too large")
    if REPORT_JSON not in names:
        raise PackageError("no report.json")
    if names[REPORT_JSON].file_size > limits.max_report:
        raise PackageError("report.json too large")
    return set(names)


def package_report(archive: zipfile.ZipFile, crash_id: str) -> dict:
    """The report.json of a package, once it is a report of the crash."""
    try:
        report = json.loads(archive.read(REPORT_JSON).decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as error:
        raise PackageError("report.json is no JSON") from error
    except DAMAGED as error:
        raise PackageError("a damaged entry") from error
    if not isinstance(report, dict) or not str(report.get("schema", "")).startswith("eu07.crash/"):
        raise PackageError("report.json is no eu07.crash report")
    if report.get("crash_id") != crash_id:
        raise PackageError("report.json names another crash")
    return report


def check_dump(archive: zipfile.ZipFile) -> None:
    try:
        with archive.open(UPLOAD_DUMP) as dump:
            signature = dump.read(4)
    except DAMAGED as error:
        raise PackageError("a damaged entry") from error
    if signature != b"MDMP":
        raise PackageError("crash.upload.dmp is no minidump")


def check_package(body: bytes, crash_id: str, limits: Limits) -> dict:
    """The report.json of a package, once the package passes; PackageError says why it doesn't."""
    try:
        archive = zipfile.ZipFile(io.BytesIO(body))
    except zipfile.BadZipFile as error:
        raise PackageError("not a zip") from error
    with archive:
        names = package_entries(archive, limits)
        report = package_report(archive, crash_id)
        if UPLOAD_DUMP in names:
            check_dump(archive)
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
            note = {
                "crash_id": crash_id,
                "short_id": valid_short_id(report.get("short_id")),
                "install_id": report.get("install_id"),
                "received_unix": int(time.time()),
                "bytes": len(body),
            }
            # the note first: a package is found for the retention by its note, so none is left without one
            write_whole(month / f"{crash_id}.json", json.dumps(note).encode("utf-8"))
            write_whole(month / f"{crash_id}.zip", body)
            if short_id := valid_short_id(report.get("short_id")):
                # the sender names the short id: the first report to name one keeps it, so a short id quoted in public
                # can't be taken over by another upload
                try:
                    with (self.root / "index" / short_id).open("x", encoding="ascii") as index:
                        index.write(crash_id)
                except FileExistsError:
                    pass
            return True

    def report_path(self, crash_id: str) -> Path | None:
        return self._find(crash_id)

    def list_reports(self, since: int) -> list[dict]:
        notes = []
        for month in sorted((self.root / "reports").iterdir()):
            for note in month.glob("*.json"):
                data = read_note(note)
                if data is not None and data.get("received_unix", 0) >= since:
                    notes.append(data)
        return sorted(notes, key=lambda data: data.get("received_unix", 0))

    def _remove_report(self, note: Path, data: dict) -> None:
        """The package of the note, the note, and its entry of the index."""
        note.with_name(f"{data['crash_id']}.zip").unlink(missing_ok=True)
        note.unlink()
        # a note written before the short id was checked may name any path
        short_id = valid_short_id(data.get("short_id"))
        index = self.root / "index" / short_id if short_id else None
        if index and index.is_file() and index.read_text(encoding="ascii").strip() == data["crash_id"]:
            # only the entry of this report: a short id another report kept stays with it
            index.unlink()

    @staticmethod
    def _remove_stale_parts(month: Path) -> None:
        """What an upload cut off by a crash of the server left."""
        for part in month.glob("*.part"):
            try:
                stale = part.stat().st_mtime < time.time() - 3600
            except FileNotFoundError:
                # put in its place by an upload since the listing: nothing left over
                continue
            if stale:
                part.unlink(missing_ok=True)

    def remove_older_than(self, days: int) -> int:
        """The retention: packages received more than days ago go, with their notes and index entries."""
        limit = time.time() - days * 86400
        removed = 0
        for month in (self.root / "reports").iterdir():
            # listed before any of them goes
            for note in sorted(month.glob("*.json")):
                data = read_note(note)
                if data is None or data.get("received_unix", 0) >= limit:
                    continue
                self._remove_report(note, data)
                removed += 1
            self._remove_stale_parts(month)
        return removed

    def file_path(self, area: str, relative: str) -> Path:
        return self.root / area / relative

    def put_file(self, area: str, relative: str, body: bytes) -> None:
        target = self.file_path(area, relative)
        target.parent.mkdir(parents=True, exist_ok=True)
        temporary = target.with_name(target.name + ".part")
        temporary.write_bytes(body)
        temporary.replace(target)

    def find_file(self, area: str, relative: str) -> Path | None:
        """A file of the store by a path of its form. The tools ask for a debug id in either case; the store keeps it
        upper case and the names as built."""
        if not AREA_PATTERNS[area].match(relative):
            return None
        candidates = [relative]
        if area == "symbols":
            name, ident, file = relative.split("/")
            candidates.append(f"{name}/{ident.upper()}/{file}")
        return next((self.file_path(area, candidate) for candidate in candidates if self.file_path(area, candidate).is_file()), None)


@dataclass
class Service:
    """What every request of a server works with."""

    config: Config
    store: Store
    limiter: RateLimiter


# GET routes by prefix, longest first where one is the start of another
GET_ROUTES = (("/v1/reports/", "get_report"), ("/symbols/", "get_symbol"), ("/builds/", "get_build"))
PUT_ROUTES = (("/v1/reports/", "put_report"), ("/v1/symbols/", "put_symbol"), ("/v1/builds/", "put_build"))
HEAD_ROUTES = (("/v1/symbols/", "head_symbol"), ("/v1/builds/", "head_build"))
NO_ROUTE = "no such route"


class Handler(BaseHTTPRequestHandler):
    server_version = "eu07-ingest/1"
    protocol_version = "HTTP/1.1"
    # a connection that says nothing (a TLS handshake never finished, a body that never comes) is dropped
    timeout = 30
    service: Service

    def setup(self) -> None:
        super().setup()
        # the TLS handshake of the connection, in its own thread (see https_server)
        if hasattr(self.connection, "do_handshake"):
            self.connection.do_handshake()

    def log_message(self, format: str, *args) -> None:  # noqa: A002 - the name of the base class
        # no addresses in the log
        status = args[1] if len(args) > 1 else ""
        sys.stderr.write(f"{self.log_date_time_string()} {self.command} {self.path.split('?')[0]} {status}\n")

    # answers

    def start_answer(self, status: HTTPStatus, content_type: str, length: int) -> None:
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(length))
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("X-EU07-Protocol", PROTOCOL)
        if status >= HTTPStatus.BAD_REQUEST:
            # a refusal may come before the body is read: what's left of it must not be taken for the next request
            self.send_header("Connection", "close")
            self.close_connection = True

    def send_json(self, status: HTTPStatus, payload: dict | None = None) -> None:
        data = json.dumps(payload or {"status": status.phrase}).encode("utf-8")
        self.start_answer(status, "application/json", len(data))
        self.end_headers()
        if self.command != "HEAD":
            self.write_out(io.BytesIO(data))

    def send_file(self, path: Path, content_type: str) -> None:
        """A file of the store as it is, as a download: never shown by a browser as a page."""
        self.start_answer(HTTPStatus.OK, content_type, path.stat().st_size)
        self.send_header("Content-Disposition", "attachment")
        self.end_headers()
        if self.command != "HEAD":
            with path.open("rb") as source:
                self.write_out(source)

    def write_out(self, source) -> None:
        try:
            shutil.copyfileobj(source, self.wfile)
        except (BrokenPipeError, ConnectionResetError):
            self.close_connection = True

    def refuse(self, status: HTTPStatus, reason: str) -> None:
        self.send_json(status, {"error": reason})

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
        # behind a declared proxy the client's address is the last of X-Forwarded-For, the one the proxy added: what comes
        # before it the client may have sent itself. without a proxy the whole header is the client's own word, a new one
        # with each upload if it likes, and the connection's address counts
        forwarded = self.headers.get("X-Forwarded-For", "") if self.service.config.behind_proxy else ""
        return forwarded.split(",")[-1].strip() if forwarded.strip() else self.client_address[0]

    # routes

    def route(self, routes: tuple[tuple[str, str], ...]) -> None:
        path = unquote(urlsplit(self.path).path)
        for prefix, name in routes:
            if path.startswith(prefix):
                getattr(self, name)(path.removeprefix(prefix))
                return
        self.refuse(HTTPStatus.NOT_FOUND, NO_ROUTE)

    def do_PUT(self) -> None:  # noqa: N802 - the name http.server calls
        self.route(PUT_ROUTES)

    def do_HEAD(self) -> None:  # noqa: N802
        self.route(HEAD_ROUTES)

    def do_GET(self) -> None:  # noqa: N802
        parts = urlsplit(self.path)
        path = unquote(parts.path)
        if path == "/v1/health":
            self.send_json(HTTPStatus.OK, {"protocol": PROTOCOL, "status": "ok"})
        elif path == "/v1/reports":
            self.list_reports(parse_qs(parts.query))
        else:
            self.route(GET_ROUTES)

    # reports

    def put_report(self, crash_id: str) -> None:
        service = self.service
        limits = service.config.limits
        if not UUID.match(crash_id):
            self.refuse(HTTPStatus.BAD_REQUEST, "the crash id is a version 4 UUID")
            return
        if not service.limiter.allow("address:" + service.limiter.key(self.address()), limits.per_address_per_hour, 3600):
            self.refuse(HTTPStatus.TOO_MANY_REQUESTS, "too many reports from here, try later")
            return
        # after the limit of the address, so what one address is refused doesn't use up the share of the others
        if not service.limiter.allow("total", limits.total_per_hour, 3600):
            self.refuse(HTTPStatus.TOO_MANY_REQUESTS, "too many reports at the moment, try later")
            return
        if shutil.disk_usage(service.config.data).free < limits.min_free_disk:
            self.refuse(HTTPStatus.INSUFFICIENT_STORAGE, "no room for reports at the moment")
            return
        body = self.read_body(limits.max_package)
        if body is None:
            return
        try:
            report = check_package(body, crash_id, limits)
        except PackageError as error:
            self.refuse(HTTPStatus.BAD_REQUEST, str(error))
            return
        install = str(report.get("install_id", ""))
        if install and not service.limiter.allow("install:" + service.limiter.key(install), limits.per_install_per_day, 86400):
            self.refuse(HTTPStatus.TOO_MANY_REQUESTS, "too many reports from this installation today")
            return
        stored = service.store.put_report(crash_id, body, report)
        short_id = valid_short_id(report.get("short_id"))
        self.send_json(HTTPStatus.CREATED if stored else HTTPStatus.OK,
                       {"crash_id": crash_id, "short_id": short_id, "received_unix": int(time.time()), "stored": stored})

    def get_report(self, report_id: str) -> None:
        if not self.authorized(self.service.config.maintainer_token):
            self.refuse(HTTPStatus.UNAUTHORIZED, "maintainers only")
            return
        crash_id = self.service.store.resolve(report_id)
        path = self.service.store.report_path(crash_id) if crash_id else None
        if path is None:
            self.refuse(HTTPStatus.NOT_FOUND, "no such report")
            return
        self.send_file(path, "application/zip")

    def list_reports(self, query: dict) -> None:
        if not self.authorized(self.service.config.maintainer_token):
            self.refuse(HTTPStatus.UNAUTHORIZED, "maintainers only")
            return
        given = query.get("since", ["0"])[0]
        since = int(given) if given.isdigit() else 0
        self.send_json(HTTPStatus.OK, {"reports": self.service.store.list_reports(since)})

    # the symbol store and the build manifests

    def put_symbol(self, relative: str) -> None:
        self.put_file("symbols", relative)

    def put_build(self, relative: str) -> None:
        self.put_file("builds", relative)

    def head_symbol(self, relative: str) -> None:
        self.head_file("symbols", relative)

    def head_build(self, relative: str) -> None:
        self.head_file("builds", relative)

    def get_symbol(self, relative: str) -> None:
        self.get_file("symbols", relative)

    def get_build(self, relative: str) -> None:
        self.get_file("builds", relative)

    def put_file(self, area: str, relative: str) -> None:
        if not self.authorized(self.service.config.ci_token):
            self.refuse(HTTPStatus.UNAUTHORIZED, "token required")
            return
        if not AREA_PATTERNS[area].match(relative):
            self.refuse(HTTPStatus.BAD_REQUEST, "not a path of the store")
            return
        body = self.read_body(self.service.config.limits.max_symbol)
        if body is None:
            return
        self.service.store.put_file(area, relative, body)
        self.send_json(HTTPStatus.CREATED, {"stored": f"{area}/{relative}"})

    def head_file(self, area: str, relative: str) -> None:
        if not self.authorized(self.service.config.ci_token):
            self.refuse(HTTPStatus.UNAUTHORIZED, "token required")
            return
        found = self.service.store.find_file(area, relative)
        self.send_json(HTTPStatus.OK if found else HTTPStatus.NOT_FOUND)

    def get_file(self, area: str, relative: str) -> None:
        found = self.service.store.find_file(area, relative)
        if found is None:
            self.refuse(HTTPStatus.NOT_FOUND, "not in the store")
            return
        self.send_file(found, "application/octet-stream")


def make_handler(config: Config, store: Store, limiter: RateLimiter) -> type[Handler]:
    """The handler class of a server, bound to what it serves."""
    return type("BoundHandler", (Handler,), {"service": Service(config, store, limiter)})


def https_server(address: tuple[str, int], handler: type[Handler], context: ssl.SSLContext) -> ThreadingHTTPServer:
    """The server speaks HTTPS only. Its listening socket is TLS; each accepted connection does its handshake in its
    own thread (Handler.setup), so a client that never finishes one holds up nobody else."""
    server = ThreadingHTTPServer(address, handler)
    server.socket = context.wrap_socket(server.socket, server_side=True, do_handshake_on_connect=False)
    return server


def tls_context(certificate: str, key: str) -> ssl.SSLContext:
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    context.minimum_version = ssl.TLSVersion.TLSv1_2
    context.load_cert_chain(certificate, key)
    return context


def environment(name: str) -> str:
    return os.environ.get(name, "").strip()


def parse_arguments(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--data", type=Path, required=True, help="where the reports and the symbol store are kept")
    parser.add_argument("--listen", default="127.0.0.1:8707", help="address:port")
    parser.add_argument("--retention-days", type=int, default=90, help="how long a report is kept")
    parser.add_argument("--purge", action="store_true", help="remove the reports past the retention and end")
    parser.add_argument("--behind-proxy", action="store_true",
                        help="one proxy in front adds the client to X-Forwarded-For: the per-address limit goes by the last "
                             "address of it; never without a proxy")
    return parser.parse_args(argv)


def main(argv: list[str]) -> int:
    args = parse_arguments(argv)
    store = Store(args.data)
    if args.purge:
        print(f"removed {store.remove_older_than(args.retention_days)} reports")
        return 0
    config = Config(args.data, environment("EU07_MAINTAINER_TOKEN"), environment("EU07_CI_TOKEN"), behind_proxy=args.behind_proxy)
    if not config.maintainer_token or not config.ci_token:
        print("both tokens are needed: EU07_MAINTAINER_TOKEN and EU07_CI_TOKEN", file=sys.stderr)
        return 2
    certificate, key = environment("EU07_TLS_CERT"), environment("EU07_TLS_KEY")
    if not certificate or not key:
        print("the certificate and its key are needed: EU07_TLS_CERT and EU07_TLS_KEY (PEM files)", file=sys.stderr)
        return 2
    host, port = args.listen.rsplit(":", 1)
    server = https_server((host, int(port)), make_handler(config, store, RateLimiter()), tls_context(certificate, key))
    print(f"{PROTOCOL} over https on {args.listen}, data in {args.data}")
    server.serve_forever()
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
