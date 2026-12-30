"""Tests of the one-file eu07.ingest/1 server, over real HTTP on a free local port."""

from __future__ import annotations

import io
import os
import shutil
import ssl
import subprocess
import json
import sys
import tempfile
import threading
import time
import unittest
import uuid
import zipfile
from unittest import mock
from http.client import HTTPConnection, HTTPException, HTTPSConnection
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import ingest_server as server  # noqa: E402

MAINTAINER = "maintainer-token"
CI = "ci-token"


def package(crash_id: str, short_id: str = "MSZ-ABCDE-FGHJK", install: str = "install-1", extra: dict | None = None,
            dump: bytes = b"MDMP" + bytes(60), compression: int = zipfile.ZIP_STORED) -> bytes:
    buffer = io.BytesIO()
    with zipfile.ZipFile(buffer, "w", compression) as archive:
        report = {"schema": "eu07.crash/1", "crash_id": crash_id, "short_id": short_id, "install_id": install}
        report.update(extra or {})
        archive.writestr("report.json", json.dumps(report))
        archive.writestr("crash.upload.dmp", dump)
        archive.writestr("log.txt", "a log\n")
    return buffer.getvalue()


def damaged(body: bytes) -> bytes:
    """The package with the deflate stream of its first entry overwritten: the directory still reads."""
    info = zipfile.ZipFile(io.BytesIO(body)).infolist()[0]
    start = info.header_offset + 30 + len(info.filename.encode()) + len(info.extra)
    return body[:start] + b"\xff" * 8 + body[start + 8:]


@unittest.skipUnless(shutil.which("openssl"), "openssl makes the test certificate")
class ServerTest(unittest.TestCase):
    certificates: tempfile.TemporaryDirectory

    @classmethod
    def setUpClass(cls) -> None:
        # a certificate of localhost for the test: the server speaks HTTPS only, the client checks it as any would
        cls.certificates = tempfile.TemporaryDirectory()
        folder = Path(cls.certificates.name)
        subprocess.run(["openssl", "req", "-x509", "-newkey", "ec", "-pkeyopt", "ec_paramgen_curve:prime256v1", "-nodes",
                        "-keyout", str(folder / "key.pem"), "-out", str(folder / "cert.pem"), "-days", "1",
                        "-subj", "/CN=localhost", "-addext", "subjectAltName=DNS:localhost"],
                       check=True, capture_output=True)
        cls.context = server.tls_context(str(folder / "cert.pem"), str(folder / "key.pem"))
        cls.client_context = ssl.create_default_context(cafile=str(folder / "cert.pem"))

    @classmethod
    def tearDownClass(cls) -> None:
        cls.certificates.cleanup()

    def setUp(self) -> None:
        self.folder = tempfile.TemporaryDirectory()
        self.root = Path(self.folder.name)
        limits = server.Limits(max_package=64 * 1024, per_address_per_hour=5, per_install_per_day=3)
        config = server.Config(self.root, MAINTAINER, CI, limits)
        self.service_config = config
        self.store = server.Store(self.root)
        self.httpd = server.https_server(("127.0.0.1", 0), server.make_handler(config, self.store, server.RateLimiter()), self.context)
        self.thread = threading.Thread(target=self.httpd.serve_forever, daemon=True)
        self.thread.start()

    def tearDown(self) -> None:
        self.httpd.shutdown()
        self.httpd.server_close()
        self.folder.cleanup()

    def request(self, method: str, path: str, body: bytes | None = None, token: str | None = None,
                headers: dict | None = None) -> tuple[int, bytes]:
        connection = HTTPSConnection("localhost", self.httpd.server_address[1], timeout=10, context=self.client_context)
        sent = dict(headers or {})
        if token:
            sent["Authorization"] = f"Bearer {token}"
        if body is not None:
            sent["Content-Length"] = str(len(body))
        connection.request(method, path, body=body, headers=sent)
        response = connection.getresponse()
        data = response.read()
        connection.close()
        return response.status, data

    def test_a_report_is_stored_once_and_read_back_by_both_ids(self) -> None:
        crash_id = str(uuid.uuid4())
        body = package(crash_id)
        status, data = self.request("PUT", f"/v1/reports/{crash_id}", body)
        self.assertEqual(status, 201, data)
        self.assertTrue(json.loads(data)["stored"])
        status, data = self.request("PUT", f"/v1/reports/{crash_id}", body)
        self.assertEqual(status, 200)
        self.assertFalse(json.loads(data)["stored"])
        self.assertEqual(len(list((self.root / "reports").rglob("*.zip"))), 1)
        for report_id in (crash_id, "MSZ-ABCDE-FGHJK"):
            status, data = self.request("GET", f"/v1/reports/{report_id}", token=MAINTAINER)
            self.assertEqual(status, 200)
            self.assertEqual(data, body)

    def test_reading_reports_needs_the_maintainer_token(self) -> None:
        crash_id = str(uuid.uuid4())
        self.request("PUT", f"/v1/reports/{crash_id}", package(crash_id))
        self.assertEqual(self.request("GET", f"/v1/reports/{crash_id}")[0], 401)
        self.assertEqual(self.request("GET", f"/v1/reports/{crash_id}", token=CI)[0], 401)
        self.assertEqual(self.request("GET", "/v1/reports", token="wrong")[0], 401)
        status, data = self.request("GET", "/v1/reports?since=0", token=MAINTAINER)
        self.assertEqual(status, 200)
        self.assertEqual([note["crash_id"] for note in json.loads(data)["reports"]], [crash_id])
        status, data = self.request("GET", f"/v1/reports?since={int(time.time()) + 100}", token=MAINTAINER)
        self.assertEqual(json.loads(data)["reports"], [])

    def test_packages_that_dont_pass_are_refused(self) -> None:
        crash_id = str(uuid.uuid4())
        bad = io.BytesIO()
        with zipfile.ZipFile(bad, "w") as archive:
            archive.writestr("report.json", json.dumps({"schema": "eu07.crash/1", "crash_id": crash_id}))
            archive.writestr("../escape.txt", "x")
        cases = {
            "not a uuid": ("/v1/reports/not-an-id", package(crash_id)),
            "not a zip": (f"/v1/reports/{crash_id}", b"plain bytes"),
            "another crash": (f"/v1/reports/{crash_id}", package(str(uuid.uuid4()))),
            "no minidump": (f"/v1/reports/{crash_id}", package(crash_id, dump=b"ELF\x00")),
            "foreign entry": (f"/v1/reports/{crash_id}", bad.getvalue()),
            "too large": (f"/v1/reports/{crash_id}", package(crash_id, dump=b"MDMP" + bytes(128 * 1024))),
        }
        for name, (path, body) in cases.items():
            with self.subTest(name):
                status, _ = self.request("PUT", path, body)
                self.assertIn(status, (400, 413))
        self.assertEqual(list((self.root / "reports").rglob("*.zip")), [])

    def test_uploads_are_limited_per_installation_and_per_address(self) -> None:
        statuses = [self.request("PUT", f"/v1/reports/{crash}", package(crash, short_id="x"))[0]
                    for crash in (str(uuid.uuid4()) for _ in range(4))]
        self.assertEqual(statuses, [201, 201, 201, 429])
        statuses = [self.request("PUT", f"/v1/reports/{crash}", package(crash, install=f"other-{index}"))[0]
                    for index, crash in enumerate(str(uuid.uuid4()) for _ in range(2))]
        self.assertEqual(statuses, [201, 429], "five an hour from one address")

    def test_uploads_are_limited_in_all(self) -> None:
        self.service_config.behind_proxy = True
        self.service_config.limits.total_per_hour = 2
        statuses = [self.request("PUT", f"/v1/reports/{crash}", package(crash, install=f"install-{index}"),
                                 headers={"X-Forwarded-For": f"192.0.2.{index}"})[0]
                    for index, crash in enumerate(str(uuid.uuid4()) for _ in range(3))]
        self.assertEqual(statuses, [201, 201, 429], "each from an address and an install of its own")

    def test_a_nearly_full_disk_takes_no_reports(self) -> None:
        self.service_config.limits.min_free_disk = 1 << 62
        crash = str(uuid.uuid4())
        self.assertEqual(self.request("PUT", f"/v1/reports/{crash}", package(crash))[0], 507)
        self.assertEqual(list((self.root / "reports").rglob("*.zip")), [])

    def test_a_forwarded_address_counts_only_behind_a_declared_proxy(self) -> None:
        def upload(index: int, forwarded: str) -> int:
            crash = str(uuid.uuid4())
            return self.request("PUT", f"/v1/reports/{crash}", package(crash, install=f"install-{index}"),
                                headers={"X-Forwarded-For": forwarded})[0]

        # with no proxy declared, a client changing the header each time is still one address: five an hour
        self.assertEqual([upload(index, f"203.0.113.{index}") for index in range(6)], [201] * 5 + [429])
        # behind a declared proxy the address is the one the proxy added, the last: what the client sent before it is
        # the client's own word
        self.service_config.behind_proxy = True
        self.assertEqual(upload(10, "198.51.100.7"), 201)
        self.assertEqual([upload(20 + index, f"203.0.113.{index}, 198.51.100.8") for index in range(6)], [201] * 5 + [429])

    def test_the_symbol_store_takes_files_from_ci_and_gives_them_to_anyone(self) -> None:
        path = "eu07.pdb/0123456789ABCDEF0123456789ABCDEF1/eu07.sym"
        self.assertEqual(self.request("PUT", f"/v1/symbols/{path}", b"MODULE windows x86_64")[0], 401)
        self.assertEqual(self.request("HEAD", f"/v1/symbols/{path}", token=CI)[0], 404)
        self.assertEqual(self.request("PUT", f"/v1/symbols/{path}", b"MODULE windows x86_64", token=CI)[0], 201)
        self.assertEqual(self.request("HEAD", f"/v1/symbols/{path}", token=CI)[0], 200)
        status, data = self.request("GET", f"/symbols/{path}")
        self.assertEqual((status, data), (200, b"MODULE windows x86_64"))
        status, _ = self.request("GET", f"/symbols/{path.replace('ABCDEF1', 'abcdef1')}")
        self.assertEqual(status, 200, "the id in either case")
        for wrong in ("../../etc/passwd", "eu07.pdb/../../x", "a/b", "eu07.pdb/xyz/eu07.sym",
                      "../0123ABCD/eu07.sym", "./0123ABCD/eu07.sym", "eu07.pdb/0123ABCD/..", "eu07.pdb/0123ABCD/."):
            with self.subTest(wrong):
                self.assertIn(self.request("PUT", f"/v1/symbols/{wrong}", b"x", token=CI)[0], (400, 404))
        # nor read out of the symbols, by a name of their form
        outside = self.store.root / "0123ABCD" / "eu07.sym"
        outside.parent.mkdir(parents=True, exist_ok=True)
        outside.write_bytes(b"not a symbol file")
        self.assertEqual(self.request("GET", "/symbols/../0123ABCD/eu07.sym")[0], 404)
        self.assertEqual(self.request("PUT", "/v1/builds/run-1.json", b"{}", token=CI)[0], 201)
        self.assertEqual(self.request("GET", "/builds/run-1.json"), (200, b"{}"))

    def test_the_retention_removes_old_reports_with_their_short_ids(self) -> None:
        crash_id = str(uuid.uuid4())
        self.request("PUT", f"/v1/reports/{crash_id}", package(crash_id))
        note = next((self.root / "reports").rglob("*.json"))
        data = json.loads(note.read_text())
        data["received_unix"] -= 100 * 86400
        note.write_text(json.dumps(data))
        self.assertEqual(self.store.remove_older_than(90), 1)
        self.assertEqual(self.request("GET", "/v1/reports/MSZ-ABCDE-FGHJK", token=MAINTAINER)[0], 404)

    def test_packages_unpacking_large_or_damaged_are_refused(self) -> None:
        # small packed: report.json past its own limit is refused before it is read whole, a damaged deflate stream with a 400
        crash_id = str(uuid.uuid4())
        cases = {
            "large report.json": package(crash_id, extra={"padding": " " * (2 * 1024 * 1024)}, compression=zipfile.ZIP_DEFLATED),
            "damaged entry": damaged(package(crash_id, compression=zipfile.ZIP_DEFLATED)),
        }
        for name, body in cases.items():
            with self.subTest(name):
                self.assertLess(len(body), 64 * 1024)
                self.assertEqual(self.request("PUT", f"/v1/reports/{crash_id}", body)[0], 400)

    def test_a_short_id_stays_with_the_first_report_naming_it(self) -> None:
        first = str(uuid.uuid4())
        second = str(uuid.uuid4())
        body = package(first)  # built once: the zip entries carry the time they were written
        self.assertEqual(self.request("PUT", f"/v1/reports/{first}", body)[0], 201)
        self.assertEqual(self.request("PUT", f"/v1/reports/{second}", package(second))[0], 201)
        status, data = self.request("GET", "/v1/reports/MSZ-ABCDE-FGHJK", token=MAINTAINER)
        self.assertEqual((status, data), (200, body))
        # the retention of the second report leaves the short id of the first
        note = next(path for path in (self.root / "reports").rglob("*.json") if path.stem == second)
        data = json.loads(note.read_text())
        data["received_unix"] -= 100 * 86400
        note.write_text(json.dumps(data))
        self.assertEqual(self.store.remove_older_than(90), 1)
        self.assertEqual(self.request("GET", "/v1/reports/MSZ-ABCDE-FGHJK", token=MAINTAINER)[0], 200)

    def test_the_retention_reads_no_path_a_short_id_names(self) -> None:
        # an older note may hold what the sender put in short_id: the retention doesn't open it as an index entry
        outside = self.root / "outside.txt"
        outside.write_bytes("zażółć".encode("utf-8"))
        crash_id = str(uuid.uuid4())
        self.assertEqual(self.request("PUT", f"/v1/reports/{crash_id}", package(crash_id, short_id="../outside.txt"))[0], 201)
        note = next((self.root / "reports").rglob("*.json"))
        data = json.loads(note.read_text())
        self.assertIsNone(data["short_id"])
        data["short_id"] = "../outside.txt"
        data["received_unix"] -= 100 * 86400
        note.write_text(json.dumps(data))
        self.assertEqual(self.store.remove_older_than(90), 1)
        self.assertTrue(outside.is_file())

    def test_a_part_file_gone_since_the_listing_doesnt_stop_the_retention(self) -> None:
        # an upload running beside the purge puts its .part in place between the listing and the look at it
        crash_id = str(uuid.uuid4())
        self.request("PUT", f"/v1/reports/{crash_id}", package(crash_id))
        month = next((self.root / "reports").iterdir())
        stale = month / "left.zip.part"
        stale.write_bytes(b"x")
        old = time.time() - 7200
        os.utime(stale, (old, old))
        glob = Path.glob

        def listing(folder: Path, pattern: str):
            if pattern == "*.part":
                return iter([folder / "gone.zip.part", *glob(folder, pattern)])
            return glob(folder, pattern)

        with mock.patch.object(Path, "glob", listing):
            self.assertEqual(self.store.remove_older_than(90), 0)
        self.assertFalse(stale.exists())

    def test_a_note_that_cant_be_read_is_passed_over(self) -> None:
        crash_id = str(uuid.uuid4())
        self.request("PUT", f"/v1/reports/{crash_id}", package(crash_id))
        month = next((self.root / "reports").iterdir())
        (month / f"{uuid.uuid4()}.json").write_text("{\"crash_id\": ")
        self.assertEqual(len(self.store.list_reports(0)), 1)
        self.assertEqual(self.store.remove_older_than(90), 0)

    def test_plain_http_is_not_spoken(self) -> None:
        connection = HTTPConnection("localhost", self.httpd.server_address[1], timeout=10)

        def plain_get() -> None:
            connection.request("GET", "/v1/health")
            connection.getresponse()

        with self.assertRaises((HTTPException, OSError)):
            plain_get()
        connection.close()

    def test_files_go_as_downloads_never_as_pages(self) -> None:
        self.request("PUT", "/v1/builds/run-2.json", b"<script>alert(1)</script>", token=CI)
        connection = HTTPSConnection("localhost", self.httpd.server_address[1], timeout=10, context=self.client_context)
        connection.request("GET", "/builds/run-2.json")
        response = connection.getresponse()
        response.read()
        self.assertEqual(response.getheader("Content-Type"), "application/octet-stream")
        self.assertEqual(response.getheader("Content-Disposition"), "attachment")
        self.assertEqual(response.getheader("X-Content-Type-Options"), "nosniff")
        connection.close()

    def test_health(self) -> None:
        status, data = self.request("GET", "/v1/health")
        self.assertEqual(status, 200)
        self.assertEqual(json.loads(data)["protocol"], "eu07.ingest/1")


if __name__ == "__main__":
    unittest.main()
