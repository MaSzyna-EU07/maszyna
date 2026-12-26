"""Sending the symbols (upload_symbols.py): what is tried again, and when it gives up."""

from __future__ import annotations

import contextlib
import http.client
import io
import os
import sys
import unittest
import urllib.error
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import upload_symbols  # noqa: E402
from working_folder import working_folder  # noqa: E402

ENVIRONMENT = {"EU07_SYMBOL_SERVER": "https://crash.example", "EU07_SYMBOL_TOKEN": "token"}


class Answer:
    def __init__(self, status: int) -> None:
        self.status = status

    def __enter__(self) -> "Answer":
        return self

    def __exit__(self, *_: object) -> None:
        """Nothing to close."""


def refused(status: int) -> urllib.error.HTTPError:
    return urllib.error.HTTPError("https://crash.example", status, "refused", http.client.HTTPMessage(), io.BytesIO())


class UploadTest(unittest.TestCase):
    def run_with(self, answers: list, files: int = 1) -> tuple[int, list[str], str]:
        """Sends a store of so many files to a server answering so; the exit code, the requests and what was printed."""
        sent = []

        def urlopen(message, timeout):  # noqa: ANN001, ARG001
            sent.append(f"{message.get_method()} {message.full_url}")
            answer = answers[len(sent) - 1]
            if isinstance(answer, Exception):
                raise answer
            return Answer(answer)

        output = io.StringIO()
        with working_folder() as folder:
            (folder / "store/symbols").mkdir(parents=True)
            for number in range(files):
                (folder / f"store/symbols/{number}.sym").write_text("MODULE")
            with (mock.patch.dict(os.environ, ENVIRONMENT), mock.patch.object(upload_symbols.time, "sleep"),
                  mock.patch.object(upload_symbols.urllib.request, "urlopen", urlopen), contextlib.redirect_stderr(output)):
                code = upload_symbols.main(["store"])
        return code, sent, output.getvalue()

    def test_a_file_the_server_has_isnt_sent(self) -> None:
        code, sent, _ = self.run_with([200])
        self.assertEqual((code, sent), (0, ["HEAD https://crash.example/v1/symbols/0.sym"]))

    def test_a_broken_connection_is_tried_again(self) -> None:
        for error in (urllib.error.URLError("no route"), TimeoutError("timed out"), ConnectionResetError("reset"),
                      http.client.RemoteDisconnected("closed"), http.client.BadStatusLine("?")):
            with self.subTest(error=error):
                code, sent, _ = self.run_with([error, error, 201])
                self.assertEqual((code, len(sent)), (0, 3))

    def test_a_refused_file_fails_and_the_next_one_is_sent(self) -> None:
        code, sent, output = self.run_with([refused(404), refused(500), refused(500), refused(500), refused(404), 201], files=2)
        self.assertEqual((code, len(sent)), (1, 6))
        self.assertIn("not sent: symbols/0.sym\n", output)

    def test_a_server_which_doesnt_answer_ends_it(self) -> None:
        code, sent, output = self.run_with([urllib.error.URLError("no route")] * 4, files=3)
        self.assertEqual((code, len(sent)), (1, 4))
        self.assertIn("2 files after this one not tried", output)


if __name__ == "__main__":
    unittest.main()
