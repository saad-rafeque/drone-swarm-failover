"""Publication boundaries for the local dashboard, using only inert test data."""
import http.client
import tempfile
import threading
import unittest
from http.server import ThreadingHTTPServer
from pathlib import Path
from unittest.mock import patch

from swarm_tools.gcs import server


class PublicationTests(unittest.TestCase):
    def test_only_published_documents_are_available(self):
        with tempfile.TemporaryDirectory() as directory:
            repo = Path(directory).resolve()
            docs = repo / "docs"
            docs.mkdir()
            note = repo / "notes.md"
            note.write_text("draft")
            (repo / "CHANGELOG.md").write_text("release")
            (docs / "draft.local.md").write_text("draft")
            with patch.object(server, "REPO", repo), patch.dict(server.SHARED, {"/docs/": docs}):
                self.assertEqual(server.shared_file("/docs/CHANGELOG.md"), repo / "CHANGELOG.md")
                self.assertIsNone(server.shared_file("/docs/notes.md"))
                self.assertIsNone(server.shared_file("/docs/draft.local.md"))

    def test_assets_and_response_boundaries(self):
        httpd = ThreadingHTTPServer(("127.0.0.1", 0), server.make_handler(None))
        self.addCleanup(httpd.server_close)
        thread = threading.Thread(target=httpd.serve_forever, daemon=True)
        thread.start()
        self.addCleanup(thread.join)
        self.addCleanup(httpd.shutdown)

        def request(method, path, headers=None, body=None):
            conn = http.client.HTTPConnection("127.0.0.1", httpd.server_port, timeout=5)
            try:
                conn.request(method, path, headers=headers or {}, body=body)
                response = conn.getresponse()
                response.read()
                return response.status, response.headers
            finally:
                conn.close()

        for path in server.STATIC_ASSETS:
            with self.subTest(path=path):
                status, headers = request("GET", path)
                self.assertEqual(status, 200)
                self.assertEqual(headers["X-Content-Type-Options"], "nosniff")
        self.assertEqual(request("GET", "/static/unpublished.txt")[0], 404)
        self.assertEqual(request("GET", "/", {"Host": "example.invalid"})[0], 403)
        self.assertEqual(request("POST", "/api/cmd", body="{}")[0], 415)
        self.assertEqual(request("POST", "/api/cmd", {"Content-Type": "application/json",
                         "Origin": "https://example.invalid"}, "{}")[0], 403)
        _, headers = request("GET", "/reports/replay/swarm_replay.html")
        self.assertEqual(headers["Content-Security-Policy"], "sandbox allow-scripts")
