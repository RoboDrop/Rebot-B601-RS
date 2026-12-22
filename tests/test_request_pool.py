"""Stop and Release must answer whatever the other requests are doing."""
import json
import socket
import threading
import time
import unittest
import urllib.error
import urllib.request
from unittest.mock import patch

from rebot_planner import request_pool
from rebot_planner.hardware import Hardware
from rebot_planner.request_pool import RequestPool
from rebot_planner.server import Application, handler

WORKERS = 3


class RequestPoolTests(unittest.TestCase):
    def setUp(self):
        self.app = Application(Hardware())
        self.server = RequestPool(("127.0.0.1", 0), handler(self.app), workers=WORKERS)
        self.address = self.server.server_address
        threading.Thread(target=self.server.serve_forever, kwargs={"poll_interval": .02}, daemon=True).start()
        self.unblock = threading.Event()
        self.addCleanup(self.server.server_close)
        self.addCleanup(self.server.shutdown)
        self.addCleanup(self.unblock.set)

    def request(self, path, body=None):
        request = urllib.request.Request(
            f"http://127.0.0.1:{self.address[1]}{path}",
            data=None if body is None else json.dumps(body).encode(),
            headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(request, timeout=5) as response:
                return response.status, json.load(response)
        except urllib.error.HTTPError as error:
            return error.code, json.load(error)

    def wait_for(self, condition):
        deadline = time.monotonic() + 5
        while not condition():
            self.assertLess(time.monotonic(), deadline, "timed out")
            time.sleep(.005)

    def block_every_worker(self):
        entered = []

        def stuck():
            entered.append(1)
            self.unblock.wait()
            return {}
        self.app.hardware.refresh = stuck
        for _ in range(WORKERS):
            threading.Thread(target=self.request, args=("/api/status",), daemon=True).start()
        self.wait_for(lambda: len(entered) == WORKERS)

    def test_stop_and_release_answer_while_every_worker_is_stuck(self):
        self.block_every_worker()
        self.assertEqual(self.request("/api/stop", {})[0], 200)
        self.assertTrue(self.app.hardware.abort.is_set())
        self.assertEqual(self.request("/api/release", {"confirm": "RELEASE SUPPORTED ARM"})[0], 200)
        # The reserved lane keeps the ordinary confirmation and origin checks.
        self.assertEqual(self.request("/api/release", {})[0], 400)

    def test_release_answers_while_a_stop_is_stuck_too(self):
        self.block_every_worker()
        entered = threading.Event()

        def stuck_stop():
            entered.set()
            self.unblock.wait()
            return {}
        with patch.object(self.app.hardware, "stop", stuck_stop), \
                patch.object(self.app.hardware, "release", return_value={"released": True}):
            threading.Thread(target=self.request, args=("/api/stop", {}), daemon=True).start()
            self.assertTrue(entered.wait(5))
            self.assertEqual(self.request("/api/release", {"confirm": "RELEASE SUPPORTED ARM"}),
                             (200, {"released": True}))

    def test_other_commands_are_refused_when_busy_and_never_run_later(self):
        self.block_every_worker()
        ran = []
        with patch.object(self.app, "post", side_effect=lambda path, data: ran.append(path) or {}):
            status, result = self.request("/api/execute", {"plan_id": "x"})
            self.assertEqual(status, 503)
            self.assertIn("busy", result["error"])
            self.unblock.set()
            self.wait_for(lambda: self.server.idle == WORKERS)
            time.sleep(.1)
            self.assertEqual(ran, [])
            self.assertEqual(self.request("/api/execute", {"plan_id": "x"})[0], 200)

    def test_silent_connections_release_their_threads(self):
        self.server.RequestHandlerClass.timeout = .2
        with patch.object(request_pool, "PEEK_TIMEOUT_S", .2):
            silent = [socket.create_connection(self.address) for _ in range(WORKERS + 3)]
            try:
                self.wait_for(lambda: self.server.idle < WORKERS)
                self.wait_for(lambda: self.server.idle == WORKERS)
                self.assertEqual(self.request("/api/status")[0], 200)
            finally:
                for connection in silent:
                    connection.close()

    def test_requests_never_create_threads(self):
        self.request("/api/status")
        with patch.object(threading.Thread, "start", side_effect=RuntimeError("can't start new thread")):
            for _ in range(50):
                self.assertEqual(self.request("/api/status")[0], 200)
            self.assertEqual(self.request("/api/stop", {})[0], 200)


if __name__ == "__main__":
    unittest.main()
