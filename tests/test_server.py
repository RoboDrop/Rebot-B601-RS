import json
import threading
import unittest
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer
from rebot_planner.hardware import Hardware
from rebot_planner.server import Application, handler


class ServerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = Application(Hardware())
        cls.server = ThreadingHTTPServer(("127.0.0.1", 0), handler(cls.app))
        cls.thread = threading.Thread(target=cls.server.serve_forever, daemon=True)
        cls.thread.start()
        cls.url = f"http://127.0.0.1:{cls.server.server_port}"

    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown()
        cls.server.server_close()
        cls.thread.join()

    def post(
        self, path, body, origin="http://127.0.0.1:8776", content="application/json"
    ):
        req = urllib.request.Request(
            self.url + path,
            data=json.dumps(body).encode(),
            headers={
                "Origin": origin,
                "Host": "127.0.0.1:8776",
                "Content-Type": content,
            },
        )
        try:
            with urllib.request.urlopen(req) as r:
                return r.status, json.load(r)
        except urllib.error.HTTPError as e:
            return e.code, json.load(e)

    def test_cross_origin_and_non_json_requests_rejected(self):
        self.assertEqual(
            self.post("/api/connect", {}, origin="https://example.com")[0], 403
        )
        self.assertEqual(self.post("/api/connect", {}, content="text/plain")[0], 415)
        self.assertIsNone(self.app.hardware.controller)

    def test_cannot_execute_client_invented_plan(self):
        status, result = self.post(
            "/api/execute",
            {
                "plan_id": "invented",
                "confirm": "EXECUTE ON REBOT",
                "frames": [{"q": [0] * 7}],
            },
        )
        self.assertEqual(status, 400)
        self.assertIn("expired", result["error"])

    def test_confirmation_required_before_execution(self):
        status, result = self.post("/api/execute", {"plan_id": "anything"})
        self.assertEqual(status, 400)
        self.assertIn("Confirm", result["error"])

    def test_default_connection_does_not_open_bus(self):
        status, result = self.post("/api/connect", {})
        self.assertEqual(status, 400)
        self.assertIn("--hardware", result["error"])
        self.assertIsNone(self.app.hardware.controller)

    def test_stop_is_available_without_planner_lock(self):
        with self.app.planning_lock:
            self.assertEqual(self.post("/api/stop", {})[0], 200)
        self.assertTrue(self.app.hardware.abort.is_set())

    def test_trace_export_is_read_only_and_available_without_connection(self):
        with urllib.request.urlopen(self.url + "/api/trace") as response:
            result = json.load(response)
        self.assertEqual(result["samples"], [])
        self.assertIsNone(self.app.hardware.controller)


    def test_removed_services_return_errors_without_hardware_access(self):
        for route in ("mission", "vision", "cameras", "grasp/start", "gripper/probe-plan"):
            self.assertEqual(self.post("/api/" + route, {})[0], 400)
            with self.assertRaises(urllib.error.HTTPError) as error:
                urllib.request.urlopen(self.url + "/api/" + route)
            self.assertEqual(error.exception.code, 404)
        self.assertIsNone(self.app.hardware.controller)

    def test_obsolete_control_options_cannot_silently_execute_a_normal_plan(self):
        self.app.plans["old-client"] = {"id": "old-client"}
        status, result = self.post("/api/execute", {
            "plan_id": "old-client", "confirm": "EXECUTE ON REBOT",
            "coordinated_control": {"profile": "removed"}})
        self.assertEqual(status, 400)
        self.assertIn("Unsupported", result["error"])
        self.assertIsNone(self.app.hardware.controller)

    def test_retained_ordinary_plan_reaches_driver_guard(self):
        self.app.plans['guard-test'] = {'id': 'guard-test', 'start': [0]*7}
        status, result = self.post('/api/execute', {
            'plan_id': 'guard-test', 'confirm': 'EXECUTE ON REBOT'})
        self.assertEqual(status, 400)
        self.assertIn('Physical execution is disabled', result['error'])
        self.assertIsNone(self.app.hardware.controller)


if __name__ == "__main__":
    unittest.main()
