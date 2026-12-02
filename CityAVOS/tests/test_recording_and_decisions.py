import ast
import contextlib
import io
import json
from pathlib import Path
import tempfile
import time
import types
import unittest
from unittest.mock import patch

import cv2
import numpy as np
from flight_recording import FlightRecorder


class RecordingTests(unittest.TestCase):
    def test_video_is_finalized_and_readable(self):
        frame = np.zeros((48, 64, 3), dtype=np.uint8)
        frame[:, :, 2] = 255
        response = types.SimpleNamespace(width=64, height=48,
            image_data_uint8=frame.tobytes(), time_stamp=123)
        client = types.SimpleNamespace(simGetImages=lambda requests: [response])
        with tempfile.TemporaryDirectory() as directory:
            with patch("airsim.MultirotorClient", return_value=client):
                recorder = FlightRecorder(directory, fps=20)
                recorder.start()
                deadline = time.monotonic() + 5
                while recorder.metadata["frames"] < 3 and time.monotonic() < deadline:
                    time.sleep(.05)
                result = recorder.stop()
            self.assertEqual(result["status"], "completed")
            self.assertGreaterEqual(result["frames"], 3)
            capture = cv2.VideoCapture(result["path"])
            try:
                ok, decoded = capture.read()
                self.assertTrue(ok)
                self.assertGreater(decoded[:, :, 2].mean(), 200)
            finally:
                capture.release()
            self.assertEqual(json.loads(Path(directory, "recording.json").read_text())["status"], "completed")

    def test_camera_failure_is_reported(self):
        with tempfile.TemporaryDirectory() as directory:
            with patch("airsim.MultirotorClient", side_effect=RuntimeError("offline")):
                recorder = FlightRecorder(directory)
                recorder.start()
                result = recorder.stop()
            self.assertEqual(result["status"], "failed")
            self.assertIn("offline", result["errors"])


class DecisionTests(unittest.TestCase):
    def run_decision(self, callback):
        tree = ast.parse(Path("CityAVOS_tools.py").read_text(encoding="utf-8"))
        function = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "get_action_from_llm")
        namespace = {"time": types.SimpleNamespace(perf_counter=time.perf_counter, sleep=lambda _: None),
            "build_navigation_history_hint": lambda **kwargs: ("", None),
            "chat_with_llm_images": callback,
            "action_set": ["Go Up", "Go Down", "Turn Left", "Turn Right", "Go Forward", "Go Left", "Go Right", "Stop"]}
        exec(compile(ast.Module(body=[function], type_ignores=[]), "decision", "exec"), namespace)
        audit = []
        with contextlib.redirect_stdout(io.StringIO()):
            action = namespace["get_action_from_llm"](None, None, "target", "target.png", "rgb.png", 0,
                valid_actions=["Go Forward"], decision_audit=audit)
        return action, audit

    def test_valid_response(self):
        action, audit = self.run_decision(lambda *args: "Go Forward.")
        self.assertEqual(action, 4)
        self.assertTrue(audit[0]["allowed"])

    def test_invalid_response_and_api_failure_are_audited(self):
        def offline(*args):
            raise RuntimeError("offline")
        for callback in [lambda *args: "invalid response", offline]:
            action, audit = self.run_decision(callback)
            self.assertEqual(action, 7)
            self.assertEqual(len(audit), 4)
            self.assertEqual(audit[-1]["outcome"], "llm_action_failed")


if __name__ == "__main__":
    unittest.main()
