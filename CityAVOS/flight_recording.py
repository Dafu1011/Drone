"""Camera recording with a dedicated AirSim RPC connection per worker thread."""
import json
import threading
import time
from pathlib import Path


class FlightRecorder:
    def __init__(self, directory, fps=5, camera="1"):
        self.directory = Path(directory)
        self.fps = fps
        self.camera = camera
        self.stop_event = threading.Event()
        self.thread = None
        self.metadata = {"status": "disabled", "frames": 0, "fps": fps,
                         "camera": camera, "errors": []}

    def start(self):
        self.directory.mkdir(parents=True, exist_ok=True)
        self.metadata["status"] = "recording"
        self.thread = threading.Thread(target=self._record, daemon=True)
        self.thread.start()

    def _record(self):
        writer = None
        try:
            import airsim
            import cv2
            import numpy as np
            client = airsim.MultirotorClient(timeout_value=5)
            path = self.directory / "flight.mp4"
            started = time.monotonic()
            with (self.directory / "frames.jsonl").open("w", encoding="utf-8") as index:
                while not self.stop_event.is_set():
                    tick = time.monotonic()
                    response = client.simGetImages([
                        airsim.ImageRequest(self.camera, airsim.ImageType.Scene, False, False)
                    ])[0]
                    frame = np.frombuffer(response.image_data_uint8, dtype=np.uint8)
                    if response.width <= 0 or response.height <= 0:
                        raise RuntimeError("AirSim returned an empty camera frame")
                    frame = frame.reshape(response.height, response.width, 3)
                    if writer is None:
                        size = (response.width, response.height)
                        writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), self.fps, size)
                        if not writer.isOpened():
                            raise RuntimeError("MP4 codec could not open the video output")
                        self.metadata["path"] = str(path.resolve())
                    if (response.width, response.height) != size:
                        frame = cv2.resize(frame, size)
                    writer.write(frame)
                    index.write(json.dumps({"frame": self.metadata["frames"],
                                            "elapsed_s": time.monotonic() - started,
                                            "sim_timestamp": response.time_stamp}) + "\n")
                    index.flush()
                    self.metadata["frames"] += 1
                    self.stop_event.wait(max(0, 1 / self.fps - (time.monotonic() - tick)))
            self.metadata["status"] = "completed"
        except Exception as exc:
            self.metadata["status"] = "failed"
            self.metadata["errors"].append(str(exc))
            print(f"[Recording warning] {exc}")
        finally:
            if writer is not None:
                writer.release()
            self._save()

    def _save(self):
        (self.directory / "recording.json").write_text(
            json.dumps(self.metadata, ensure_ascii=False, indent=2), encoding="utf-8")

    def stop(self):
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join(timeout=7)
            if self.thread.is_alive():
                return dict(self.metadata, status="finalizing")
        return dict(self.metadata)
