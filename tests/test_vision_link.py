"""Camera link and detector plug-ins, offline: real sockets on localhost, no camera.

The transport tests need only the standard library. The detector tests need OpenCV and
NumPy and are skipped without them (CI does not install them).
"""

import importlib.util
import socket
import time
import unittest
from pathlib import Path

import vision
from vision import protocol

CLIENT_PATH = Path(__file__).parents[1] / "tools" / "rslk_camera_client.py"
SPEC = importlib.util.spec_from_file_location("rslk_camera_client", CLIENT_PATH)
camera_client = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(camera_client)

TEST_PATH = Path(__file__).parents[1] / "tools" / "camera_link_test.py"
TEST_SPEC = importlib.util.spec_from_file_location("camera_link_test", TEST_PATH)
camera_link_test = importlib.util.module_from_spec(TEST_SPEC)
TEST_SPEC.loader.exec_module(camera_link_test)

try:
    import cv2
    import numpy as np
    HAVE_CV = hasattr(cv2, "aruco")
except ImportError:
    HAVE_CV = False


def wait_for(predicate, timeout=4.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.02)
    return False


class FakeSource:
    """Stands in for a camera: returns numbered payloads."""

    def __init__(self):
        self.count = 0

    def read_jpeg(self):
        self.count += 1
        return b"frame-%d" % self.count

    def close(self):
        pass


class ProtocolTests(unittest.TestCase):
    def test_client_and_laptop_agree_on_the_wire_format(self):
        self.assertEqual(camera_client.MAGIC, protocol.MAGIC)
        self.assertEqual(camera_client.VERSION, protocol.VERSION)
        self.assertEqual(camera_client.FORMAT_JPEG, protocol.FORMAT_JPEG)
        self.assertEqual(camera_client.HEADER.format, protocol.HEADER.format)
        self.assertEqual(camera_client.DEFAULT_PORT, protocol.DEFAULT_PORT)

    def test_round_trip(self):
        packed = protocol.pack_frame(7, 123.5, b"abc")
        header, payload = packed[:protocol.HEADER.size], packed[protocol.HEADER.size:]
        self.assertEqual(protocol.unpack_header(header), (protocol.FORMAT_JPEG, 7, 123.5, 3))
        self.assertEqual(payload, b"abc")

    def test_bad_magic_and_oversize_are_rejected(self):
        good = protocol.pack_frame(0, 0.0, b"x")[:protocol.HEADER.size]
        with self.assertRaises(protocol.ProtocolError):
            protocol.unpack_header(b"NOPE" + good[4:])
        huge = protocol.HEADER.pack(protocol.MAGIC, protocol.VERSION, protocol.FORMAT_JPEG,
                                    0, 0, 0.0, protocol.MAX_PAYLOAD + 1)
        with self.assertRaises(protocol.ProtocolError):
            protocol.unpack_header(huge)


class TransportTests(unittest.TestCase):
    def setUp(self):
        self.server = vision.FrameServer("127.0.0.1", 0).start()
        self.client = None

    def tearDown(self):
        if self.client is not None:
            self.client.close()
        self.server.close()

    def start_client(self, fps=200.0):
        self.client = camera_client.CameraClient(
            "127.0.0.1", self.server.port, FakeSource(), fps=fps).start()

    def test_frames_arrive_and_only_the_newest_is_kept(self):
        self.start_client()
        self.assertTrue(wait_for(lambda: self.server.stats()["frames"] >= 5), "no frames")
        first = self.server.latest()
        later = self.server.wait_next(first.index, timeout=2.0)
        self.assertIsNotNone(later)
        self.assertGreater(later.index, first.index)
        self.assertGreater(later.seq, first.seq)
        self.assertTrue(later.data.startswith(b"frame-"))
        self.assertTrue(self.server.stats()["connected"])

    def test_wait_next_times_out_without_a_camera(self):
        started = time.monotonic()
        self.assertIsNone(self.server.wait_next(0, timeout=0.2))
        self.assertLess(time.monotonic() - started, 1.5)

    def test_client_reconnects_after_the_laptop_drops_it(self):
        self.start_client()
        self.assertTrue(wait_for(lambda: self.server.stats()["frames"] >= 1), "no frames")
        self.server._client.close()
        self.assertTrue(wait_for(lambda: not self.server.stats()["connected"]), "still connected")
        before = self.server.stats()["frames"]
        self.assertTrue(wait_for(lambda: self.server.stats()["frames"] > before), "no reconnect")
        # The laptop-side index keeps counting; the Pi-side seq restarted.
        self.assertGreater(self.server.latest().index, before)

    def test_garbage_closes_the_connection_but_not_the_server(self):
        bad = socket.create_connection(("127.0.0.1", self.server.port), timeout=1.0)
        bad.sendall(b"GET / HTTP/1.1\r\n\r\n" + b"\0" * 32)
        self.assertTrue(wait_for(lambda: not self.server.stats()["connected"]), "not dropped")
        bad.close()
        self.start_client()
        self.assertTrue(wait_for(lambda: self.server.stats()["frames"] >= 1), "server is dead")


class JpegSource:
    """Stands in for a camera: payloads with JPEG start and end markers."""

    def read_jpeg(self):
        return b"\xff\xd8 not a real picture \xff\xd9"

    def close(self):
        pass


class LinkTestTests(unittest.TestCase):
    """The logic of tools/camera_link_test.py, without a Pi."""

    def setUp(self):
        # config={} and no detectors: the frames here are not decodable pictures.
        self.service = vision.VisionService("127.0.0.1", 0, [], config={}).start()
        self.client = None

    def tearDown(self):
        if self.client is not None:
            self.client.close()
        self.service.close()

    def test_a_running_stream_is_measured(self):
        self.client = camera_client.CameraClient(
            "127.0.0.1", self.service.port, JpegSource(), fps=50.0).start()
        report = camera_link_test.measure(self.service, seconds=0.6, connect_timeout=4.0)
        self.assertGreater(report["frames"], 5)
        self.assertGreater(report["fps"], 10.0)
        self.assertLess(abs(report["delay_ms"]), 1000.0)  # same clock on both ends
        self.assertEqual(report["last_jpeg"][:2], b"\xff\xd8")
        self.assertNotIn("a frame is not a complete JPEG", report["problems"])

    def test_no_camera_is_a_failure(self):
        report = camera_link_test.measure(self.service, seconds=0.2, connect_timeout=0.3)
        self.assertEqual(report["frames"], 0)
        self.assertEqual(report["problems"], ["no frame arrived"])

    def test_truncated_frames_are_reported(self):
        self.client = camera_client.CameraClient(
            "127.0.0.1", self.service.port, FakeSource(), fps=50.0).start()
        report = camera_link_test.measure(self.service, seconds=0.3, connect_timeout=4.0)
        self.assertIn("a frame is not a complete JPEG", report["problems"])

    def test_client_gives_up_when_there_is_no_laptop(self):
        free = socket.socket()
        free.bind(("127.0.0.1", 0))
        port = free.getsockname()[1]
        free.close()
        self.client = camera_client.CameraClient(
            "127.0.0.1", port, FakeSource(), give_up_after=0.2).start()
        self.assertTrue(wait_for(lambda: self.client.gave_up, timeout=8.0), "still retrying")


@unittest.skipUnless(HAVE_CV, "needs opencv-contrib-python and numpy")
class DetectorTests(unittest.TestCase):
    def tag_image(self, tag_id=3):
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        if hasattr(cv2.aruco, "generateImageMarker"):
            tag = cv2.aruco.generateImageMarker(dictionary, tag_id, 120)
        else:
            tag = cv2.aruco.drawMarker(dictionary, tag_id, 120)
        image = np.full((480, 640, 3), 255, np.uint8)
        image[100:220, 200:320] = tag[:, :, None]
        return image

    def test_aruco_is_discovered_and_finds_a_tag(self):
        from vision import pipeline

        self.assertIn("aruco", pipeline.discover())
        (detector,) = pipeline.load_detectors(["aruco"])
        frame = pipeline.Frame(self.tag_image(3))
        result = detector.process(frame)
        self.assertEqual([tag["id"] for tag in result["tags"]], [3])
        tag = result["tags"][0]
        self.assertAlmostEqual(tag["u_px"], 259.5, delta=1.5)
        self.assertAlmostEqual(tag["v_px"], 159.5, delta=1.5)
        self.assertAlmostEqual(tag["side_px"], 119.0, delta=2.0)
        self.assertIsNone(detector.process(pipeline.Frame(np.full((480, 640, 3), 255, np.uint8))))
        detector.annotate(frame.image.copy(), result)

    def test_unknown_detector_name_is_an_error(self):
        from vision import pipeline

        with self.assertRaises(ValueError):
            pipeline.load_detectors(["no_such_detector"])

    def test_a_failing_detector_does_not_stop_the_others(self):
        from vision import pipeline

        class Broken(pipeline.Detector):
            name, order = "broken", 1

            def process(self, frame):
                raise RuntimeError("boom")

        class ReadsEarlier(pipeline.Detector):
            name, order = "reads_earlier", 2

            def process(self, frame):
                return {"saw_broken": "broken" in frame.results, "width_px": frame.width}

        frame = pipeline.Frame(np.zeros((48, 64, 3), np.uint8))
        detections, errors, timing = pipeline.run_detectors([Broken(), ReadsEarlier()], frame)
        self.assertIsNone(detections["broken"])
        self.assertIn("boom", errors["broken"])
        self.assertEqual(detections["reads_earlier"], {"saw_broken": True, "width_px": 64})
        self.assertEqual(set(timing), {"broken", "reads_earlier"})

    def test_demo_scene_end_to_end(self):
        results = []
        service = vision.VisionService("127.0.0.1", 0, ["aruco"], config={},
                                       on_result=results.append).start()
        client = camera_client.CameraClient(
            "127.0.0.1", service.port, camera_client.DemoSource(640, 480, 80), fps=60.0).start()
        try:
            self.assertTrue(wait_for(lambda: len(results) >= 3), "no vision results")
            result = service.latest()
            self.assertEqual(result["type"], "vision")
            self.assertEqual((result["width_px"], result["height_px"]), (640, 480))
            self.assertEqual(result["errors"], {})
            self.assertEqual([t["id"] for t in service.detection("aruco")["tags"]], [7])
            index, jpeg = service.jpeg()
            self.assertGreater(index, 0)
            self.assertEqual(jpeg[:2], b"\xff\xd8")  # JPEG start marker
            self.assertEqual(service.status()["detectors"], ["aruco"])
        finally:
            client.close()
            service.close()


if __name__ == "__main__":
    unittest.main()
