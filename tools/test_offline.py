"""Run from any directory. No hardware, ROS graph or server required."""
import base64
import json
import sys
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np
import yaml

from configure import ROOT, initialize

sys.path.insert(0, str(ROOT / "ur5e/src/websocket_client"))
from websocket_client.protocol import decode_action, encode_image


class OfflineTests(unittest.TestCase):
    def test_template_setup_is_non_destructive(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            folder = root / "ur5e/src/robot/config"
            folder.mkdir(parents=True)
            source = folder / "robot.example.yaml"
            target = folder / "robot.yaml"
            source.write_text("enabled: false\n")
            initialize(root)
            self.assertEqual(target.read_bytes(), source.read_bytes())
            target.write_text("local: true\n")
            initialize(root)
            self.assertEqual(target.read_text(), "local: true\n")

    def test_device_templates(self):
        for workspace, count in [("ur5e", 6), ("franka/ros2", 7)]:
            files = list((ROOT / workspace / "src").glob("*/config/gello_config.example.yaml"))
            self.assertEqual(len(files), 1)
            config = yaml.safe_load(files[0].read_text())
            self.assertEqual({v["namespace"] for v in config.values()}, {"left", "right"})
            for name, entry in config.items():
                self.assertEqual(entry["num_joints"], count)
                self.assertEqual(len(entry["joint_signs"]), count)
                self.assertEqual(entry["best_offsets"], [])
                if count == 7:
                    self.assertEqual(name, Path(entry["com_port"]).name)

    def test_rgb_jpeg(self):
        image = np.zeros((32, 32, 3), dtype=np.uint8)
        image[:, :, 0] = 255
        payload = np.frombuffer(base64.b64decode(encode_image(image)), dtype=np.uint8)
        bgr = cv2.imdecode(payload, cv2.IMREAD_COLOR)
        self.assertGreater(bgr[0, 0, 2], 245)
        self.assertLess(bgr[0, 0, 0], 10)

    def test_single_and_chunk(self):
        for shape in [(26,), (3, 26)]:
            values = np.arange(np.prod(shape)).reshape(shape)
            result, count = decode_action(json.dumps({"type": "action", "action": values.tolist()}))
            np.testing.assert_array_equal(result, values)
            self.assertEqual(count, values.size // 26)

    def test_invalid_payloads(self):
        for bad in ([], [1] * 25, [[0] * 7], [float("inf")] * 26, [[0] * 26, [float("nan")] * 26]):
            with self.assertRaises(ValueError):
                decode_action(json.dumps({"type": "action", "action": bad}))
        with self.assertRaises(RuntimeError):
            decode_action('{"type":"observation"}')


if __name__ == "__main__":
    unittest.main()
