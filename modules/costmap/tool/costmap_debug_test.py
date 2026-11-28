#!/usr/bin/env python3
import json
import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path


BINARY = sys.argv.pop()


class CostmapDebugTest(unittest.TestCase):
    def run_debug(self, mode, frames):
        return subprocess.run(
            [BINARY, mode], input=frames, text=True, capture_output=True, check=False
        )

    def test_static_frames_reset_and_odom_frames_accumulate(self):
        frames = "FRAME 100 0 0 0 1\n1.025 0.025 0.5\nFRAME 200 0 0 0 0\n"
        for mode, second_cost in (("static-sensor", 255), ("odom-base", 254)):
            with self.subTest(mode=mode):
                result = self.run_debug(mode, frames)
                self.assertEqual(result.returncode, 0, result.stderr)
                data = json.loads(result.stdout)
                self.assertEqual(data["mode"], mode)
                self.assertEqual(len(data["frames"]), 2)
                first, second = data["frames"]
                self.assertEqual(first["time_ns"], "100")
                self.assertEqual(first["point_count"], 1)
                self.assertEqual(len(first["points"]), 1)
                index = 100 * 200 + 120
                self.assertEqual(first["cost"][index], 254)
                self.assertTrue(first["observations"][index] & 2)
                neighbor = 101 * 200 + 120
                self.assertEqual(first["cost"][neighbor], 255)
                self.assertGreater(first["inflation"][neighbor], 0)
                self.assertEqual(second["cost"][index], second_cost)

    def test_rejects_bad_or_ambiguous_input(self):
        cases = [
            ("invalid", "FRAME 1 0 0 0 0\n"),
            ("static-sensor", "FRAME 1 1 0 0 0\n"),
            ("odom-base", "FRAME 1 0 0 0 1\n1 2\n"),
            ("odom-base", "FRAME 2 0 0 0 0\nFRAME 1 0 0 0 0\n"),
            ("odom-base", ""),
        ]
        for mode, frames in cases:
            with self.subTest(mode=mode, frames=frames):
                result = self.run_debug(mode, frames)
                self.assertNotEqual(result.returncode, 0)
                self.assertIn("costmap_debug:", result.stderr)

    def test_explicit_debug_config(self):
        result = subprocess.run(
            [
                BINARY,
                "static-sensor",
                "--min-height",
                "-0.5",
                "--inflation-radius",
                "0.3",
            ],
            input="FRAME 1 0 0 0 0\n",
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        data = json.loads(result.stdout)
        self.assertEqual(data["min_height"], -0.5)
        self.assertEqual(data["inflation_radius"], 0.3)
        invalid = subprocess.run(
            [BINARY, "static-sensor", "--inscribed-radius", "1"],
            input="",
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertNotEqual(invalid.returncode, 0)

    def test_sensor_origin_options(self):
        result = subprocess.run(
            [BINARY, "odom-base", "--sensor-x", "1.0", "--sensor-y", "0.0"],
            input="FRAME 1 0 0 0 1\n1.575 0.025 0.5\n",
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        data = json.loads(result.stdout)
        self.assertEqual(data["sensor_origin"], [1, 0])
        self.assertEqual(data["frames"][0]["cost"][100 * 200 + 131], 254)

    def test_existing_binary_pcd_adapter(self):
        header = (
            "VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\n"
            "TYPE F F F F\nCOUNT 1 1 1 1\nWIDTH 2\nHEIGHT 1\n"
            "POINTS 2\nDATA binary\n"
        )
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "1795659454.483363_0.pcd"
            path.write_bytes(
                header.encode()
                + struct.pack("<ffff", 1.025, 0.025, 0.5, 1)
                + struct.pack("<ffff", float("nan"), 0, 0, 0)
            )
            converter = Path(__file__).with_name("pcd_to_debug.py")
            result = subprocess.run(
                [sys.executable, str(converter), str(path)],
                text=True,
                capture_output=True,
                check=False,
            )
            self.assertEqual(result.returncode, 0, result.stderr)
            exported = self.run_debug("static-sensor", result.stdout)
            self.assertEqual(exported.returncode, 0, exported.stderr)
            frame = json.loads(exported.stdout)["frames"][0]
            self.assertEqual(frame["time_ns"], "1795659454483363000")
            self.assertEqual(frame["point_count"], 1)
            path.write_bytes(header.encode() + b"bad")
            invalid = subprocess.run(
                [sys.executable, str(converter), str(path)],
                text=True,
                capture_output=True,
                check=False,
            )
            self.assertNotEqual(invalid.returncode, 0)


if __name__ == "__main__":
    unittest.main()
