#!/usr/bin/env python3
"""Regression checks for the dataset evaluator's synthetic pitch experiment."""

import hashlib
import json
import math
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest

from dataset_results_browser import make_handler, rate
from export_dataset_viewer import export_frame

EVALUATOR = sys.argv.pop()


def evaluate(degrees):
    points = [
        (3.125, 0.1, -1.73, 1.0),
        (4.25, 0.2, -1.7, 1.0),
        (5.5, 0.3, -1.71, 1.0),
        (6.75, -0.5, 0.7, 1.0),
    ]
    labels = [40, 40, 40, 10]
    stream = (
        f"FRAME 00 000000 {len(points)}\n".encode()
        + b"".join(struct.pack("<4f", *point) for point in points)
        + struct.pack("<4I", *labels)
        + b"\nEND\n"
    )
    process = subprocess.run(
        [
            EVALUATOR,
            "--stdin",
            "--dataset",
            "semantic_kitti",
            "--runtime-diagnostic",
            "--synthetic-gravity-tilt-degrees",
            str(degrees),
        ],
        input=stream,
        capture_output=True,
        check=True,
    )
    reports = [
        line.removeprefix("PATCHWORK_EVAL_JSON ")
        for line in process.stdout.decode().splitlines()
        if line.startswith("PATCHWORK_EVAL_JSON ")
    ]
    if len(reports) != 1:
        raise AssertionError(f"expected one evaluator report: {process.stdout!r}")
    return json.loads(reports[0])


class SyntheticPitchTest(unittest.TestCase):
    def test_identity_matches_both_partitions(self):
        aggregate = evaluate(0)["aggregate"]
        tilt = aggregate["synthetic_gravity_tilt"]
        self.assertEqual(tilt["frames"], 1)
        self.assertEqual(tilt["points"], 4)
        self.assertEqual(tilt["unaligned_partition_changes"], 0)
        self.assertEqual(tilt["aligned_partition_changes"], 0)
        self.assertEqual(tilt["round_trip_max_error_m"], 0.0)
        self.assertEqual(tilt["aligned_road_ground"], aggregate["ground_segmentation"])
        for stage in aggregate["pipeline_stage_ms"].values():
            self.assertEqual(stage["count"], 1)
            self.assertGreaterEqual(stage["mean"], 0.0)

    def test_nonzero_rotation_has_bounded_float_round_trip(self):
        for degrees in (-5, 5):
            with self.subTest(degrees=degrees):
                tilt = evaluate(degrees)["aggregate"]["synthetic_gravity_tilt"]
                self.assertEqual(tilt["points"], 4)
                self.assertTrue(math.isfinite(tilt["round_trip_max_error_m"]))
                self.assertLess(tilt["round_trip_max_error_m"], 2e-6)
                self.assertEqual(len(tilt["frame_samples"]), 1)


class LabelEvaluationTest(unittest.TestCase):
    def test_poss_labels_prediction_stream_and_range(self):
        points = [
            (1.0, 0.0, -1.73, 1.0),
            (4.0, 0.0, -1.73, 1.0),
            (5.0, 0.0, 1.0, 1.0),
            (80.0, 0.0, 1.0, 1.0),
            (81.0, 0.0, -1.73, 1.0),
            (6.0, 0.0, 1.0, 1.0),
        ]
        labels = [22, 22 | (17 << 16), 7, 7, 22, 20]
        stream = (
            f"FRAME 00 000000 {len(points)}\n".encode()
            + b"".join(struct.pack("<4f", *point) for point in points)
            + struct.pack("<6I", *labels)
            + b"\nEND\n"
        )
        process = subprocess.run(
            [EVALUATOR, "--stdin", "--dataset", "semantic_poss",
             "--prediction-stream"],
            input=stream, capture_output=True, check=True,
        )
        lines = process.stdout.decode().splitlines()
        prediction = json.loads(next(
            line.removeprefix("PREDICTION_JSON ")
            for line in lines if line.startswith("PREDICTION_JSON ")
        ))
        report = json.loads(next(
            line.removeprefix("PATCHWORK_EVAL_JSON ")
            for line in lines if line.startswith("PATCHWORK_EVAL_JSON ")
        ))
        predicted = set(prediction["ground_indices"])
        self.assertNotIn(0, predicted)
        self.assertNotIn(4, predicted)
        valid = [0, 1, 2, 3, 4]
        in_range = [1, 2, 3]
        truth = {0, 1, 4}
        for indices, key, sample_key in (
            (valid, "ground_segmentation", "metrics"),
            (in_range, "ground_segmentation_in_algorithm_range",
             "metrics_in_algorithm_range"),
        ):
            expected = {
                "tp": sum(i in predicted and i in truth for i in indices),
                "fp": sum(i in predicted and i not in truth for i in indices),
                "fn": sum(i not in predicted and i in truth for i in indices),
                "tn": sum(i not in predicted and i not in truth for i in indices),
            }
            for field, value in expected.items():
                self.assertEqual(report["aggregate"][key][field], value)
                self.assertEqual(prediction[sample_key][field], value)
        self.assertEqual(report["aggregate"]["ignored_or_unlabeled_points"], 1)
        self.assertEqual(report["aggregate"]["ignored_raw_labels"], {"20": 1})
        self.assertEqual(prediction["point_count"], len(points))

    def test_export_checks_and_preserves_binary_point_labels(self):
        points = [(1.0, 0.0, 0.0, 1.0), (4.0, 0.0, 0.0, 1.0),
                  (5.0, 0.0, 0.0, 1.0)]
        cloud = b"".join(struct.pack("<4f", *point) for point in points)
        truth = struct.pack("<3I", 22, 7 | (12 << 16), 20)
        record = {
            "point_count": 3,
            "ground_indices": [1],
            "metrics": {"tp": 0, "fp": 1, "fn": 1, "tn": 0},
            "metrics_in_algorithm_range": {"tp": 0, "fp": 1, "fn": 0, "tn": 0},
        }
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)
            (output / "labels").mkdir()
            (output / "data").mkdir()
            export_frame("semantic_poss", Path("000000.bin"), cloud, truth,
                         record, output)
            self.assertEqual((output / "labels/000000.label").read_bytes(),
                             struct.pack("<3I", 0, 1, 0))
            self.assertTrue((output / "data/000000.js").is_file())
            record["ground_indices"] = [1]
            summary = export_frame(
                "semantic_poss", Path("000001.bin"), cloud, truth, record,
                output, include_viewer=False
            )
            self.assertEqual((output / "labels/000001.label").read_bytes(),
                             struct.pack("<3I", 0, 1, 0))
            self.assertFalse((output / "data/000001.js").exists())
            self.assertEqual(summary["point_count"], 3)


class ImprovedAbEvaluationTest(unittest.TestCase):
    def test_ab_compare_demotes_isolated_roof_and_prevents_risk_miss(self):
        points = []
        labels = []
        # Flat surrounding ground across 3..14 m (label 22).
        for ring in range(18):
            r = 3.0 + 0.6 * ring
            for angle in range(72):
                theta = angle * 2.0 * math.pi / 72.0
                points.append((r * math.cos(theta), r * math.sin(theta), -1.73, 1.0))
                labels.append(22)
        # Isolated flat car roof at (8.2, 0.2, -0.35) with instance ID 9 (raw 7).
        for dx in (0.0, 0.15, 0.3):
            for dy in (-0.15, 0.0, 0.15):
                points.append((8.2 + dx, 0.1 + dy, -0.35, 1.0))
                labels.append(7 | (9 << 16))
        # Distant wall/ground points beyond the car to supply visibility rays
        # around non-occluded sectors.
        for angle in range(72):
            theta = angle * 2.0 * math.pi / 72.0
            points.append((18.0 * math.cos(theta), 18.0 * math.sin(theta), 0.2, 1.0))
            labels.append(15)

        stream = (
            f"FRAME 00 000000 {len(points)}\n".encode()
            + b"".join(struct.pack("<4f", *point) for point in points)
            + struct.pack(f"<{len(labels)}I", *labels)
            + b"\nEND\n"
        )
        process = subprocess.run(
            [EVALUATOR, "--stdin", "--dataset", "semantic_poss", "--ab-compare"],
            input=stream, capture_output=True, check=True,
        )
        report = json.loads(next(
            line.removeprefix("PATCHWORK_EVAL_JSON ")
            for line in process.stdout.decode().splitlines()
            if line.startswith("PATCHWORK_EVAL_JSON ")
        ))
        self.assertTrue(report["ab_compare_enabled"])
        arm_a = report["aggregate"]
        arm_b = report["ab_improved"]["aggregate"]
        self.assertEqual(arm_a["risk_observed_cells"], 0)
        self.assertEqual(arm_b["risk_observed_cells"], 0)
        self.assertEqual(arm_b["risk_constrained_candidate_cells"], 0)
        self.assertGreater(arm_b["ray_band_proxy_cells"], 0)
        self.assertEqual(arm_b["obstacle_instance_safety"]["car"]["total_instances"], 1)
        self.assertEqual(
            arm_b["obstacle_instance_safety"]["car"]["instances_missing_from_risk_grid"],
            0,
        )
        self.assertLessEqual(
            arm_b["ground_prediction_by_raw_label"]["7"]["predicted_ground"],
            arm_a["ground_prediction_by_raw_label"]["7"]["predicted_ground"],
        )


class ResultsBrowserTest(unittest.TestCase):
    def test_on_demand_frame_and_integrity(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / "dataset/sequences/01"
            for name in ("velodyne", "labels"):
                (source / name).mkdir(parents=True)
            labels = root / "predictions"
            (labels / "labels").mkdir(parents=True)
            cloud = struct.pack("<4f", 4, 0, -1.73, 1)
            truth = struct.pack("<I", 22)
            prediction = struct.pack("<I", 1)
            (source / "velodyne/000001.bin").write_bytes(cloud)
            (source / "labels/000001.label").write_bytes(truth)
            predicted_path = labels / "labels/000001.label"
            predicted_path.write_bytes(prediction)
            summary = {
                "frame": "000001", "point_count": 1,
                "input_cloud_sha256": hashlib.sha256(cloud).hexdigest(),
                "input_label_sha256": hashlib.sha256(truth).hexdigest(),
                "prediction_sha256": hashlib.sha256(prediction).hexdigest(),
                "metrics": {}, "metrics_in_algorithm_range": {},
            }
            manifest = {
                "dataset_root": str(root / "dataset"), "sequence": "01",
                "frames": ["000001"], "frame_summaries": [summary],
                "labels_only": True,
            }
            (labels / "manifest.json").write_text(json.dumps(manifest))
            sample = root / "sample"
            sample.mkdir()
            (sample / "manifest.json").write_text(
                json.dumps({"sequence": "03", "frames": ["000366"]})
            )
            (root / "catalog.json").write_text(json.dumps({
                "poss_manifests": {"01": str(labels / "manifest.json")},
                "kitti_viewer": str(sample),
            }))
            handler_class = make_handler(root)
            handler = handler_class.__new__(handler_class)
            body, _ = handler.content("/view/semantic_poss/01/data/000001.js")
            self.assertIn(b"window.FRAME_DATA=", body)
            self.assertEqual(handler.content("/view/semantic_poss/01/data/000002.js"),
                             (None, None))
            self.assertEqual(handler.content("/view/semantic_poss/01/data/../x"),
                             (None, None))
            predicted_path.write_bytes(struct.pack("<I", 0))
            with self.assertRaisesRegex(ValueError, "SHA256 mismatch"):
                handler.content("/view/semantic_poss/01/data/000001.js")
            self.assertIsNone(rate(0, 0))


if __name__ == "__main__":
    unittest.main()
