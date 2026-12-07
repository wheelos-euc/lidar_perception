#!/usr/bin/env python3
"""Index existing evaluation artifacts and serve their frames on localhost."""

import argparse
import base64
import csv
import hashlib
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import re
from urllib.parse import urlsplit


ASSETS = Path(__file__).parent
DEFAULT_TMP = Path("/mnt/synology/tmp")
POSS_LABELS = "patchwork_poss_labels_20261205"
POSS_REPORT = "patchwork_poss_range_audit_verified_20261205/report.json"
KITTI_REPORT = "patchwork_geometry_eval_v3_gravity_coverage_20261205/report.json"
KITTI_VIEWER = "patchwork_viewer_kitti_seq03_final_20261205"


def load_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def rate(numerator, denominator):
    return numerator / denominator if denominator else None


def prepare(source, output):
    poss_report = load_json(source / POSS_REPORT)["datasets"]["semantic_poss"]
    kitti_report = load_json(source / KITTI_REPORT)["datasets"]["semantic_kitti"]
    manifests = {}
    rows = []
    for path in sorted((source / POSS_LABELS).glob("*/manifest.json")):
        manifest = load_json(path)
        sequence = manifest["sequence"]
        if manifest["dataset"] != "semantic_poss" or not manifest["labels_only"]:
            raise ValueError(f"unexpected POSS manifest {path}")
        if manifest["frames"] != [f["frame"] for f in manifest["frame_summaries"]]:
            raise ValueError(f"frame list mismatch in {path}")
        manifests[sequence] = str(path.resolve())
        for frame in manifest["frame_summaries"]:
            m = frame["metrics_in_algorithm_range"]
            rows.append({
                "sequence": sequence, "frame": frame["frame"],
                "points": frame["point_count"],
                **{k: m[k] for k in ("tp", "fp", "fn", "tn")},
                "f1": rate(2 * m["tp"], 2 * m["tp"] + m["fp"] + m["fn"]),
                "fpr": rate(m["fp"], m["fp"] + m["tn"]),
                "fnr": rate(m["fn"], m["fn"] + m["tp"]),
            })
    if len(rows) != poss_report["aggregate"]["frames"]:
        raise ValueError("POSS manifests do not cover the full evaluation")
    for key in ("tp", "fp", "fn", "tn"):
        expected = poss_report["aggregate"]["ground_segmentation_in_algorithm_range"][key]
        if sum(row[key] for row in rows) != expected:
            raise ValueError(f"POSS frame sum does not match report: {key}")
    sample_dir = (source / KITTI_VIEWER).resolve()
    sample = load_json(sample_dir / "manifest.json")
    if sample["dataset"] != "semantic_kitti":
        raise ValueError("unexpected KITTI sample manifest")
    output.mkdir(parents=True, exist_ok=False)
    catalog = {"poss_manifests": manifests, "kitti_viewer": str(sample_dir)}
    (output / "catalog.json").write_text(json.dumps(catalog, indent=2) + "\n")
    with (output / "poss_frames.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    with (output / "kitti_polar_frames.csv").open("w", newline="", encoding="utf-8") as file:
        fields = ["sequence", "frame", "points", "oracle_rays", "polar_hits_on_oracle",
                  "polar_within_0_5m", "polar_farther_0_5m", "grid_hits_on_oracle",
                  "grid_within_0_5m", "grid_farther_0_5m"]
        writer = csv.DictWriter(file, fieldnames=fields, extrasaction="ignore")
        writer.writeheader()
        for sequence in kitti_report["sequences"].values():
            writer.writerows(sequence["comparison"]["frame_samples"])
    data = {
        "poss_frames": rows,
        "poss": poss_report["aggregate"],
        "kitti": kitti_report["aggregate"],
        "kitti_sample": {"sequence": sample["sequence"], "frames": sample["frames"]},
    }
    (output / "results.js").write_text(
        "window.RESULTS=" + json.dumps(data, separators=(",", ":"), allow_nan=False) + ";\n"
    )
    (output / "index.html").write_bytes((ASSETS / "dataset_results_index.html").read_bytes())
    (output / "README.txt").write_text(
        "Run from the repository root:\n"
        "python3 pkgs/lidar_perception/modules/lidar_traversability/tools/"
        f"dataset_results_browser.py serve --output-dir {output.resolve()}\n"
        "Open http://127.0.0.1:8765/ . Ctrl-C stops the read-only server.\n\n"
        "POSS has full per-frame ground predictions; KITTI has three sample frames only.\n"
        "poss_frames.csv is in the Patchwork++ range (2.7, 80] metres.\n"
        "kitti_polar_frames.csv contains ray-proxy comparisons, not ground FP/FN.\n"
        f"POSS report: {(source / POSS_REPORT).resolve()}\n"
        f"KITTI report: {(source / KITTI_REPORT).resolve()}\n"
        "Original reports, labels and datasets remain in their original locations.\n",
        encoding="utf-8",
    )
    print(output.resolve())


def checked_bytes(path, expected, size):
    data = path.read_bytes()
    if len(data) != size or hashlib.sha256(data).hexdigest() != expected:
        raise ValueError(f"file size or SHA256 mismatch: {path}")
    return data


def make_handler(output):
    catalog = load_json(output / "catalog.json")
    manifests = {seq: load_json(Path(path))
                 for seq, path in catalog["poss_manifests"].items()}
    summaries = {seq: {f["frame"]: f for f in m["frame_summaries"]}
                 for seq, m in manifests.items()}
    sample_dir = Path(catalog["kitti_viewer"])
    sample = load_json(sample_dir / "manifest.json")

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            route = urlsplit(self.path).path
            try:
                body, content_type = self.content(route)
            except (OSError, ValueError, KeyError) as error:
                self.send_error(500, str(error))
                return
            if body is None:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def content(self, route):
            if route in ("/", "/index.html", "/results.js"):
                name = "index.html" if route == "/" else route[1:]
                mime = (
                    "text/html; charset=utf-8"
                    if name.endswith(".html") else "application/javascript"
                )
                return (output / name).read_bytes(), mime
            match = re.fullmatch(
                r"/view/(semantic_poss|semantic_kitti)/([0-9]{2})/"
                r"(index\.html|viewer\.js|manifest\.js|data/[0-9]{6}\.js)", route
            )
            if not match:
                return None, None
            dataset, sequence, name = match.groups()
            if dataset == "semantic_poss":
                if sequence not in manifests:
                    return None, None
                manifest = manifests[sequence]
            else:
                if sequence != sample["sequence"]:
                    return None, None
                manifest = sample
            if name == "index.html":
                return (ASSETS / "dataset_viewer.html").read_bytes(), "text/html; charset=utf-8"
            if name == "viewer.js":
                return (ASSETS / "dataset_viewer.js").read_bytes(), "application/javascript"
            if name == "manifest.js":
                body = ("window.MANIFEST=" + json.dumps(manifest) + ";\n").encode()
                return body, "application/javascript"
            frame = name[5:-3]
            if frame not in manifest["frames"]:
                return None, None
            if dataset == "semantic_kitti":
                return (sample_dir / name).read_bytes(), "application/javascript"
            summary = summaries[sequence][frame]
            count = summary["point_count"]
            root = Path(manifest["dataset_root"]) / "sequences" / sequence
            label_dir = Path(catalog["poss_manifests"][sequence]).parent / "labels"
            cloud = checked_bytes(root / "velodyne" / f"{frame}.bin",
                                  summary["input_cloud_sha256"], count * 16)
            truth = checked_bytes(root / "labels" / f"{frame}.label",
                                  summary["input_label_sha256"], count * 4)
            pred = checked_bytes(label_dir / f"{frame}.label",
                                 summary["prediction_sha256"], count * 4)
            data = {
                **summary, "cloud_base64": base64.b64encode(cloud).decode(),
                "truth_base64": base64.b64encode(truth).decode(),
                "prediction_base64": base64.b64encode(pred).decode(),
                "grid": {"cells": []}, "polar_point_indices": [],
                "curb_candidates": [], "curb_lines": [],
            }
            body = ("window.FRAME_DATA=" + json.dumps(data) + ";\n").encode()
            return body, "application/javascript"

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    make = sub.add_parser("prepare")
    make.add_argument("--source", type=Path, default=DEFAULT_TMP)
    make.add_argument("--output-dir", type=Path, required=True)
    serve = sub.add_parser("serve")
    serve.add_argument("--output-dir", type=Path, required=True)
    serve.add_argument("--port", type=int, default=8765)
    args = parser.parse_args()
    if args.command == "prepare":
        prepare(args.source, args.output_dir)
    else:
        server = ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(args.output_dir))
        print(f"Open http://127.0.0.1:{server.server_port}/ (Ctrl-C to stop)", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            server.server_close()


if __name__ == "__main__":
    main()
