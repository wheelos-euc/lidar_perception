#!/usr/bin/env python3
"""Export stateful Patchwork++ predictions and an offline inspection viewer."""

import argparse
import array
import base64
import hashlib
import json
import math
from pathlib import Path
import shutil
import struct
import subprocess
import sys

from run_dataset_evaluation import DEFAULT_DATASETS, ROOT, evaluator_binary, sequences


POSS_VALID = set(range(4, 18)) | {21, 22}
KITTI_VALID = {
    10, 11, 13, 15, 16, 18, 20, 30, 31, 32, 40, 44, 48, 49, 50, 51,
    60, 70, 71, 72, 80, 81, 252, 253, 254, 255, 256, 257, 258, 259,
}
KITTI_GROUND = {40, 44, 48, 49, 60}


def verify_counts(dataset, cloud, truth, predicted, metric, in_range=False):
    counts = dict.fromkeys(("tp", "fp", "fn", "tn"), 0)
    valid = POSS_VALID if dataset == "semantic_poss" else KITTI_VALID
    for i, ((x, y, _, _), (label,)) in enumerate(
        zip(struct.iter_unpack("<4f", cloud), struct.iter_unpack("<I", truth))
    ):
        label &= 0xFFFF
        if label not in valid:
            continue
        radius = math.hypot(x, y)
        if in_range and not 2.7 < radius <= 80.0:
            continue
        ground = label == 22 if dataset == "semantic_poss" else label in KITTI_GROUND
        predicted_ground = predicted[i] == 1
        key = ("tp" if ground else "fp") if predicted_ground else ("fn" if ground else "tn")
        counts[key] += 1
    for key, value in counts.items():
        if value != metric[key]:
            raise ValueError(f"{key} count mismatch: {value} != {metric[key]}")


def export_frame(dataset, scan, cloud, truth, record, output_dir, include_viewer=True):
    count = record["point_count"]
    if len(cloud) != count * 16 or len(truth) != count * 4:
        raise ValueError(f"input size changed for {scan}")
    predicted = array.array("I", [0]) * count
    if predicted.itemsize != 4:
        raise RuntimeError("uint32 array is not four bytes on this host")
    for index in record.pop("ground_indices"):
        if index < 0 or index >= count or predicted[index] != 0:
            raise ValueError(f"invalid or duplicate prediction index {index}")
        predicted[index] = 1
    verify_counts(dataset, cloud, truth, predicted, record["metrics"])
    verify_counts(
        dataset, cloud, truth, predicted, record["metrics_in_algorithm_range"], True
    )
    if sys.byteorder != "little":
        predicted.byteswap()
    prediction = predicted.tobytes()
    label_file = output_dir / "labels" / f"{scan.stem}.label"
    label_file.write_bytes(prediction)
    summary = {
        "frame": scan.stem,
        "point_count": count,
        "input_cloud_sha256": hashlib.sha256(cloud).hexdigest(),
        "input_label_sha256": hashlib.sha256(truth).hexdigest(),
        "prediction_sha256": hashlib.sha256(prediction).hexdigest(),
        "metrics": record["metrics"],
        "metrics_in_algorithm_range": record["metrics_in_algorithm_range"],
    }
    if include_viewer:
        record.update(summary)
        record.update({
            "dataset": dataset,
            "cloud_base64": base64.b64encode(cloud).decode("ascii"),
            "truth_base64": base64.b64encode(truth).decode("ascii"),
            "prediction_base64": base64.b64encode(prediction).decode("ascii"),
        })
        (output_dir / "data" / f"{scan.stem}.js").write_text(
            "window.FRAME_DATA=" + json.dumps(record, separators=(",", ":"), allow_nan=False)
            + ";\n", encoding="utf-8"
        )
    return summary


def run(args):
    dataset_root = args.dataset_root or DEFAULT_DATASETS[args.dataset]
    choices = dict(sequences(dataset_root))
    if args.sequence not in choices:
        raise ValueError(f"no labeled sequence {args.sequence} in {dataset_root}")
    scans = choices[args.sequence]
    positions = {scan.stem: i for i, (scan, _) in enumerate(scans)}
    start_frame = args.start_frame or scans[0][0].stem
    end_frame = args.end_frame or (args.start_frame or scans[-1][0].stem)
    if start_frame not in positions or end_frame not in positions:
        raise ValueError("start/end frame is not in the labeled sequence")
    first, last = positions[start_frame], positions[end_frame]
    if first > last:
        raise ValueError("start frame is after end frame")
    if not math.isfinite(args.sensor_height) or args.sensor_height <= 0:
        raise ValueError("sensor height must be finite and positive")
    binary = evaluator_binary()
    output = args.output_dir
    output.mkdir(parents=True, exist_ok=False)
    (output / "labels").mkdir()
    if not args.labels_only:
        (output / "data").mkdir()
        assets = Path(__file__).parent
        shutil.copyfile(assets / "dataset_viewer.html", output / "index.html")
        shutil.copyfile(assets / "dataset_viewer.js", output / "viewer.js")
    command = [
        "bash", str(ROOT / "docker/scripts/whl.sh"), "exec", "dev", "--",
        binary, "--stdin", "--dataset", args.dataset, "--sensor-height",
        str(args.sensor_height), "--prediction-stream",
    ]
    if args.curb_diagnostics:
        command.append("--curb-diagnostics")
    if args.radial_curb:
        command.append("--radial-curb")
    if args.improved:
        command.append("--improved")
    frames = []
    frame_summaries = []
    input_hash = hashlib.sha256()
    with (output / "container.log").open("wb") as log:
        process = subprocess.Popen(
            command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=log
        )
        try:
            for i, (scan, label) in enumerate(scans[:last + 1]):
                cloud = scan.read_bytes()
                truth = label.read_bytes()
                if len(cloud) % 16 or len(truth) != len(cloud) // 4:
                    raise ValueError(f"invalid point/label size for {scan}")
                count = len(cloud) // 16
                if count > 300000:
                    raise ValueError(f"point count exceeds evaluator limit: {scan}")
                header = f"FRAME {args.sequence} {scan.stem} {count}\n".encode()
                for chunk in (header, cloud, truth, b"\n"):
                    process.stdin.write(chunk)
                    input_hash.update(chunk)
                process.stdin.flush()
                while True:
                    line = process.stdout.readline()
                    if not line:
                        raise RuntimeError(
                            f"evaluator exited early; see {output / 'container.log'}"
                        )
                    if line.startswith(b"PREDICTION_JSON "):
                        break
                    log.write(line)
                record = json.loads(line.removeprefix(b"PREDICTION_JSON "))
                if record["sequence"] != args.sequence or record["frame"] != scan.stem:
                    raise ValueError("evaluator returned a mismatched frame")
                if i >= first:
                    frame_summaries.append(export_frame(
                        args.dataset, scan, cloud, truth, record, output,
                        include_viewer=not args.labels_only
                    ))
                    frames.append(scan.stem)
                if (i + 1) % 100 == 0:
                    print(f"processed {i + 1}/{last + 1} frames", file=sys.stderr)
            process.stdin.write(b"END\n")
            process.stdin.close()
            report = None
            for line in process.stdout:
                if line.startswith(b"PATCHWORK_EVAL_JSON "):
                    if report is not None:
                        raise ValueError("multiple evaluator reports")
                    report = json.loads(line.removeprefix(b"PATCHWORK_EVAL_JSON "))
                else:
                    log.write(line)
            if process.wait() != 0 or report is None:
                raise RuntimeError(f"evaluator failed; see {output / 'container.log'}")
        finally:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
    manifest = {
        "dataset": args.dataset,
        "dataset_root": str(dataset_root),
        "sequence": args.sequence,
        "frames": frames,
        "frame_summaries": frame_summaries,
        "replayed_from": scans[0][0].stem,
        "sensor_height_m": args.sensor_height,
        "curb_diagnostics": args.curb_diagnostics,
        "radial_curb": args.radial_curb or args.improved,
        "improved_pipeline": args.improved,
        "labels_only": args.labels_only,
        "evaluator_sha256": hashlib.sha256(Path(binary).read_bytes()).hexdigest(),
        "input_stream_sha256": input_hash.hexdigest(),
        "ground_label_encoding": (
            "uint32 little-endian: 0 Patchwork non-ground (including out-of-range "
            "and reflected-noise returns), 1 ground"
        ),
        "coverage": (
            "single-origin ray-band intersection proxy only; "
            "not coverage or vehicle safety FREE"
            if args.improved
            else "unavailable; no FREE or vehicle safety output"
        ),
    }
    (output / "manifest.json").write_text(
        json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    if not args.labels_only:
        (output / "manifest.js").write_text(
            "window.MANIFEST=" + json.dumps(manifest, separators=(",", ":")) + ";\n",
            encoding="utf-8",
        )
    (output / "replay_report.json").write_text(
        json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    print(output / ("manifest.json" if args.labels_only else "index.html"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", choices=tuple(DEFAULT_DATASETS), required=True)
    parser.add_argument("--dataset-root", type=Path)
    parser.add_argument("--sequence", required=True)
    parser.add_argument("--start-frame")
    parser.add_argument("--end-frame")
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--sensor-height", type=float, default=1.73)
    parser.add_argument("--curb-diagnostics", action="store_true")
    parser.add_argument("--radial-curb", action="store_true")
    parser.add_argument("--improved", action="store_true")
    parser.add_argument("--labels-only", action="store_true")
    try:
        run(parser.parse_args())
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
        parser.exit(1, f"export failed: {error}\n")


if __name__ == "__main__":
    main()
