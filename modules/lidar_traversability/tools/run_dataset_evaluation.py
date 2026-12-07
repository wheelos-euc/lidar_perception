#!/usr/bin/env python3
"""Stream labeled SemanticKITTI/POSS scans into the managed dev evaluator."""

import argparse
import datetime as dt
import hashlib
import json
import math
import os
import platform
from pathlib import Path
import subprocess
import sys
import time


ROOT = Path(__file__).resolve().parents[5]
DEFAULT_DATASETS = {
    "semantic_kitti": Path("/mnt/synology/dataset/semantickitti/dataset"),
    "semantic_poss": Path("/mnt/synology/dataset/SemanticPOSS/dataset"),
}
EVALUATOR_TARGET = (
    "modules/lidar_traversability/patchwork_dataset_evaluator"
)
PACKAGE = ROOT / "pkgs/lidar_perception"
COMPARISON_SOURCES = (
    "MODULE.bazel",
)


def evaluator_binary():
    command = [
        "bash",
        str(ROOT / "docker/scripts/whl.sh"),
        "exec",
        "dev",
        "--",
        "bash",
        "-lc",
        "cd /apollo/pkgs/lidar_perception && "
        "bazelisk info --config=dev -c opt bazel-bin",
    ]
    result = subprocess.run(command, capture_output=True, text=True)
    if result.returncode:
        raise RuntimeError(
            "cannot locate the built evaluator; build "
            "//modules/lidar_traversability:patchwork_dataset_evaluator "
            f"in the dev container first:\n{result.stderr}"
        )
    output_roots = [
        Path(line.strip())
        for line in result.stdout.splitlines()
        if line.strip().endswith("/bazel-out/k8-opt/bin")
    ]
    if len(output_roots) != 1:
        raise RuntimeError(
            "could not identify the optimized evaluator output path from "
            f"managed Bazel output:\n{result.stdout}"
        )
    binary = output_roots[0] / EVALUATOR_TARGET
    if not binary.is_file():
        raise RuntimeError(
            f"evaluator binary is missing: {binary}; build its Bazel target first"
        )
    return str(binary)


def sequences(dataset_root):
    root = dataset_root / "sequences"
    if not root.is_dir():
        raise ValueError(f"missing sequences directory: {root}")
    found = []
    for sequence in sorted(path for path in root.iterdir() if path.is_dir()):
        clouds = sequence / "velodyne"
        labels = sequence / "labels"
        if not clouds.is_dir() or not labels.is_dir():
            continue
        scans = sorted(clouds.glob("*.bin"))
        matched = []
        missing_labels = []
        for scan in scans:
            label = labels / f"{scan.stem}.label"
            if label.is_file():
                matched.append((scan, label))
            else:
                missing_labels.append(scan.name)
        if scans and len(missing_labels) == len(scans):
            continue
        if missing_labels:
            raise ValueError(
                f"{sequence} has {len(missing_labels)} scans without labels; "
                f"first missing scan: {missing_labels[0]}"
            )
        if matched:
            found.append((sequence.name, matched))
    if not found:
        raise ValueError(f"no labeled sequences found under {root}")
    return found


def write_frame(stream, sequence, scan, label):
    cloud_size = scan.stat().st_size
    label_size = label.stat().st_size
    if cloud_size % 16 != 0 or label_size % 4 != 0:
        raise ValueError(f"invalid XYZI/label byte alignment for {scan}")
    point_count = cloud_size // 16
    if point_count != label_size // 4:
        raise ValueError(f"point/label count mismatch for {scan}")
    if point_count > 300000:
        raise ValueError(f"point count exceeds evaluator bound: {scan}")
    stream.write(f"FRAME {sequence} {scan.stem} {point_count}\n".encode())
    with scan.open("rb") as source:
        while chunk := source.read(1024 * 1024):
            stream.write(chunk)
    with label.open("rb") as source:
        while chunk := source.read(1024 * 1024):
            stream.write(chunk)
    stream.write(b"\n")
    return point_count


def run_dataset(name, dataset_root, sensor_height, output_dir, frames_per_sequence,
                curb_diagnostics, runtime_diagnostic,
                synthetic_gravity_tilt_degrees,
                improved=False, radial_curb=False, ab_compare=False):
    selected = sequences(dataset_root)
    if frames_per_sequence is not None:
        selected = [(sequence, scans[:frames_per_sequence])
                    for sequence, scans in selected]
    binary = evaluator_binary()
    command = [
        "bash",
        str(ROOT / "docker/scripts/whl.sh"),
        "exec",
        "dev",
        "--",
        binary,
        "--stdin",
        "--dataset",
        name,
        "--sensor-height",
        str(sensor_height),
    ]
    if curb_diagnostics:
        command.append("--curb-diagnostics")
    if radial_curb:
        command.append("--radial-curb")
    if improved:
        command.append("--improved")
    if ab_compare:
        command.append("--ab-compare")
    if runtime_diagnostic:
        command.append("--runtime-diagnostic")
    if synthetic_gravity_tilt_degrees is not None:
        command.extend([
            "--synthetic-gravity-tilt-degrees",
            str(synthetic_gravity_tilt_degrees),
        ])
    log_path = output_dir / f"{name}.container.log"
    started = time.monotonic()
    process = subprocess.Popen(
        command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
        stderr=subprocess.PIPE
    )
    frame_count = 0
    point_count = 0
    stream_error = None
    try:
        for sequence, scans in selected:
            print(
                f"[{name}] streaming sequence {sequence} ({len(scans)} frames)",
                file=sys.stderr,
                flush=True,
            )
            for scan, label in scans:
                point_count += write_frame(
                    process.stdin, sequence, scan, label
                )
                frame_count += 1
                if frame_count % 500 == 0:
                    print(
                        f"[{name}] streamed {frame_count} frames",
                        file=sys.stderr,
                        flush=True,
                    )
        process.stdin.write(b"END\n")
    except (BrokenPipeError, OSError, ValueError) as error:
        stream_error = str(error)
    finally:
        process.stdin.close()
    stdout = process.stdout.read().decode(errors="replace")
    stderr = process.stderr.read().decode(errors="replace")
    return_code = process.wait()
    elapsed_seconds = time.monotonic() - started
    log_path.write_text(
        "COMMAND " + " ".join(command) + "\n"
        + "EXIT " + str(return_code) + "\n"
        + "--- stdout ---\n" + stdout
        + "\n--- stderr ---\n" + stderr
        + ("\nSTREAM_ERROR " + stream_error if stream_error else ""),
        encoding="utf-8",
    )
    if stream_error or return_code != 0:
        raise RuntimeError(
            f"{name} evaluation process failed; see {log_path}: "
            f"{stream_error or return_code}"
        )
    payloads = [
        line.removeprefix("PATCHWORK_EVAL_JSON ")
        for line in stdout.splitlines()
        if line.startswith("PATCHWORK_EVAL_JSON ")
    ]
    if len(payloads) != 1:
        raise RuntimeError(
            f"expected one evaluator report in {log_path}, found {len(payloads)}"
        )
    report = json.loads(payloads[0])
    if report["aggregate"]["frames"] != frame_count:
        raise RuntimeError(
            f"processed frame count mismatch: streamed {frame_count}, "
            f"evaluated {report['aggregate']['frames']}"
        )
    report["execution"] = {
        "dataset_root": str(dataset_root),
        "sequence_count": len(selected),
        "streamed_frames": frame_count,
        "streamed_points": point_count,
        "host_stream_and_container_elapsed_seconds": elapsed_seconds,
        "host_stream_rate_frames_per_second": frame_count / elapsed_seconds,
        "container_log": str(log_path),
        "evaluator_sha256": hashlib.sha256(Path(binary).read_bytes()).hexdigest(),
        "frames_per_sequence_limit": frames_per_sequence,
        "selected_frames": {
            sequence: [scan.stem for scan, _ in scans]
            for sequence, scans in selected
        },
    }
    return report


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--dataset", choices=("semantic_kitti", "semantic_poss", "both"),
        default="both"
    )
    parser.add_argument("--semantic-kitti-root", type=Path,
                        default=DEFAULT_DATASETS["semantic_kitti"])
    parser.add_argument("--semantic-poss-root", type=Path,
                        default=DEFAULT_DATASETS["semantic_poss"])
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument("--sensor-height", type=float, default=1.73)
    parser.add_argument("--frames-per-sequence", type=int)
    parser.add_argument("--curb-diagnostics", action="store_true")
    parser.add_argument("--radial-curb", action="store_true")
    parser.add_argument("--improved", action="store_true")
    parser.add_argument("--ab-compare", action="store_true")
    parser.add_argument("--runtime-diagnostic", action="store_true")
    parser.add_argument("--synthetic-gravity-tilt-degrees", type=float)
    args = parser.parse_args()
    if args.ab_compare and args.improved:
        parser.error("--ab-compare cannot be combined with --improved")
    if not math.isfinite(args.sensor_height) or args.sensor_height <= 0:
        parser.error("--sensor-height must be finite and positive")
    if args.frames_per_sequence is not None and args.frames_per_sequence <= 0:
        parser.error("--frames-per-sequence must be positive")
    if args.synthetic_gravity_tilt_degrees is not None and (
        not args.runtime_diagnostic
        or not math.isfinite(args.synthetic_gravity_tilt_degrees)
        or abs(args.synthetic_gravity_tilt_degrees) >= 180
    ):
        parser.error(
            "--synthetic-gravity-tilt-degrees requires --runtime-diagnostic "
            "and finite degrees strictly between -180 and 180"
        )

    timestamp = dt.datetime.now(dt.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    output_dir = args.output_dir or Path("/mnt/synology/tmp") / (
        f"patchwork_geometry_eval_{timestamp}"
    )
    output_dir.mkdir(parents=True, exist_ok=False)
    selected = (
        ["semantic_kitti", "semantic_poss"]
        if args.dataset == "both"
        else [args.dataset]
    )
    roots = {
        "semantic_kitti": args.semantic_kitti_root,
        "semantic_poss": args.semantic_poss_root,
    }
    report = {
        "schema": "PATCHWORK_GEOMETRY_EVAL_BUNDLE_V4",
        "created_utc": timestamp,
        "code_revision": subprocess.run(
            ["git", "-C", str(ROOT), "rev-parse", "HEAD"],
            check=True, capture_output=True, text=True
        ).stdout.strip(),
        "worktree_status": subprocess.run(
            ["git", "-C", str(ROOT), "status", "--short"],
            check=True, capture_output=True, text=True
        ).stdout.splitlines(),
        "sensor_height_m": args.sensor_height,
        "host_platform": platform.platform(),
        "host_load_average_at_start": os.getloadavg(),
        "host_cpu_model": next(
            (line.split(":", 1)[1].strip()
             for line in Path("/proc/cpuinfo").read_text().splitlines()
             if line.startswith("model name")),
            "unknown",
        ),
        "package_revision": subprocess.run(
            ["git", "-C", str(PACKAGE), "rev-parse", "HEAD"],
            check=True, capture_output=True, text=True
        ).stdout.strip(),
        "package_worktree_status": subprocess.run(
            ["git", "-C", str(PACKAGE), "status", "--short"],
            check=True, capture_output=True, text=True
        ).stdout.splitlines(),
        "source_sha256": {
            str(path.relative_to(ROOT)): hashlib.sha256(path.read_bytes()).hexdigest()
            for path in sorted(
                list((PACKAGE / "modules/lidar_traversability").rglob("*"))
                + list((PACKAGE / "modules/lidar_fusion/core/terrain").glob("*.cc"))
                + list((PACKAGE / "modules/lidar_fusion/core/terrain").glob("*.h"))
                + [PACKAGE / name for name in COMPARISON_SOURCES]
            )
            if path.is_file() and "__pycache__" not in path.parts
        },
        "datasets": {},
    }
    for name in selected:
        report["datasets"][name] = run_dataset(
            name, roots[name], args.sensor_height, output_dir,
            args.frames_per_sequence, args.curb_diagnostics,
            args.runtime_diagnostic, args.synthetic_gravity_tilt_degrees,
            improved=args.improved, radial_curb=args.radial_curb,
            ab_compare=args.ab_compare,
        )
        (output_dir / f"{name}.json").write_text(
            json.dumps(report["datasets"][name], indent=2, sort_keys=True)
            + "\n",
            encoding="utf-8",
        )
    (output_dir / "report.json").write_text(
        json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    print(output_dir)
    print(output_dir / "report.json")


if __name__ == "__main__":
    main()
