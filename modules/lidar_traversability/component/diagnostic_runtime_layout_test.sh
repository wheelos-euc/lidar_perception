#!/usr/bin/env bash
set -euo pipefail

root="$(realpath "$1")"
client="$(realpath "$2")"
test -s "$root/share/lidar_traversability/licenses/Patchwork++/LICENSE"
cp -aL "$root" "$TEST_TMPDIR/relocated"
export LD_LIBRARY_PATH="$TEST_TMPDIR/relocated/lib"
python3 - "$TEST_TMPDIR/relocated" "$client" <<'PY'
import ctypes
import os
from pathlib import Path
import signal
import subprocess
import sys

root = Path(sys.argv[1])
for name in ("liblocalization_gravity_component.so",
             "libtraversability_diagnostic_component.so"):
    ctypes.CDLL(str(root / "lib/components/lidar_traversability" / name),
                mode=os.RTLD_NOW)

tmp = Path(os.environ["TEST_TMPDIR"])
prefix = f"/test/traversability_runtime_{os.getpid()}"
localization = prefix + "/localization"
gravity = prefix + "/gravity"
cloud = prefix + "/cloud"
output = prefix + "/output"
source_config = tmp / "localization-gravity.pb.txt"
source_config.write_text(f"""
output_channel: "{gravity}"
sensor_frame: "test_lidar"
source_module: "test_localization"
calibration_version: "test"
imu_from_lidar_w: 1
imu_from_lidar_x: 0
imu_from_lidar_y: 0
imu_from_lidar_z: 0
quaternion_norm_tolerance: 0.000001
source_contract_asserted: true
""")
diagnostic_config = tmp / "traversability.pb.txt"
diagnostic_config.write_text(f"""
sensor_frame: "test_lidar"
output_channel: "{output}"
input_is_gravity_aligned: false
gravity_channel: "{gravity}"
aligned_frame: "test_lidar_zup"
max_gravity_skew_sec: 0.1
sensor_height_m: 1.73
min_range_m: 2.7
max_range_m: 80
max_points: 10000
x_min_m: -20
x_max_m: 20
y_min_m: -20
y_max_m: 20
cell_size_m: 1
max_slope_gradient: 0.3
max_roughness_m: 0.05
max_step_m: 0.2
max_depression_depth_m: 0.2
polar_min_range_m: 2.7
polar_max_range_m: 40
publish_point_indices: true
intensity_scale: 1
""")
dag = tmp / "synthetic-traversability.dag"
dag.write_text(f"""
module_config {{
  module_library: "lidar_traversability/liblocalization_gravity_component.so"
  components {{
    class_name: "LocalizationGravityComponent"
    config {{
      name: "test_localization_gravity_{os.getpid()}"
      config_file_path: "{source_config}"
      readers {{ channel: "{localization}" }}
    }}
  }}
}}
module_config {{
  module_library: "lidar_traversability/libtraversability_diagnostic_component.so"
  components {{
    class_name: "TraversabilityDiagnosticComponent"
    config {{
      name: "test_traversability_{os.getpid()}"
      config_file_path: "{diagnostic_config}"
      readers {{ channel: "{cloud}" }}
    }}
  }}
}}
""")
env = dict(os.environ)
for key in ("WHEELOS_RUNTIME_ENV_FILE", "WHEELOS_CONFIG_ROOT",
            "WHEELOS_RUNTIME_LIBRARY_PATH"):
    env.pop(key, None)
env.update({
    "CYBER_DOMAIN_ID": str(110 + os.getpid() % 100),
    "CYBER_IP": "127.0.0.1",
    "GLOG_logtostderr": "1",
    "LD_LIBRARY_PATH": str(root / "lib"),
    "WHEELOS_RUNTIME_ROOT": str(root),
})
log = tmp / "mainboard.log"
with log.open("w+") as stream:
    process = subprocess.Popen(
        [str(root / "bin/commands/mainboard"), "-d", str(dag), "-p",
         f"traversability_test_{os.getpid()}"],
        stdout=stream, stderr=subprocess.STDOUT, env=env)
    try:
        result = subprocess.run(
            [sys.argv[2], f"traversability_client_{os.getpid()}",
             localization, cloud, output],
            capture_output=True, text=True, env=env, timeout=20)
        if result.returncode != 0:
            stream.flush()
            raise RuntimeError(
                f"client failed: {result.stdout}\n{result.stderr}\n"
                f"mainboard: {log.read_text()}")
        if process.poll() is not None:
            stream.flush()
            raise RuntimeError(f"mainboard exited: {log.read_text()}")
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
                raise RuntimeError("mainboard did not stop after SIGINT")
    if process.returncode != 0:
        stream.flush()
        raise RuntimeError(f"mainboard shutdown failed: {log.read_text()}")
PY
