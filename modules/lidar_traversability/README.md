# LiDAR geometry traversability

This CPU-only geometry path is separate from neural semantic segmentation:

1. `PatchworkGroundSegmenter` adapts upstream Patchwork++ and preserves the
   original XYZI point indices, non-ground returns, and per-patch centers and
   normals.
2. `GeometryTraversabilityPipeline` passes only Patchwork++ ground returns to
   the existing `lidar_fusion/core/terrain` surface estimator. Non-ground
   returns mark measured obstacle cells. It reuses the established terrain
   limits and connected-component classifier instead of duplicating them.
3. Missing visibility/ray evidence remains unknown. The output's
   `terrain_candidate` means measured geometric surface evidence only;
   `risk_constrained_candidate` remains false without coverage, and this
   pipeline does not publish `FREE` or a safety constraint.

`Process` expects finite sensor-local XYZI in metres, already z-up, with a
configured sensor height. `ProcessWithEvidence` optionally rotates each point
about the LiDAR origin to align a caller-supplied up vector with +z. The caller
must calibrate the IMU-to-LiDAR extrinsic, derive a trustworthy up vector in
the LiDAR frame and provide timestamps on a common clock and an explicit
maximum skew. Stale, non-finite, zero, and near-antiparallel up vectors are
rejected. The returned quaternion is the input-to-aligned rotation; ground
indices still refer to the original point order. Patch centers, normals and
terrain/grid coordinates are in the aligned frame, with the LiDAR origin
unchanged. This shortest-rotation convention does not estimate yaw, deskew a
scan, or synchronize IMU streams; accelerometer measurements during vehicle
acceleration alone are not a verified gravity direction.

`ProcessWithEvidence` also accepts an optional externally established coverage
mask matching the scan timestamp, output coordinate frame, origin, resolution
and dimensions exactly. The caller is responsible for independently verifying
that each marked cell's entire collision-relevant height column is covered;
a single ray, empty angular bin, or missing return does not meet that contract.
No validated coverage producer is currently connected. When coverage is absent or false,
the affected cells remain unknown unless measured risk blocks them. Even when
coverage is supplied, `risk_constrained_candidate` is diagnostic and not a
vehicle-safe FREE determination. The pipeline does not infer a vehicle
footprint. It is not thread-safe; one instance owns Patchwork++'s adaptive
per-frame history and should be reset at sequence/sensor changes by calling
`Init` again. Oversized, non-finite, incomplete, duplicate, or invalid-index
inputs/results fail explicitly. A failed reinitialization disables processing
until initialization succeeds again.

The optional single-origin ray-band calculation is a separate experimental
proxy, not `CoverageEvidence`. A single ray can intersect every band in a
cell without observing its entire area or height column. Its bits are exposed
as `ray_band_proxy` and never populate `risk_observed` or
`risk_constrained_candidate`. Previously generated V3 reports, viewers and
diagnostic records may have labeled these proxy bits as coverage or FREE
candidates; those fields are invalid as coverage and must not be used for
planning. Historical files are not rewritten.

## Optional curb diagnostics

Set `GeometryPipelineOptions::curb_diagnostic` with all thresholds explicitly
to enable this experimental path. In each supported terrain cell it fits a
local plane to non-ground points in the configured height band above that
cell's surface. It requires sufficient vertical span, point support,
planarity, and a nearly horizontal plane normal. It returns candidate centers,
normals, cell IDs and original source point indices. Deterministic bounded
RANSAC provides at most one straight segment on each side of the frame-local
y axis; an inlier gap limit prevents spanning a larger unsupported interval.
A measured point above the configured height band vetoes that cell's curb
candidate; absence of such a point does not prove that the face is low.
No fit is returned when there is insufficient evidence, and exceeding the
candidate limit fails explicitly.

These are not verified curbs: walls and other low vertical objects can match,
curved or sparse curbs may be missed, and a cell's mean ground elevation is
not a validated curb step. Side names are coordinate signs, not guaranteed
vehicle-left/right without calibrated axes. The diagnostic does not change
terrain risk, produce FREE or provide a safety constraint. The example
evaluator thresholds are exploratory, not deployment settings.

## Cyber diagnostic component

`TraversabilityDiagnosticComponent` consumes the existing
`apollo.drivers.PointCloud` message and publishes the new module-local
`TraversabilityDiagnosticFrame` prototype. Its channel is explicitly supplied
in `TraversabilityDiagnosticConfig`; the input channel is selected by the
Cyber DAG. No deployment topic, DAG or planner consumer is installed by
default. The package includes `libtraversability_diagnostic_component.so`.
It also includes the optional `liblocalization_gravity_component.so`.
It is not a standalone runtime: compose
`//modules/lidar_traversability:lidar_traversability` with the Core runtime to
include its declared shared-library dependencies.

The config in `proto/traversability_diagnostic.proto` requires an explicit
sensor frame, output channel, point/range/grid/terrain limits, polar range,
index-publication choice and an explicit `input_is_gravity_aligned`. Optional
curb diagnostics require every curb threshold. An explicit `intensity_scale`
converts the sensor's integer intensity to Patchwork++ units; every point must
carry intensity. Upstream reflected-noise removal is enabled and uses an
intensity threshold of 0.2, so the scale must be established for the sensor,
not inferred from integer width.

With `input_is_gravity_aligned: true`, z-up is an upstream assertion. Otherwise
set `gravity_channel`, `aligned_frame` and `max_gravity_skew_sec` explicitly.
The channel carries `CalibratedGravityDirection`: a valid gravity-up vector
already expressed in the input LiDAR frame, a nonempty calibration version and
a timestamp in seconds on the same clock as `measurement_time`. The component
keeps at most 128 strictly time-ordered samples and selects the nearest already
received sample within the configured skew. It drops a scan if none is
available; it does not wait for a later sample or interpolate. Invalid,
non-increasing and wrong-frame samples are rejected. The output records the
selected timestamp, calibration version, input-to-aligned quaternion and
`geometry_frame`. This frame is scan-local: its orientation can vary from scan
to scan despite a constant frame name. The source frame and source point indices
remain unchanged.

Use one authoritative producer per gravity channel. An explicit `valid: false`
sample with the matching sensor frame clears buffered gravity directions when
received; it does not preempt a scan already processing. Failed publication is
logged, not guaranteed to reach the consumer.

The optional `LocalizationGravityComponent` produces this input from
`apollo.localization.LocalizationEstimate`. Configure its source module name,
output channel, LiDAR frame, calibration version, LiDAR-to-IMU rotation
(`imu_from_lidar_w/x/y/z`), quaternion norm tolerance, and the explicit
`source_contract_asserted: true`. It assumes the source orientation follows
`pose.proto` (IMU right/forward/up to ENU), and computes
`up_lidar = (world_from_imu * imu_from_lidar)^-1 * (0,0,1)`. It rejects
missing/non-unit orientation, non-increasing measurement time and explicit
no-solution or abnormal IMU status; rejection emits a gravity invalidation.
Missing status is accepted under the explicit source assertion, not treated as
evidence of health. The assertion and module name do not verify attitude
quality, the extrinsic, or clock correctness.
The sensor frame's rotation and calibration must be established for the actual
producer. This optional localization source is not required by the numerical
core and has no default DAG or planning connection.

This is a calibrated-attitude interface, not a raw IMU driver or proof that
the sensor, extrinsic or clocks are correct. It neither derives
attitude from accelerometer readings nor deskews individual points or checks
absolute wall-clock freshness. Real IMU integration and calibration must be
validated separately.

Clouds require a matching frame ID, a header, finite XYZI and strictly
increasing positive measurement times. Invalid frames are rejected; a failure
after Patchwork++ processing resets its adaptive state. The output preserves
the source header, timestamp, point indices, grid origin/dimensions and polar
range. Missing polar bins and grid cells are unknown. Validated coverage is explicitly
unavailable, and neither the terrain candidates nor curb diagnostics are FREE
or safe planner constraints. Times report the geometry `Process` and the
adapter through message construction, not Cyber transport or end-to-end
vehicle latency. Additional stage timings cover ground-point conversion,
surface estimation, risk-grid construction and classification; they include
clock-instrumentation overhead and exclude any prior gravity rotation.

Patchwork++ is pinned to
[`url-kaist/patchwork-plusplus@3e6903a1d5537a4cc2ace897b0bbb98a92d6014c`](https://github.com/url-kaist/patchwork-plusplus/tree/3e6903a1d5537a4cc2ace897b0bbb98a92d6014c),
licensed BSD-2-Clause. Bzlmod compiles only its C++ ground-segmentation core;
examples, Open3D, Python bindings, and optional classic Patchwork/TBB are not
included. The upstream license is included in the package license directory.

## Build and focused regression

Run in the mapped non-root managed dev container from
`/apollo/pkgs/lidar_perception`:

```bash
bazelisk build --config=dev -c opt \
  //modules/lidar_traversability:patchwork_dataset_evaluator
bazelisk test --config=dev -c opt \
  //modules/lidar_traversability:geometry_traversability_test \
  //modules/lidar_traversability:diagnostic_component_test \
  //modules/lidar_traversability:diagnostic_runtime_layout_test \
  //modules/lidar_traversability:patchwork_dataset_evaluator_test \
  --test_output=errors
```

The test checks invalid input rejection, exact once-only point partitioning,
synthetic gravity alignment, matched coverage, measured-obstacle priority,
calibrated intensity, stale/wrong-frame gravity rejection and in-process Cyber
publication from a synthetic localization pose through both components. The
runtime layout test copies the runtime to a temporary directory, starts Core
mainboard with a test-only DAG, and verifies a cross-process synthetic
localization and point cloud produce an aligned diagnostic. It does not
exercise a deployed DAG or sensor.

## Full labeled-dataset evaluation

The driver runs on the host because the managed container intentionally does
not mount the dataset share. It streams each frame's binary XYZI and labels
over stdin to one evaluator process per dataset; it does not copy or modify
dataset files. The container command runs the built evaluator as the mapped
non-root user. Output is created in a new directory under `/mnt/synology/tmp`.

From the repository root, after building the evaluator:

```bash
python3 pkgs/lidar_perception/modules/lidar_traversability/tools/run_dataset_evaluation.py \
  --dataset both \
  --output-dir /mnt/synology/tmp/patchwork_geometry_eval_<unique-name>
```

The selected output directory must not already exist. Defaults point to the
requested SemanticKITTI and SemanticPOSS dataset roots; override them with
`--semantic-kitti-root` or `--semantic-poss-root` if needed. The default
sensor height is 1.73 m and can be changed with `--sensor-height`.

The SemanticKITTI evaluator reports two pointwise proxies separately: the
road-class definition treats raw labels 40 (road), 44 (parking), 48
(sidewalk), 49 (other-ground), and 60 (lane-marking) as ground; the second
definition adds raw 72 (terrain). Raw 0, 1, 52 and 99 are excluded according
to the official ignore policy. SemanticPOSS raw label 22 is ground and
label 0 and raw IDs absent from the published SemanticPOSS class list are
excluded; both definitions coincide for this dataset. `ignored_raw_labels`
reports their counts separately, so unlisted IDs are not mistaken for verified
classes.
The report includes pointwise ground precision/recall/F1/IoU and distance
bands, geometric terrain/obstacle cell counts, sequence totals, and measured
latency distributions including pipeline stages, plus counts and
predicted-ground counts per raw label.
`ground_segmentation` scores all valid labeled points, including returns
outside Patchwork++'s radial range. The separate
`ground_segmentation_in_algorithm_range` scores only horizontal radius
`(2.7, 80] m`; the corresponding `ground_including_terrain_in_algorithm_range`
uses the alternative KITTI terrain-inclusive truth. The pinned Patchwork++
returns out-of-range points as non-ground without ground estimation. A zero
precision or recall with a zero denominator is the evaluator's zero-division
convention, not evidence of detection performance.

The original dataset intensity is passed through unchanged unless
`--runtime-diagnostic` is requested. For example, observed SemanticPOSS
intensities use a different numerical scale than SemanticKITTI, while upstream
RNR uses 0.2; its intended threshold and the default 1.73 m sensor height have
not been calibrated for either dataset. No automatic intensity normalization
or sensor calibration is implied by these reports.
In report schemas V2, V3 and V4 `pipeline_ms` measures the
`GeometryTraversabilityPipeline::Process` call, excluding label evaluation
and first-frame sequence initialization. Older V1 reports include metric
calculation and initialization and must not be interpreted as algorithm time.
The host separately reports total streaming wall time and throughput.

The evaluator also compares the first non-ground return in each 1-degree bin
against the center projection of measured-risk grid cells and a semantic
non-ground-return proxy over `[2.7, 40)` metres. KITTI terrain (72) is excluded
from the proxy. The grid still runs over its full square ROI and performs
additional terrain classification. Both output types omit free-space coverage;
these diagnostics are not equivalent capabilities or a safety benchmark.
Use `--frames-per-sequence N` for the first N frames of each labeled sequence.
Per-frame timing samples and source hashes are included in V2, V3 and V4 reports.
Add `--curb-diagnostics` to run the opt-in example thresholds reported in the
JSON contract. The report includes candidate/line/polyline counts, source-point raw
label distributions, a `road ↔ sidewalk/terrain` proximity proxy, and diagnostic
elapsed time; those labels are not curb truth. Add `--radial-curb` to select
radial-step polyline extraction instead of per-cell vertical-face PCA + overheight
veto. Add `--improved` to enable continuous-surface ground gating (with bounded
`<= 2.2 m` ring-gap reference bridging for ground/height queries only, keeping
`terrain_candidate` un-interpolated), all-point obstacle collision-column checks
(`[0.15, 2.5] m` where local reference ground is known, conservative non-ground
marking where unknown), and a single-origin multi-band DDA ray intersection
proxy; add
`--ab-compare` to run both baseline (Arm A) and improved (Arm B) in lockstep on
the same frames and report `obstacle_instance_safety` (point FP and risk-grid
missing rates for foreground instances). An instance is counted as present if
any of its points shares a cell with any measured risk; that risk may come
from another object, so this is not instance-detection recall or a collision
miss rate. V4 reports the ray proxy separately and never treats it as coverage.
Both `export_dataset_viewer.py` and
`run_dataset_evaluation.py` accept `--improved` and `--radial-curb` (the latter
also accepts `--ab-compare`). With curb flags grid timings include the
diagnostic, polar timings do not.
Add `--runtime-diagnostic` for an offline comparison of the adapter and the
numerical pipeline on each frame. It checks matching point partitions, cells,
polar hits and curb diagnostics. Dataset intensity is quantized to the
PointCloud message's uint32 representation with scale 0.0001 for both paths, scan timestamps
are synthetic, and raw z-up is assumed; it is not an IMU or Cyber replay.
Optionally add `--synthetic-gravity-tilt-degrees 5` with `--runtime-diagnostic`
to rotate each assumed-z-up scan by a known pitch about the LiDAR origin.
Separate stateful arms process the tilted cloud without alignment and with an
ideal matching gravity direction. The report compares each ground partition and
semantic proxy against the unchanged baseline, includes per-frame change
counts and float round-trip error, and records the explicit angle. This is a
controlled geometric perturbation, not a measured IMU, deskew, production
latency, or ground-truth attitude evaluation.

These are semantic-ground proxies, not physical traversability truth. Both
datasets lack verified per-return ray origins/coverage for this interface and
the evaluation path has no synchronized IMU stream. As a result, results do
not establish free-space correctness, curb recall, vehicle footprint
clearance, gravity-alignment quality, or deployment latency qualification.

## Export prediction labels and inspect frames

After building `patchwork_dataset_evaluator` in the managed container, run on
the host, for example:

```bash
python3 pkgs/lidar_perception/modules/lidar_traversability/tools/export_dataset_viewer.py \
  --dataset semantic_poss --sequence 00 \
  --start-frame 000000 --end-frame 000004 --curb-diagnostics \
  --output-dir /mnt/synology/tmp/patchwork_viewer_example
```

Open the printed `index.html` directly in a browser. Keep `manifest.js`,
`viewer.js` and `data/` with it. Select `semantic_kitti` for KITTI; the data
root can be overridden with `--dataset-root`. Start and end are inclusive;
the exporter replays from the sequence's first frame through the requested
end to preserve Patchwork++ adaptive state, but saves only the selected frames.
The output directory must not already exist. Large selections use substantial
disk space; datasets remain unchanged. Without either frame option the entire
sequence is selected; if only `--start-frame` is specified, only that frame
is saved after replay. Add `--labels-only` to save labels and manifests without
the larger per-frame browser data. Run once per desired sequence.

`labels/<frame>.label` is one little-endian uint32 per original point:
`1` is predicted ground, `0` is Patchwork++ non-ground, **not** a SemanticPOSS
or SemanticKITTI semantic class. It includes upstream out-of-range and
reflected-noise returns, so `0` is not proof of an obstacle. The manifest
records the sequence, configuration, evaluator hash, stream hash and per-frame
input and prediction SHA256 hashes. `replay_report.json` includes
warm-up frames as well as saved frames. Before saving, the exporter independently
recomputes point confusion counts from the exact streamed input and prediction.

The offline viewer offers semantic, prediction and TP/FP/FN modes, BEV and
side views, point inspection, frame navigation, optional terrain/risk, polar
hits and experimental curb overlays. Display stride only changes rendering.
KITTI error colors use the road-class ground definition, not terrain-inclusive
truth. Grid terrain candidates are not safe FREE; missing cells and missing
polar hits are unknown. Labels and plots are debugging evidence, not curb or
vehicle safety ground truth.

For the existing full POSS labels and reports, create a compact results index
without moving or copying the datasets:

```bash
python3 pkgs/lidar_perception/modules/lidar_traversability/tools/dataset_results_browser.py \
  prepare --output-dir /mnt/synology/tmp/lidar_results_index
python3 pkgs/lidar_perception/modules/lidar_traversability/tools/dataset_results_browser.py \
  serve --output-dir /mnt/synology/tmp/lidar_results_index
```

Open `http://127.0.0.1:8765/` on the same host; stop with Ctrl-C. The server
binds localhost only. Over SSH, forward port 8765 to view on another machine.
The POSS index ranks all labeled frames by in-range FP/FN and verifies the
stored input and prediction hashes when a frame is opened. The full POSS
labels-only export has no grid, polar, or curb layers. The existing full KITTI
report has per-frame polar proxy data but no per-frame ground predictions;
the browser includes only the separately exported KITTI sample frames. Generate
other KITTI frames using the exporter above. The preparation command uses the
documented existing `/mnt/synology/tmp` artifact names and requires a new output
directory.
