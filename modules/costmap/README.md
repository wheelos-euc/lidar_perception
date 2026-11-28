# LiDAR 2D Costmap prototype

This standalone prototype is organized as follows:

- `costmap.h` and `costmap.cc`: map API and implementation.
- `costmap_test.cc`: core behavior regression tests.
- `tool/costmap_demo.cc`: synthetic terminal demonstration.
- `tool/costmap_debug.cc`: frame-stream to visualization JSON exporter.
- `tool/pcd_to_debug.py`: binary XYZI PCD to frame-stream adapter.
- `tool/costmap_viewer.html`: local interactive viewer.
- `tool/*_test.py` and `tool/*_test.mjs`: exporter, adapter and viewer tests.

From this checkout in the managed container:

```bash
bazelisk test --config=dev -c opt //modules/costmap:costmap_test
bazelisk run --config=dev -c opt //modules/costmap/tool:costmap_demo
```

`update()` accepts a continuous ODOM pose, a gravity-aligned, ground-filtered
point cloud and a calibrated sensor origin in the base frame. Ray ranges start
at that sensor origin and angles use base axes. The default origin is the base
origin for backward compatibility; callers must supply the actual calibrated
offset. Point transforms, sensor rotation and synchronization remain upstream.
Empty bins do not clear anything. A caller may provide `ClearingRay` only when
sensor-specific evidence establishes a valid free-space observation. A real
return takes precedence within its angular bin; hits take precedence over
clearing at the grid-cell level, and each cell receives at most one update per
frame. Obstacle marking and clearing use their own configured range limits.

The master grid preserves `NO_INFORMATION` for unknown or uncertain cells, even
when the geometric inflation kernel overlaps them. `getInflationGrid()` exposes
that independent kernel; its zero value is not evidence of free space. A
consumer must explicitly treat unknown as unsafe or apply an approved policy;
it must not interpret a numeric inflation value as an observation.

The circular footprint uses cell-center geometry and forces the robot cell
free, both before and after inflation. This is a masking policy, not proof that
the vehicle is collision-free. The output is a local prototype; unknown-space
policy, sensor coverage and freshness, planner integration, recorded-data
replay, and vehicle safety validation remain deployment responsibilities.

## Offline visualization

`costmap_debug` reads frames from standard input and writes JSON to standard
output; diagnostics go to standard error. Each frame has the format:

```text
FRAME <time_ns> <odom_x> <odom_y> <yaw_rad> <point_count>
<x> <y> <z>
...
```

Coordinates are meters and points are in base coordinates. Frame times must be
strictly increasing; the point count must match the following finite points.
Use `odom-base` only with verified, time-aligned continuous ODOM and base-frame
points. With no pose or calibration, `static-sensor` requires zero pose, resets
the map for every frame, and uses the sensor origin and sensor-relative height.
This mode cannot validate rolling windows, temporal clearing, vehicle footprint
or world stability. Only 5,000 or fewer points are sampled for display; all
input points are used by the map. Missing input and malformed frames are errors.

```bash
bazelisk run --config=dev -c opt //modules/costmap/tool:costmap_debug -- \
  static-sensor --min-height 0.08 --max-height 1.5 < frames.txt > debug.json
```

Open `modules/costmap/tool/costmap_viewer.html` locally and select the JSON. The
viewer exposes master cost, independent inflation, occupancy score, per-frame
ray observations and sampled points, plus frame selection and cell inspection.
Options `--resolution` and `--inflation-radius` are also supported;
`--inscribed-radius`, `--sensor-x` and `--sensor-y` are available only in
`odom-base` mode. Defaults come from `CostmapConfig`; tune only with verified
geometry and a defined evaluation.

The existing `ad_agents/data-infra/record_to_pcd` tool exports records as binary
XYZI PCDs. To convert its timestamp-named PCDs in chronological order:

```bash
set -o pipefail
python3 modules/costmap/tool/pcd_to_debug.py /path/to/frame1.pcd /path/to/frame2.pcd |
  bazelisk run --config=dev -c opt //modules/costmap/tool:costmap_debug -- \
    static-sensor > debug.json
```

The PCD converter rejects other layouts and filters non-finite points. Its
timestamps are those selected by the PCD exporter, not necessarily record
receive times; retain their provenance. It does not supply ground removal,
gravity alignment, calibration or valid no-return rays. Run the exporter into a
new local directory, never over the source recording.

To run the tool regression tests after building the exporter:

```bash
bazelisk build --config=dev -c opt //modules/costmap/tool:costmap_debug
python3 modules/costmap/tool/costmap_debug_test.py \
  "$(bazelisk info --config=dev -c opt bazel-bin)/modules/costmap/tool/costmap_debug"
node modules/costmap/tool/costmap_viewer_test.mjs
```
