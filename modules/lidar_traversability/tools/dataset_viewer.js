// Copyright 2026 WheelOS. All Rights Reserved.
// SPDX-License-Identifier: Apache-2.0
"use strict";
(() => {
  const manifest = window.MANIFEST;
  const get = id => document.getElementById(id);
  const bev = get("bev"), side = get("side");
  const palette = ["#9ba9b4", "#e96b6b", "#f6b25e", "#8fd5ea", "#ad85d7",
    "#7bb279", "#d4a0c6", "#75a7e8", "#bc8a55", "#75d77a", "#e4d76d",
    "#f3919a", "#bd83cc", "#85c1c4", "#db95d6", "#efbd75", "#f4e2a2",
    "#d6977d", "#8ba0b5", "#8ba0b5", "#8ba0b5", "#b4d991", "#64e099"];
  const possValid = new Set([4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 21, 22]);
  const kittiValid = new Set([10, 11, 13, 15, 16, 18, 20, 30, 31, 32, 40, 44, 48, 49, 50, 51, 60, 70, 71, 72, 80, 81, 252, 253, 254, 255, 256, 257, 258, 259]);
  const kittiGround = new Set([40, 44, 48, 49, 60]);
  let index = 0, data = null, points = null, labels = null, predictions = null;
  if (manifest.labels_only) {
    for (const id of ["grid", "polar", "curb"]) {
      get(id).checked = false;
      get(id).disabled = true;
    }
  }
  function bytes(encoded) {
    const raw = atob(encoded), result = new Uint8Array(raw.length);
    for (let i = 0; i < raw.length; i++) result[i] = raw.charCodeAt(i);
    return new DataView(result.buffer);
  }
  function point(i) {
    return [points.getFloat32(i * 16, true), points.getFloat32(i * 16 + 4, true),
      points.getFloat32(i * 16 + 8, true), points.getFloat32(i * 16 + 12, true)];
  }
  function label(i) { return labels.getUint32(i * 4, true) & 0xffff; }
  function prediction(i) { return predictions.getUint32(i * 4, true) === 1; }
  function category(i) {
    const id = label(i), pred = prediction(i);
    const valid = manifest.dataset === "semantic_poss" ? possValid.has(id) : kittiValid.has(id);
    if (!valid) return "ignored";
    const ground = manifest.dataset === "semantic_poss" ? id === 22 : kittiGround.has(id);
    return pred ? (ground ? "tp" : "fp") : (ground ? "fn" : "tn");
  }
  function accepted(i, p) {
    const range = Math.hypot(p[0], p[1]), raw = get("raw-id").value;
    return (!get("in-range").checked || (range > 2.7 && range <= 80)) &&
      (!raw || Number(raw) === label(i)) &&
      (get("filter").value === "all" || get("filter").value === category(i));
  }
  function color(i) {
    const id = label(i), pred = prediction(i), mode = get("mode").value;
    if (mode === "prediction") return pred ? "#36d978" : "#b0bec5";
    if (mode === "semantic") return palette[id % palette.length];
    return {tp: "#36d978", fp: "#f35e5e", fn: "#55aaff",
      tn: "#b0bec5", ignored: "#facc15"}[category(i)];
  }
  function xy(x, y, scale) { return [bev.width / 2 - y * scale, bev.height / 2 - x * scale]; }
  function draw() {
    if (!data) return;
    const a = bev.getContext("2d"), b = side.getContext("2d");
    const range = Number(get("range").value);
    const stride = Math.max(1, Math.floor(Number(get("stride").value) || 1));
    const scale = bev.width / range, sideScale = side.width / range;
    get("range-value").textContent = `${range} m`;
    for (const [ctx, canvas] of [[a, bev], [b, side]]) {
      ctx.fillStyle = "#182534"; ctx.fillRect(0, 0, canvas.width, canvas.height);
    }
    if (get("grid").checked) {
      const g = data.grid;
      for (const cell of g.cells) {
        const [id, candidate, risk, , , rayBandProxy] = cell;
        const x = Math.floor(id / g.ny), y = id % g.ny;
        const p = xy(g.x_min + (x + 1) * g.cell_size, g.y_min + (y + 1) * g.cell_size, scale);
        a.fillStyle = risk ? "#bd3d3d88" : (rayBandProxy ? "#14b8a699" :
          (candidate ? "#498e7588" : "#69829555"));
        a.fillRect(p[0], p[1], g.cell_size * scale + 0.5, g.cell_size * scale + 0.5);
      }
    }
    for (let i = 0; i < data.point_count; i += stride) {
      const p = point(i);
      if (!accepted(i, p)) continue;
      const c = color(i), q = xy(p[0], p[1], scale);
      a.fillStyle = c; a.fillRect(q[0], q[1], 1.5, 1.5);
      b.fillStyle = c; b.fillRect(side.width / 2 + p[0] * sideScale, side.height / 2 - p[2] * sideScale, 1.5, 1.5);
    }
    if (get("polar").checked) {
      a.fillStyle = "#ffb300";
      for (const i of data.polar_point_indices) {
        const p = point(i), q = xy(p[0], p[1], scale);
        a.fillRect(q[0] - 2, q[1] - 2, 4, 4);
      }
    }
    if (get("curb").checked) {
      a.fillStyle = "#ff4df3"; a.strokeStyle = "#ff4df3"; a.lineWidth = 2;
      for (const p of data.curb_candidates) {
        const q = xy(p[0], p[1], scale); a.fillRect(q[0] - 3, q[1] - 3, 6, 6);
      }
      for (const line of data.curb_lines) {
        a.beginPath(); a.moveTo(...xy(line[0], line[1], scale)); a.lineTo(...xy(line[2], line[3], scale)); a.stroke();
      }
      a.strokeStyle = "#00e5ff"; a.lineWidth = 2;
      for (const poly of (data.curb_polylines || [])) {
        if (poly.length < 2) continue;
        a.beginPath(); a.moveTo(...xy(poly[0][0], poly[0][1], scale));
        for (let k = 1; k < poly.length; k++) a.lineTo(...xy(poly[k][0], poly[k][1], scale));
        a.stroke();
      }
    }
    a.fillStyle = "white"; a.fillRect(bev.width / 2 - 3, bev.height / 2 - 3, 6, 6);
    get("stats").textContent = JSON.stringify({
      frame: data.frame, points: data.point_count, display_stride: stride,
      ground_metrics_all_points: data.metrics,
      ground_metrics_algorithm_range_2_7_exclusive_to_80_inclusive_m: data.metrics_in_algorithm_range,
      coverage_available: Boolean(data.coverage_available),
      ray_band_proxy_available: Boolean(data.ray_band_proxy_available),
      demoted_ground_points: data.demoted_ground_points || 0,
      grid: "teal is ray-band intersection proxy, not coverage or free; olive is unverified terrain; red is measured risk",
      curb_candidates: manifest.labels_only ? "not exported" : data.curb_candidates.length,
      curb_polylines: manifest.labels_only ? "not exported" : (data.curb_polylines || []).length,
      curb_lines: manifest.labels_only ? "not exported" : data.curb_lines.length,
      sensor_height_m: manifest.sensor_height_m, replayed_from: manifest.replayed_from
    }, null, 2);
  }
  function load(i) {
    index = Math.max(0, Math.min(manifest.frames.length - 1, i));
    const requestedIndex = index;
    const script = document.createElement("script");
    script.src = `data/${manifest.frames[index]}.js`;
    script.onload = () => {
      if (requestedIndex !== index) { script.remove(); return; }
      data = window.FRAME_DATA; points = bytes(data.cloud_base64);
      labels = bytes(data.truth_base64); predictions = bytes(data.prediction_base64);
      get("frame").value = index;
      get("title").textContent = `${manifest.dataset} ${manifest.sequence}/${data.frame} (${index + 1}/${manifest.frames.length})`;
      script.remove(); draw();
    };
    script.onerror = () => { get("detail").textContent = `Cannot read ${script.src}`; script.remove(); };
    document.head.appendChild(script);
  }
  get("frame").max = manifest.frames.length - 1;
  get("frame").oninput = e => load(Number(e.target.value));
  get("prev").onclick = () => load(index - 1);
  get("next").onclick = () => load(index + 1);
  for (const id of ["mode", "filter", "raw-id", "range", "stride", "in-range", "grid", "polar", "curb"]) get(id).oninput = draw;
  bev.onclick = e => {
    if (!data) return;
    const rect = bev.getBoundingClientRect();
    const px = (e.clientX - rect.left) * bev.width / rect.width;
    const py = (e.clientY - rect.top) * bev.height / rect.height;
    const scale = bev.width / Number(get("range").value);
    const stride = Math.max(1, Math.floor(Number(get("stride").value) || 1));
    let best = -1, distance = 8;
    for (let i = 0; i < data.point_count; i += stride) {
      const p = point(i);
      if (!accepted(i, p)) continue;
      const q = xy(p[0], p[1], scale), d = Math.hypot(q[0] - px, q[1] - py);
      if (d < distance) { best = i; distance = d; }
    }
    get("detail").textContent = best < 0 ? "No displayed point nearby." : JSON.stringify({
      point_index: best, xyzi: point(best), raw_semantic_id: label(best),
      instance_id: labels.getUint32(best * 4, true) >>> 16,
      predicted_ground: prediction(best)
    }, null, 2);
  };
  if (!manifest.frames.length) get("detail").textContent = "No exported frames.";
  else {
    const requested = window.location && new URLSearchParams(window.location.search).get("frame");
    const selected = manifest.frames.indexOf(requested);
    load(selected < 0 ? 0 : selected);
  }
})();
