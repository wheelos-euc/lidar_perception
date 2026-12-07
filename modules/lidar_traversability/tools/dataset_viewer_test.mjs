// Copyright 2026 WheelOS. All Rights Reserved.
// SPDX-License-Identifier: Apache-2.0
import assert from "node:assert/strict";
import fs from "node:fs";
import path from "node:path";
import vm from "node:vm";

const root = process.argv[2];
assert.ok(root, "expected exported viewer directory");
const elements = new Map();
let drawn = 0;
const context = {
  fillRect() { drawn++; },
  beginPath() {}, moveTo() {}, lineTo() {}, stroke() {},
};
function element(id) {
  if (!elements.has(id)) elements.set(id, {
    id, value: id === "range" ? "80" : id === "stride" ? "1" :
      id === "filter" ? "all" : id === "raw-id" ? "" : "errors",
    checked: id === "curb", textContent: "", width: 800, height: id === "side" ? 400 : 800,
    getContext() { return context; },
    getBoundingClientRect() { return {left: 0, top: 0, width: 800, height: 800}; },
  });
  return elements.get(id);
}
globalThis.window = globalThis;
globalThis.document = {
  getElementById: element,
  createElement() { return {remove() {}}; },
  head: {
    appendChild(script) {
      vm.runInThisContext(fs.readFileSync(path.join(root, script.src), "utf8"));
      script.onload();
    },
  },
};
vm.runInThisContext(fs.readFileSync(path.join(root, "manifest.js"), "utf8"));
assert.ok(MANIFEST.frames.length >= 2);
vm.runInThisContext(fs.readFileSync(path.join(root, "viewer.js"), "utf8"));
assert.match(element("title").textContent, new RegExp(MANIFEST.frames[0]));
const first = JSON.parse(element("stats").textContent);
assert.ok(first.points > 0);
assert.ok(drawn > first.points);
element("next").onclick();
assert.match(element("title").textContent, new RegExp(MANIFEST.frames[1]));
element("mode").value = "prediction";
element("mode").oninput();
element("grid").checked = true;
element("grid").oninput();
element("polar").checked = true;
element("polar").oninput();
element("in-range").checked = true;
element("in-range").oninput();
element("prev").onclick();
assert.match(element("title").textContent, new RegExp(MANIFEST.frames[0]));
const cloud = Buffer.from(FRAME_DATA.cloud_base64, "base64");
const x = cloud.readFloatLE(0), y = cloud.readFloatLE(4);
element("in-range").checked = false;
element("bev").onclick({clientX: 400 - y * 10, clientY: 400 - x * 10});
const detail = JSON.parse(element("detail").textContent);
assert.ok(detail.point_index >= 0 && detail.point_index < first.points);
if (MANIFEST.dataset === "semantic_poss") {
  const truth = Buffer.from(FRAME_DATA.truth_base64, "base64");
  const prediction = Buffer.from(FRAME_DATA.prediction_base64, "base64");
  let carPoint = -1;
  for (let i = 0; i < first.points; i++) {
    if ((truth.readUInt32LE(i * 4) & 0xffff) === 7 &&
        prediction.readUInt32LE(i * 4) === 1) { carPoint = i; break; }
  }
  assert.ok(carPoint >= 0, "test frame must contain car points predicted as ground");
  element("filter").value = "fp";
  element("raw-id").value = "7";
  element("filter").oninput();
  element("raw-id").oninput();
  const carX = cloud.readFloatLE(carPoint * 16), carY = cloud.readFloatLE(carPoint * 16 + 4);
  element("bev").onclick({clientX: 400 - carY * 10, clientY: 400 - carX * 10});
  const car = JSON.parse(element("detail").textContent);
  assert.equal(car.raw_semantic_id, 7);
  assert.equal(car.predicted_ground, true);
}
console.log(`viewer loaded and navigated ${MANIFEST.dataset} ${MANIFEST.sequence}`);

if (process.argv[3]) {
  if (FRAME_DATA.curb_polylines && FRAME_DATA.curb_polylines.length > 0) {
    element("curb").checked = true;
    element("grid").checked = true;
    element("grid").oninput();
    assert.ok(JSON.parse(element("stats").textContent).curb_polylines > 0);
  }
  MANIFEST.labels_only = true;
  window.location = {search: `?frame=${MANIFEST.frames[1]}`};
  vm.runInThisContext(fs.readFileSync(process.argv[3], "utf8"));
  assert.match(element("title").textContent, new RegExp(MANIFEST.frames[1]));
  for (const id of ["grid", "polar", "curb"]) {
    assert.equal(element(id).disabled, true);
    assert.equal(element(id).checked, false);
  }
  assert.equal(JSON.parse(element("stats").textContent).curb_candidates, "not exported");
  console.log("direct frame links and unavailable overlays verified");
}
