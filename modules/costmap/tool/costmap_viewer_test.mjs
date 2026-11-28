import assert from "node:assert/strict";
import fs from "node:fs";
import {fileURLToPath} from "node:url";
import vm from "node:vm";

const elements = {};
const handlers = {};
let drawCount = 0;
const context = {
  clearRect() {},
  fillRect() { ++drawCount; },
  beginPath() {},
  arc() {},
  stroke() {},
};
for (const id of ["file", "warning", "canvas", "frame", "layer", "points",
                  "prev", "next", "info", "hover"]) {
  handlers[id] = {};
  elements[id] = {
    value: id === "layer" ? "cost" : "0",
    checked: id === "points",
    textContent: "",
    width: 800,
    height: 800,
    addEventListener(event, callback) { handlers[id][event] = callback; },
    getContext() { return context; },
    getBoundingClientRect() { return {left: 0, top: 0, width: 800, height: 800}; },
  };
}
const viewer = fs.readFileSync(fileURLToPath(new URL("./costmap_viewer.html", import.meta.url)), "utf8");
const script = viewer.match(/<script>([\s\S]*?)<\/script>/);
assert.ok(script, "viewer script exists");
vm.runInNewContext(script[1], {document: {getElementById: id => elements[id]}, Math, Number, JSON, Error});

const syntheticFrame = {
  time_ns: "123", pose: [0, 0, 0], origin: [-1, -1], point_count: 1,
  cost: [255, 0, 254, 253], inflation: [0, 0, 254, 253],
  score: [50, 0, 85, 0], observations: [0, 1, 2, 3], points: [[0, 0, 0.5]],
};
const fixture = process.argv[2]
  ? JSON.parse(fs.readFileSync(process.argv[2], "utf8"))
  : {version: 2, mode: "static-sensor", resolution: 1, size_x: 2, size_y: 2,
     inscribed_radius: 0, min_height: 0.08, max_height: 1.5,
     frames: [syntheticFrame, syntheticFrame]};
await handlers.file.change({target: {files: [{text: async () => JSON.stringify(fixture)}]}});
assert.match(elements.warning.textContent, /传感器坐标诊断/);
assert.match(elements.info.textContent, /帧 1\//);
assert.ok(drawCount >= fixture.size_x * fixture.size_y);
elements.next.onclick();
assert.match(elements.info.textContent, /帧 2\//);
elements.layer.value = "inflation";
handlers.layer.input();
handlers.canvas.mousemove({clientX: 400, clientY: 400});
assert.match(elements.hover.textContent, /膨胀/);
await handlers.file.change({target: {files: [{text: async () => "{}"}]}});
assert.match(elements.warning.textContent, /读取失败/);
console.log("PASS viewer load, layers, timeline, hover, and invalid input");
