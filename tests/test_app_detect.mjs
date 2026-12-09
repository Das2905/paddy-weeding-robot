// Parity check: the phone app's detector (app/detect.js, onnxruntime-web) against the Python YoloDetector.
//   node tests/test_app_detect.mjs <fixture.json>   (written by tests/test_app_detect.py)
import { createRequire } from "module";
import fs from "fs";
import path from "path";
const require = createRequire(import.meta.url);
const root = path.resolve(path.dirname(new URL(import.meta.url).pathname), "..");
const ort = require(path.join(root, "build/node/node_modules/onnxruntime-web"));
ort.env.wasm.numThreads = 1;
const { Detector, iou } = require(path.join(root, "app/detect.js"));

const fx = JSON.parse(fs.readFileSync(process.argv[2], "utf8"));
const det = await new Detector(ort).load(fs.readFileSync(fx.model));
let boxes = 0, matched = 0, maxScore = 0, minIou = 1;
for (const im of fx.images) {
  const rgba = new Uint8ClampedArray(fs.readFileSync(im.rgba));
  const js = await det.detect(rgba, im.w, im.h);
  boxes += im.py.length;
  for (const p of im.py) {
    let best = null, bi = 0;
    for (const j of js) if (j[0] === p[0]) { const v = iou(j.slice(2), p.slice(2)); if (v > bi) { bi = v; best = j; } }
    if (best && bi > 0.98 && Math.abs(best[1] - p[1]) < 2e-3) { matched++; minIou = Math.min(minIou, bi); maxScore = Math.max(maxScore, Math.abs(best[1] - p[1])); }
  }
  im.n_js = js.length;
}
const res = { images: fx.images.length, py_boxes: boxes, js_boxes: fx.images.reduce((a, i) => a + i.n_js, 0), matched, min_iou: minIou, max_score_diff: maxScore };
console.log(JSON.stringify(res));
process.exit(matched === boxes && res.js_boxes === boxes ? 0 : 1);
