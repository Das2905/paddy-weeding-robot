// Weed detector in the browser (onnxruntime-web). Same pre/post-processing as task/detector.py (YoloDetector):
// RGB -> float [0,1] NCHW at the model size, output [1, 4 + classes, N] = (cx, cy, w, h, class scores),
// confidence threshold, per-class NMS. Boxes are centred on the stem base of each plant.
// Works in the browser (global `ort`) and in Node (tests/test_app_detect.mjs passes its own ort).
(function (root) {
  const CLASSES = ["rice", "barnyard_grass", "broadleaf", "sedge"];

  function iou(a, b) {
    const x1 = Math.max(a[0], b[0]), y1 = Math.max(a[1], b[1]), x2 = Math.min(a[2], b[2]), y2 = Math.min(a[3], b[3]);
    const inter = Math.max(0, x2 - x1) * Math.max(0, y2 - y1);
    const ua = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter;
    return ua > 0 ? inter / ua : 0;
  }

  function nms(items, thr) {           // items: {box, score}; returns kept, highest score first
    items.sort((a, b) => b.score - a.score);
    const keep = [];
    for (const it of items) if (keep.every(k => iou(k.box, it.box) < thr)) keep.push(it);
    return keep;
  }

  class Detector {
    constructor(ortLib, opts = {}) {
      this.ort = ortLib; this.conf = opts.conf ?? 0.35; this.iou = opts.iou ?? 0.5; this.session = null;
    }
    async load(url) {
      this.session = await this.ort.InferenceSession.create(url, { executionProviders: ["wasm"] });
      const meta = this.session.inputNames[0];
      this.input = meta;
      this.h = 480; this.w = 640;               // exported for the camera's 640x480 frames
      return this;
    }
    // rgba: Uint8ClampedArray (W*H*4) of a W x H image
    async detect(rgba, W, H) {
      if (W !== this.w || H !== this.h) throw new Error(`expected ${this.w}x${this.h}, got ${W}x${H}`);
      const n = W * H, x = new Float32Array(3 * n);
      for (let i = 0; i < n; i++) {
        x[i] = rgba[4 * i] / 255; x[n + i] = rgba[4 * i + 1] / 255; x[2 * n + i] = rgba[4 * i + 2] / 255;
      }
      const feeds = {}; feeds[this.input] = new this.ort.Tensor("float32", x, [1, 3, H, W]);
      const out = (await this.session.run(feeds))[this.session.outputNames[0]];
      const [, C, N] = out.dims, d = out.data, nc = C - 4;
      const byClass = new Map();
      for (let j = 0; j < N; j++) {
        let best = 0, cls = 0;
        for (let c = 0; c < nc; c++) { const s = d[(4 + c) * N + j]; if (s > best) { best = s; cls = c; } }
        if (best < this.conf) continue;
        const cx = d[j], cy = d[N + j], w = d[2 * N + j], h = d[3 * N + j];
        if (!byClass.has(cls)) byClass.set(cls, []);
        byClass.get(cls).push({ cls, score: best, box: [cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2] });
      }
      const res = [];
      for (const items of byClass.values()) for (const k of nms(items, this.iou)) res.push([k.cls, k.score, ...k.box]);
      return res;
    }
  }

  const api = { Detector, CLASSES, nms, iou };
  if (typeof module !== "undefined" && module.exports) module.exports = api; else root.WeedDetect = api;
})(typeof self !== "undefined" ? self : this);
