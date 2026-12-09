"""Weed detectors used by the virtual phone (task/phone.py).

YoloDetector runs the exported ONNX model with the same pre/post-processing as the phone app (app/detect.js):
RGB 640x480 -> float [0, 1] NCHW, output [1, 4 + classes, N] (cx, cy, w, h, class scores), confidence threshold,
per-class NMS. OracleDetector projects the TRUE plant positions into the image: only for testing the motion chain
(firmware, arm, grasp) without the detector; its numbers are never detection results.

What is detected: the STEM BASE of each plant, as a box around the projection of a 7 cm ground square centred on
the stem (sim/camgeom.stem_box). The box centre is the grasp point; a box around the whole plant missed the stem
by ~4 cm RMS (leaves spread unevenly), more than the gripper's 2.5 cm capture radius.
"""
import json, math, os
import numpy as np

CLASSES = ["rice", "barnyard_grass", "broadleaf", "sedge"]
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def nms(boxes, scores, iou=0.5):
    order = np.argsort(-scores); keep = []
    while len(order):
        i = order[0]; keep.append(i)
        if len(order) == 1:
            break
        b = boxes[order[1:]]
        xx1 = np.maximum(boxes[i, 0], b[:, 0]); yy1 = np.maximum(boxes[i, 1], b[:, 1])
        xx2 = np.minimum(boxes[i, 2], b[:, 2]); yy2 = np.minimum(boxes[i, 3], b[:, 3])
        inter = np.clip(xx2 - xx1, 0, None) * np.clip(yy2 - yy1, 0, None)
        a = (boxes[i, 2] - boxes[i, 0]) * (boxes[i, 3] - boxes[i, 1]); ab = (b[:, 2] - b[:, 0]) * (b[:, 3] - b[:, 1])
        order = order[1:][inter / (a + ab - inter + 1e-9) < iou]
    return keep


class YoloDetector:
    def __init__(self, path=f"{ROOT}/perception/weeds.onnx", conf=0.35, iou=0.5):
        import onnxruntime as ort
        self.s = ort.InferenceSession(path, providers=["CPUExecutionProvider"])
        self.inp = self.s.get_inputs()[0].name; self.conf, self.iou = conf, iou
        _, _, self.h, self.w = self.s.get_inputs()[0].shape

    def __call__(self, rgb):
        H, W = rgb.shape[:2]
        if (H, W) != (self.h, self.w):
            import cv2
            rgb = cv2.resize(rgb, (self.w, self.h))
        x = (rgb.astype(np.float32) / 255.0).transpose(2, 0, 1)[None]
        out = self.s.run(None, {self.inp: x})[0][0]                  # (4 + nc, N)
        cls_scores = out[4:]; cls = cls_scores.argmax(0); score = cls_scores.max(0)
        m = score >= self.conf
        if not m.any():
            return []
        cx, cy, w, h = out[0, m], out[1, m], out[2, m], out[3, m]
        boxes = np.stack([cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2], 1) * np.array([W / self.w, H / self.h] * 2)
        res = []
        for c in np.unique(cls[m]):
            k = np.where(cls[m] == c)[0]
            for i in nms(boxes[k], score[m][k], self.iou):
                b = boxes[k[i]]
                res.append([int(c), float(score[m][k[i]]), *[float(v) for v in b]])
        return res


class OracleDetector:
    """truth plants -> boxes (needs the robot's true pose at the capture time)"""

    def __init__(self, truth_path):
        from sim import camgeom
        self.cg = camgeom
        T = json.load(open(truth_path)); V = json.load(open(f"{ROOT}/models/paddy_plants/variants.json"))
        self.plants = []; self.mud_z = T["mud_z"]
        for kind, lst in (("rice", T["rice"]), ("weed", T["weeds"])):
            for p in lst:
                cls = 0 if kind == "rice" else CLASSES.index(p["species"])
                self.plants.append((p["name"], cls, np.array([p["x"], p["y"], T["mud_z"]])))
        self.removed = set()

    def __call__(self, pose):
        res = []
        for name, cls, P in self.plants:
            if name in self.removed:
                continue
            b = self.cg.stem_box(P, pose)
            if b is not None:
                res.append([cls, 0.99, *b])
        return res
