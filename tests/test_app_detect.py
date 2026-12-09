"""The phone app's in-browser detector (app/detect.js) gives the same boxes as the Python detector (task/detector.py).

Needs the trained model (perception/weeds.onnx), a few dataset images and onnxruntime-web for Node in build/node
(./run.sh bash -c 'cd build/node && npm install onnxruntime-web@1.20.1'). Skipped when any is missing.
"""
import glob, json, os, shutil, subprocess
import numpy as np
import pytest
from PIL import Image

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MODEL = f"{ROOT}/perception/weeds.onnx"


@pytest.mark.skipif(not (os.path.exists(MODEL) and os.path.isdir(f"{ROOT}/build/node/node_modules/onnxruntime-web")
                         and shutil.which("node")), reason="model, onnxruntime-web for Node or node missing")
def test_js_matches_python(tmp_path):
    from task.detector import YoloDetector
    imgs = sorted(glob.glob(f"{ROOT}/dataset/images/val/*.jpg"))[:6]
    if not imgs:
        pytest.skip("no dataset images")
    det = YoloDetector(MODEL)
    fx = dict(model=MODEL, images=[])
    for i, p in enumerate(imgs):
        rgb = np.asarray(Image.open(p).convert("RGB"))
        rgba = np.dstack([rgb, np.full(rgb.shape[:2], 255, np.uint8)])
        f = tmp_path / f"{i}.rgba"; f.write_bytes(rgba.tobytes())
        fx["images"].append(dict(rgba=str(f), w=rgb.shape[1], h=rgb.shape[0], py=det(rgb)))
    (tmp_path / "fx.json").write_text(json.dumps(fx))
    r = subprocess.run(["node", f"{ROOT}/tests/test_app_detect.mjs", str(tmp_path / "fx.json")], capture_output=True, text=True, timeout=300)
    print(r.stdout, r.stderr[-2000:])
    res = json.loads(r.stdout.strip().splitlines()[-1])
    assert res["py_boxes"] > 0
    assert res["matched"] == res["py_boxes"] == res["js_boxes"]
