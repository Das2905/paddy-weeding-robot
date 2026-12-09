"""Train the stem-base weed detector (YOLO11n) on the simulated dataset and export it for the phone (ONNX 640x480).

Runs in a Python with ultralytics + torch (not the pixi env), e.g.:
  ~/agri_drone_sim/.venv-yolo/bin/python perception/train.py --epochs 60
Output: perception/weeds.onnx (+ copy in app/model/), out/yolo/<name>/ (weights, plots), out/yolo/<name>/val.json
"""
import argparse, json, os, shutil
from ultralytics import YOLO

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default=f"{ROOT}/dataset/data.yaml")
    ap.add_argument("--epochs", type=int, default=60)
    ap.add_argument("--base", default=os.path.expanduser("~/agri_drone_sim/out/yolo_runs/yolo11n.pt"))
    ap.add_argument("--name", default="weeds")
    ap.add_argument("--batch", type=int, default=8)
    a = ap.parse_args()
    model = YOLO(a.base)
    # per-epoch validation on MPS is very slow: validate once at the end
    model.train(data=a.data, imgsz=640, epochs=a.epochs, batch=a.batch, workers=2, device="mps", val=False,
                project=f"{ROOT}/out/yolo", name=a.name, exist_ok=True, plots=False, verbose=False,
                fliplr=0.5, flipud=0.0, degrees=0.0, scale=0.25, translate=0.08, mosaic=1.0, close_mosaic=10,
                hsv_h=0.015, hsv_s=0.5, hsv_v=0.35, patience=0, seed=0)
    best = f"{ROOT}/out/yolo/{a.name}/weights/last.pt"
    m = YOLO(best)
    r = m.val(data=a.data, imgsz=640, batch=8, device="mps", split="val", plots=True, verbose=False,
              project=f"{ROOT}/out/yolo", name=f"{a.name}_val", exist_ok=True)
    names = r.names
    res = dict(map50=float(r.box.map50), map50_95=float(r.box.map), precision=float(r.box.mp), recall=float(r.box.mr),
               per_class={names[int(c)]: dict(ap50=float(r.box.ap50[i]), p=float(r.box.p[i]), r=float(r.box.r[i]))
                          for i, c in enumerate(r.box.ap_class_index)})
    json.dump(res, open(f"{ROOT}/out/yolo/{a.name}/val.json", "w"), indent=1)
    print(json.dumps(res, indent=1))
    path = m.export(format="onnx", imgsz=(480, 640), opset=17, simplify=True, dynamic=False)
    shutil.copy(path, f"{ROOT}/perception/weeds.onnx")
    os.makedirs(f"{ROOT}/app/model", exist_ok=True); shutil.copy(path, f"{ROOT}/app/model/weeds.onnx")
    print("exported", path)


if __name__ == "__main__":
    main()
