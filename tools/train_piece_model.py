"""
Trains the piece detector on the robot's own labelled photos and exports it for the server.

    .venv-train/bin/python tools/train_piece_model.py             # build the dataset, train, export
    .venv-train/bin/python tools/train_piece_model.py --epochs 150 --model yolo11s-pose.pt

1. piece_dataset/*.json + .jpg (from piece_collect.py, complete labels only) -> piece_yolo/:
   each photo cropped to the mat (piece_model.crop_rect), one YOLO pose label line per piece
   (class = FEN letter, box from the piece's rough size, keypoint = base centre)
2. trains a YOLO11 pose model (Apple GPU when there is one)
3. exports models/piece_pose.onnx + models/piece_pose.json, which game_server.py loads

Photos are split by run so validation uses runs the model never trained on (when there are 2+).
"""

import argparse
import glob
import json
import os
import random
import shutil
import sys

import cv2

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
import piece_model as pm  # noqa: E402

DATA = os.path.join(ROOT, "piece_dataset")
OUT = os.path.join(ROOT, "piece_yolo")
MODELS = os.path.join(ROOT, "models")


def build(val_share=0.15, seed=0):
    samples = []
    for jf in sorted(glob.glob(os.path.join(DATA, "*.json"))):
        with open(jf) as f:
            s = json.load(f)
        img = jf[:-5] + ".jpg"
        if s.get("complete") and s.get("pose") and s.get("pieces") and os.path.exists(img):
            samples.append((s, img))
    if len(samples) < 20:
        sys.exit(f"only {len(samples)} complete labelled photos in piece_dataset/ - run a collection first (admin page)")
    runs = sorted({s["run"] for s, _ in samples})
    rng = random.Random(seed)
    if len(runs) >= 2:                                    # hold out whole runs
        rng.shuffle(runs)
        val_runs, n = set(), 0
        for r in runs:
            if n >= val_share * len(samples):
                break
            val_runs.add(r)
            n += sum(1 for s, _ in samples if s["run"] == r)
        is_val = lambda s, i: s["run"] in val_runs        # noqa: E731
    else:
        idx = list(range(len(samples)))
        rng.shuffle(idx)
        vset = set(idx[:max(1, int(val_share * len(samples)))])
        is_val = lambda s, i: i in vset                   # noqa: E731
    shutil.rmtree(OUT, ignore_errors=True)
    for sub in ("images/train", "images/val", "labels/train", "labels/val"):
        os.makedirs(os.path.join(OUT, sub))
    K, D, _ = pm.load_intrinsics()
    counts = {"train": 0, "val": 0, "pieces": 0}
    for i, (s, img) in enumerate(samples):
        frame = cv2.imread(img)
        geo = pm.Geometry(s["pose"], K, D)
        crop = pm.crop_rect(geo, (frame.shape[1], frame.shape[0]))
        x0, y0, x1, y1 = crop
        lines = pm.label_lines(s, geo, crop)
        split = "val" if is_val(s, i) else "train"
        name = os.path.splitext(os.path.basename(img))[0]
        cv2.imwrite(os.path.join(OUT, "images", split, name + ".jpg"), frame[y0:y1, x0:x1], [cv2.IMWRITE_JPEG_QUALITY, 95])
        with open(os.path.join(OUT, "labels", split, name + ".txt"), "w") as f:
            f.write("\n".join(lines) + "\n")
        counts[split] += 1
        counts["pieces"] += len(lines)
    yaml = os.path.join(OUT, "data.yaml")
    with open(yaml, "w") as f:
        f.write(f"path: {OUT}\ntrain: images/train\nval: images/val\n"
                f"kpt_shape: [1, 3]\nflip_idx: [0]\n"
                "names:\n" + "".join(f"  {i}: {c}\n" for i, c in enumerate(pm.CLASSES)))
    print(f"dataset: {counts['train']} train / {counts['val']} val photos, {counts['pieces']} labelled pieces -> {OUT}")
    return yaml


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default="yolo11n-pose.pt", help="starting weights (yolo11n-pose.pt small/fast, yolo11s-pose.pt more accurate)")
    ap.add_argument("--epochs", type=int, default=120)
    ap.add_argument("--imgsz", type=int, default=1280)
    ap.add_argument("--batch", type=int, default=8)
    ap.add_argument("--build-only", action="store_true")
    a = ap.parse_args()
    yaml = build()
    if a.build_only:
        return
    import torch
    from ultralytics import YOLO
    device = "mps" if torch.backends.mps.is_available() else "cpu"
    model = YOLO(a.model)
    model.train(data=yaml, epochs=a.epochs, imgsz=a.imgsz, batch=a.batch, device=device,
                project=os.path.join(ROOT, "runs"), name="piece_pose", exist_ok=True,
                fliplr=0.5, flipud=0.0, degrees=3.0, scale=0.15, translate=0.05, mosaic=0.5,
                hsv_h=0.01, hsv_s=0.4, hsv_v=0.35, patience=30, plots=True)
    best = os.path.join(ROOT, "runs", "piece_pose", "weights", "best.pt")
    onnx = YOLO(best).export(format="onnx", imgsz=a.imgsz, opset=12, simplify=True, dynamic=False)
    os.makedirs(MODELS, exist_ok=True)
    shutil.copy(onnx, pm.MODEL_FILE)
    with open(pm.MODEL_META, "w") as f:
        json.dump({"imgsz": a.imgsz, "classes": pm.CLASSES, "weights": a.model, "epochs": a.epochs}, f, indent=1)
    print(f"exported -> {pm.MODEL_FILE} (restart the server to use it)")


if __name__ == "__main__":
    main()
