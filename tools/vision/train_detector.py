"""Fine-tune a YOLO detector on the household dataset (tools/vision/build_dataset.py) with fixed, recorded settings.

    .venv-train\\Scripts\\python.exe tools/vision/train_detector.py [--base yolov8s.pt] [--epochs 80] [--imgsz 640]

Only the train split is used for training and the val split for early stopping/model selection; the test split is
never seen here (evaluate it afterwards with tools/vision/eval_detector.py). The settings, the dataset manifest hash,
the GPU and the final metrics reported by Ultralytics on the val split are written next to the weights
(results_experiments/vision_train_<stamp>/train_record.json).
"""
import argparse, hashlib, json, os, sys, time

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default=os.path.join(ROOT, "datasets", "household_v1", "yolo", "data.yaml"))
    ap.add_argument("--base", default=os.path.join(ROOT, "results_mcp", "models", "yolov8s.pt"))
    ap.add_argument("--epochs", type=int, default=80); ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--batch", type=int, default=16); ap.add_argument("--patience", type=int, default=20)
    ap.add_argument("--seed", type=int, default=7); ap.add_argument("--device", default="0")
    ap.add_argument("--workers", type=int, default=8)
    a = ap.parse_args()
    import torch
    from ultralytics import YOLO
    stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
    out = os.path.join(ROOT, "results_experiments", f"vision_train_{stamp}")
    man = os.path.join(os.path.dirname(os.path.dirname(a.data)), "split_manifest.json")
    rec = {"stamp": stamp, "data": os.path.relpath(a.data, ROOT), "base": os.path.basename(a.base),
           "epochs": a.epochs, "imgsz": a.imgsz, "batch": a.batch, "patience": a.patience, "seed": a.seed,
           "workers": a.workers,
           "split_manifest_sha256": hashlib.sha256(open(man, "rb").read()).hexdigest() if os.path.exists(man) else None,
           "torch": torch.__version__, "cuda": torch.cuda.is_available(),
           "gpu": torch.cuda.get_device_name(0) if torch.cuda.is_available() else None}
    t0 = time.time()
    m = YOLO(a.base)
    res = m.train(data=a.data, epochs=a.epochs, imgsz=a.imgsz, batch=a.batch, patience=a.patience, seed=a.seed,
                  deterministic=True, device=a.device, workers=a.workers, project=os.path.dirname(out), name=os.path.basename(out),
                  exist_ok=False, plots=True, verbose=False)
    rec["train_s"] = round(time.time() - t0, 1)
    rec["best_weights"] = os.path.relpath(os.path.join(out, "weights", "best.pt"), ROOT)
    rec["val_metrics_ultralytics"] = {k: round(float(v), 4) for k, v in (getattr(res, "results_dict", {}) or {}).items()}
    json.dump(rec, open(os.path.join(out, "train_record.json"), "w", encoding="utf-8"), indent=1)
    print(json.dumps(rec, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
