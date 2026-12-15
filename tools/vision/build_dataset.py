"""Build the YOLO dataset from captured samples (tools/vision/capture_dataset_live.py).

    python tools/vision/build_dataset.py [--src datasets/household_v1] [--seed 11] [--min-instances 8]

Split without leakage: samples are grouped by floor cell (room, 0.75 m grid of the capture position); whole cells go to
train / val / test (about 70 / 15 / 15 per room, seeded shuffle), so near-identical views of the same spot never sit
on both sides. Classes with fewer than --min-instances labelled instances in the TRAIN split are left out of the class
list (they are listed in the manifest with their counts, not silently dropped).
Writes <src>/yolo/{images,labels}/{train,val,test}/, <src>/yolo/data.yaml and <src>/split_manifest.json.
"""
import argparse, collections, glob, json, math, os, random, shutil, sys
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); os.chdir(ROOT)
from orbit_ros.nao import scene_labels

CELL_M = 0.75
SPLITS = (("train", 0.70), ("val", 0.15), ("test", 0.15))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", default=os.path.join("datasets", "household_v1"))
    ap.add_argument("--seed", type=int, default=11); ap.add_argument("--min-instances", type=int, default=8)
    a = ap.parse_args()
    recs = [json.load(open(p)) for p in sorted(glob.glob(os.path.join(a.src, "raw", "*.json")))]
    if not recs: sys.exit("no captured samples in " + a.src)
    cells = collections.defaultdict(list)
    for r in recs:
        x, y = r["sample_xy"]
        cells[(r["room"], math.floor(x / CELL_M), math.floor(y / CELL_M))].append(r)
    rng = random.Random(a.seed)
    split_of = {}
    for room in sorted({k[0] for k in cells}):
        keys = sorted(k for k in cells if k[0] == room); rng.shuffle(keys)
        n = len(keys); n_test = max(1, round(n * SPLITS[2][1])); n_val = max(1, round(n * SPLITS[1][1]))
        for i, k in enumerate(keys):
            split_of[k] = "test" if i < n_test else "val" if i < n_test + n_val else "train"
    counts = {s: collections.Counter() for s, _ in SPLITS}
    images = collections.Counter()
    for k, rs in cells.items():
        for r in rs:
            images[split_of[k]] += 1
            counts[split_of[k]].update(l["cls"] for l in r["labels"])
    classes = [c for c in scene_labels.CLASSES if counts["train"][c] >= a.min_instances]
    index = {c: i for i, c in enumerate(classes)}
    out = os.path.join(a.src, "yolo")
    if os.path.isdir(out): shutil.rmtree(out)
    for s, _ in SPLITS:
        os.makedirs(os.path.join(out, "images", s)); os.makedirs(os.path.join(out, "labels", s))
    for k, rs in cells.items():
        s = split_of[k]
        for r in rs:
            shutil.copy2(os.path.join(a.src, "raw", r["id"] + ".png"), os.path.join(out, "images", s, r["id"] + ".png"))
            cam = r["camera"]
            lines = scene_labels.to_yolo(r["labels"], cam["width"], cam["height"], index)
            open(os.path.join(out, "labels", s, r["id"] + ".txt"), "w").write("\n".join(lines) + ("\n" if lines else ""))
    with open(os.path.join(out, "data.yaml"), "w") as f:
        f.write(f"path: {os.path.abspath(out)}\ntrain: images/train\nval: images/val\ntest: images/test\n")
        f.write("names:\n" + "".join(f"  {i}: {c}\n" for i, c in enumerate(classes)))
    manifest = {"source": a.src, "seed": a.seed, "cell_m": CELL_M, "images": dict(images),
                "cells": {s: sum(1 for k in cells if split_of[k] == s) for s, _ in SPLITS},
                "classes": classes, "excluded_classes_train_count": {c: counts["train"][c] for c in scene_labels.CLASSES
                                                                     if c not in classes},
                "instances": {s: dict(sorted(counts[s].items())) for s, _ in SPLITS},
                "cells_per_split": {s: sorted("/".join(map(str, k)) for k in cells if split_of[k] == s) for s, _ in SPLITS}}
    json.dump(manifest, open(os.path.join(a.src, "split_manifest.json"), "w"), indent=1)
    print(json.dumps({k: manifest[k] for k in ("images", "cells", "classes", "excluded_classes_train_count")}, indent=1))


if __name__ == "__main__":
    main()
