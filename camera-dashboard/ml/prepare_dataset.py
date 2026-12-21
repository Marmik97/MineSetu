#!/usr/bin/env python3
"""Build the training dataset.

Two sub-commands:

1) masks  - convert a dataset of binary crack masks (DeepCrack, CRACK500,
            CrackForest, or your own masks painted in CVAT / GIMP) to
            YOLO-seg polygon labels with a train/val split.

    python3 ml/prepare_dataset.py masks --images raw/my_mine/images --masks raw/my_mine/masks \
        --out ml/datasets/my_mine --val 0.2 --tile 640

2) merge  - combine several YOLO-seg datasets into one, with optional caps per
            source and oversampling of your own (small but most relevant) set.

    python3 ml/prepare_dataset.py merge --out ml/datasets/combined \
        --src ml/datasets/crack-seg.yaml:1500 \
        --src ml/datasets/synth:800 \
        --src ml/datasets/my_mine:all:x3

   Each --src is  <dir or data.yaml>[:<max images | all>][:x<repeat>]
   All sources must use class 0 = crack.
"""
import argparse
import glob
import os
import random
import shutil

import cv2
import numpy as np
import yaml

from labels import mask_to_yolo_polygons, write_label

IMG_EXT = (".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff")


# ----------------------------------------------------------------- masks
def find_mask(mask_dir, stem):
    for ext in (".png", ".bmp", ".jpg", ".tif"):
        for cand in (stem + ext, stem + "_mask" + ext, stem + "_label" + ext, stem + "_gt" + ext):
            p = os.path.join(mask_dir, cand)
            if os.path.exists(p):
                return p
    return None


def tiles(img, mask, size):
    h, w = mask.shape
    if size <= 0 or (h <= size and w <= size):
        yield "", img, mask
        return
    for y in range(0, max(1, h - size // 4), size // 2 + size // 4):
        for x in range(0, max(1, w - size // 4), size // 2 + size // 4):
            yield f"_{y}_{x}", img[y:y + size, x:x + size], mask[y:y + size, x:x + size]


def cmd_masks(a):
    imgs = sorted(p for p in glob.glob(os.path.join(a.images, "*")) if p.lower().endswith(IMG_EXT))
    random.Random(a.seed).shuffle(imgs)
    n_val = int(len(imgs) * a.val)
    stats = {"train": 0, "val": 0, "skipped": 0}
    for split in ("train", "val"):
        for d in ("images", "labels"):
            os.makedirs(os.path.join(a.out, d, split), exist_ok=True)
    for i, ip in enumerate(imgs):
        stem = os.path.splitext(os.path.basename(ip))[0]
        mp = find_mask(a.masks, stem)
        if mp is None:
            stats["skipped"] += 1
            continue
        img = cv2.imread(ip, cv2.IMREAD_COLOR)
        mask = cv2.imread(mp, cv2.IMREAD_GRAYSCALE)
        if img is None or mask is None:
            stats["skipped"] += 1
            continue
        if mask.shape != img.shape[:2]:
            mask = cv2.resize(mask, (img.shape[1], img.shape[0]), interpolation=cv2.INTER_NEAREST)
        mask = (mask > a.thresh).astype(np.uint8)
        split = "val" if i < n_val else "train"
        for suffix, ti, tm in tiles(img, mask, a.tile):
            name = f"{a.prefix}{stem}{suffix}"
            cv2.imwrite(os.path.join(a.out, "images", split, name + ".jpg"), ti, [cv2.IMWRITE_JPEG_QUALITY, 95])
            write_label(os.path.join(a.out, "labels", split, name + ".txt"), mask_to_yolo_polygons(tm))
            stats[split] += 1
    write_yaml(a.out)
    print(stats)


# ----------------------------------------------------------------- merge
def resolve_source(spec):
    """Return {'train': [img paths], 'val': [img paths]} for a dir or data.yaml."""
    if spec.endswith((".yaml", ".yml")):
        d = yaml.safe_load(open(spec))
        root = d.get("path", os.path.dirname(spec))
        if not os.path.isabs(root):
            # ultralytics resolves relative 'path' against its datasets_dir
            cand = [os.path.join(os.path.dirname(spec), root), root]
            try:
                from ultralytics.utils import SETTINGS
                cand.append(os.path.join(SETTINGS["datasets_dir"], root))
            except Exception:
                pass
            root = next((c for c in cand if os.path.isdir(c)), cand[0])
        dirs = {"train": os.path.join(root, d["train"]), "val": os.path.join(root, d["val"])}
    else:
        dirs = {"train": os.path.join(spec, "images", "train"), "val": os.path.join(spec, "images", "val")}
    return {k: sorted(p for p in glob.glob(os.path.join(v, "*")) if p.lower().endswith(IMG_EXT))
            for k, v in dirs.items()}


def label_for(img_path):
    parts = img_path.split(os.sep)
    i = len(parts) - 1 - parts[::-1].index("images")
    parts[i] = "labels"
    return os.path.splitext(os.sep.join(parts))[0] + ".txt"


def cmd_merge(a):
    random.seed(a.seed)
    for split in ("train", "val"):
        for d in ("images", "labels"):
            os.makedirs(os.path.join(a.out, d, split), exist_ok=True)
    summary = []
    for k, spec in enumerate(a.src):
        parts = spec.split(":")
        path, cap, rep = parts[0], "all", 1
        for p in parts[1:]:
            if p.startswith("x"):
                rep = int(p[1:])
            else:
                cap = p
        src = resolve_source(path)
        tag = f"s{k}_"
        counts = {}
        for split, files in src.items():
            files = files[:]
            random.shuffle(files)
            if cap != "all":
                n = int(cap) if split == "train" else max(1, int(int(cap) * 0.2))
                files = files[:n]
            reps = rep if split == "train" else 1
            for r in range(reps):
                for f in files:
                    stem = os.path.splitext(os.path.basename(f))[0]
                    name = f"{tag}{stem}" + (f"_r{r}" if r else "")
                    ext = os.path.splitext(f)[1]
                    dst_img = os.path.join(a.out, "images", split, name + ext)
                    dst_lbl = os.path.join(a.out, "labels", split, name + ".txt")
                    link(f, dst_img, a.copy)
                    lf = label_for(f)
                    if os.path.exists(lf):
                        link(lf, dst_lbl, a.copy)
                    else:
                        open(dst_lbl, "w").close()   # negative image
            counts[split] = len(files) * reps
        summary.append((path, counts))
    write_yaml(a.out)
    for p, c in summary:
        print(f"{p}: {c}")


def link(src, dst, copy):
    if os.path.lexists(dst):
        os.remove(dst)
    if copy:
        shutil.copy2(src, dst)
    else:
        os.symlink(os.path.abspath(src), dst)


def write_yaml(out):
    with open(os.path.join(out, "data.yaml"), "w") as f:
        yaml.safe_dump({"path": os.path.abspath(out), "train": "images/train", "val": "images/val",
                        "names": {0: "crack"}}, f, sort_keys=False)
    print("dataset yaml:", os.path.join(out, "data.yaml"))


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    m = sub.add_parser("masks")
    m.add_argument("--images", required=True)
    m.add_argument("--masks", required=True)
    m.add_argument("--out", required=True)
    m.add_argument("--val", type=float, default=0.2)
    m.add_argument("--tile", type=int, default=0, help="cut large images into tiles of this size")
    m.add_argument("--thresh", type=int, default=127)
    m.add_argument("--prefix", default="")
    m.add_argument("--seed", type=int, default=0)
    g = sub.add_parser("merge")
    g.add_argument("--src", action="append", required=True)
    g.add_argument("--out", required=True)
    g.add_argument("--copy", action="store_true", help="copy files instead of symlinking")
    g.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    (cmd_masks if a.cmd == "masks" else cmd_merge)(a)


if __name__ == "__main__":
    main()
