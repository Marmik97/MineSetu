# Training the custom crack model

The rover runs a **YOLOv8n-seg** instance-segmentation model, exported to ONNX and executed with
onnxruntime (no PyTorch on the Pi). A segmentation mask, not just a box, is what lets us measure crack
length and width.

## Why three data sources

| Source | Why | How much |
|---|---|---|
| Ultralytics **crack-seg** (public, ~4k images) | Real cracks with real labels; teaches what a crack is | all |
| **Synthetic mine cracks** (`ml/synth_cracks.py`) | Headlamp lighting, dust haze, wet rock, coal and shotcrete; drill-hole barrels and bedding planes as hard negatives | 1–3k |
| **Your own photos** | The only data that looks like *your* test site. This matters most. | 150+ images, repeated ×3 in the mix |

The model in `models/` was trained only on the first two (CPU, about 1 hour), so treat it as a starter.

## Collecting your own images

* Photograph rock faces, quarry walls, tunnel linings, old concrete, and ideally a mine on a site visit.
  Use the **rover's own camera** at the rover's height and distance (0.5–3 m), with its own lights off and on.
* Include plenty of **non-crack** images too: joints, drill holes, wires, shadows, wet streaks. These
  teach the model what *not* to flag.
* Label in CVAT, Roboflow or Label Studio as **polygons, class `crack`**, then export either "YOLO
  segmentation" directly (use it in `merge`) or binary masks (use `prepare_dataset.py masks`).
* To label faster, pre-label with the current model:
  `python3 ml/predict.py --model models/crack_seg.onnx --source my_photos --out prelabel`, then fix
  the masks instead of drawing from scratch.

## Build the dataset

```bash
python3 ml/synth_cracks.py --out ml/datasets/synth --n 2000
python3 ml/prepare_dataset.py masks --images raw/my_mine/images --masks raw/my_mine/masks --out ml/datasets/my_mine --tile 640
printf 'path: /path/to/datasets/crack-seg\ntrain: images/train\nval: images/val\nnames: {0: crack}\n' > crack-seg.yaml
python3 ml/prepare_dataset.py merge --out ml/datasets/combined \
    --src crack-seg.yaml:all --src ml/datasets/synth:all --src ml/datasets/my_mine:all:x3
```

## Train

Use a GPU. The free Colab T4 is enough: open `ml/train_colab.ipynb`, or on a GPU machine run:

```bash
python3 ml/train.py --data ml/datasets/combined/data.yaml --epochs 120 --imgsz 640 --batch 32 --export-imgsz 416
```

This writes `models/crack_seg.onnx`, `models/crack_seg.pt` and `models/model_card.json` (metrics).
To fine-tune after collecting more photos, pass `--model models/crack_seg.pt --epochs 40`.

`--export-imgsz` is a speed/accuracy trade-off on the Pi 4: 320 is fastest, 416 is the default, 640 is
sharpest but about 3× slower. Set `imgsz` in `rover.yaml` to the same value.

## Check it the way the rover runs it

```bash
python3 ml/evaluate.py --model models/crack_seg.onnx --data ml/datasets/combined/data.yaml --save-dir eval_vis
```

This reports pixel precision / recall / F1 / IoU, the share of crack images where something was found,
false alarms on clean images, and ms per image, with the OpenCV classical detector as a baseline. It
uses the same ONNX decoder as the rover, so a good score here means the Pi will behave the same.
For thin cracks, pixel IoU of 0.4–0.6 is already good; the image hit rate and false-alarm rate matter more.
