#!/usr/bin/env python3
"""Generate a sample room-and-pillar mine section for desk testing.

sample_data/pre_blast_plan.png   the planned layout (what the mine plan says)
sample_data/post_blast_sim.png   the "real" mine after the blast, used by
                                 the desk simulator: one drive is blocked by a roof
                                 fall, one pillar corner has spalled, and the
                                 development face has advanced 4 m.
sample_data/plan.yaml            resolution + where the rover is placed

White = open roadway, black = rock. 0.05 m per pixel, 40 m x 30 m.
"""
import os
import sys

import cv2
import numpy as np

RES = 0.05
W, H = 800, 600


def m(v):
    return int(round(v / RES))


def plan():
    img = np.zeros((H, W), np.uint8)
    # main east-west drives (3 m wide) at y = 5, 15, 25 m (image rows from top)
    for y in (5, 15, 25):
        cv2.rectangle(img, (m(2), m(y - 1.5)), (m(34), m(y + 1.5)), 255, -1)
    # north-south cross-cuts at x = 4, 13, 22, 31 m
    for x in (4, 13, 22, 31):
        cv2.rectangle(img, (m(x - 1.5), m(3.5)), (m(x + 1.5), m(26.5)), 255, -1)
    return img


def post_blast(p):
    img = p.copy()
    # development face advanced 4 m east on the middle drive
    cv2.rectangle(img, (m(34), m(13.5)), (m(38), m(16.5)), 255, -1)
    # roof fall: rubble pile blocks the cross-cut at x=22 between y=17..21 m
    rng = np.random.default_rng(3)
    pts = np.array([[m(20.3 + rng.uniform(-.2, .2)), m(17 + i * 0.5)] for i in range(9)] +
                   [[m(23.7 + rng.uniform(-.2, .2)), m(21 - i * 0.5)] for i in range(9)], np.int32)
    cv2.fillPoly(img, [pts], 0)
    # partial blockage (debris) narrowing the south drive near x=9 m
    cv2.circle(img, (m(9), m(26.2)), m(1.1), 0, -1)
    # pillar corner spalled (rock missing = overbreak) near x=17.5, y=10 m
    cv2.circle(img, (m(16.5), m(13.5)), m(1.3), 255, -1)
    return img


def main(out="sample_data"):
    os.makedirs(out, exist_ok=True)
    p = plan()
    cv2.imwrite(os.path.join(out, "pre_blast_plan.png"), p)
    cv2.imwrite(os.path.join(out, "post_blast_sim.png"), post_blast(p))
    with open(os.path.join(out, "plan.yaml"), "w") as f:
        f.write(f"image: pre_blast_plan.png\nresolution: {RES}\n"
                f"start_px: [{m(3.5)}, {m(5)}]   # rover placed at the portal, west end of the north drive\n"
                f"start_yaw_deg: 0.0          # facing east\n")
    print("wrote", out)


if __name__ == "__main__":
    main(*sys.argv[1:])
