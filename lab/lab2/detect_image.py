"""Offline runner for Lab 2 Week 2, Part 2 (steps 3 & 4).

Runs the black-cube detection pipeline on every image in ``image/`` (or on a
path given on the command line), prints the extracted centroid (u, v) of each
detected object, and writes an annotated copy plus the pipeline stages to
``output/`` so the result can be inspected without ROS.

Usage::

    python detect_image.py                 # process everything in ./image
    python detect_image.py path/to/img.png # process a single image
"""

import os
import sys
import glob

import cv2

from detection import detect_black_objects, annotate

HERE = os.path.dirname(os.path.abspath(__file__))
IMAGE_DIR = os.path.join(HERE, "image")
OUTPUT_DIR = os.path.join(HERE, "output")


def process(path, show=False):
    frame = cv2.imread(path)
    if frame is None:
        print(f"[skip] could not read {path}")
        return

    detections, stages = detect_black_objects(frame)

    name = os.path.splitext(os.path.basename(path))[0]
    print(f"\n{os.path.basename(path)}: {len(detections)} object(s)")
    for i, det in enumerate(detections):
        u, v = det.centroid
        x, y, bw, bh = det.bbox
        print(f"  object #{i}: centroid (u,v)=({u:.1f}, {v:.1f}), "
              f"area={det.area}px, bbox=({x},{y},{bw},{bh})")

    os.makedirs(OUTPUT_DIR, exist_ok=True)
    annotated = annotate(frame, detections)
    cv2.imwrite(os.path.join(OUTPUT_DIR, f"{name}_result.png"), annotated)
    cv2.imwrite(os.path.join(OUTPUT_DIR, f"{name}_binary.png"), stages["clean"])
    cv2.imwrite(os.path.join(OUTPUT_DIR, f"{name}_edges.png"), stages["edges"])

    if show:
        cv2.imshow("result", annotated)
        cv2.waitKey(0)
        cv2.destroyAllWindows()


def main(argv):
    show = "--show" in argv
    args = [a for a in argv if not a.startswith("--")]

    if args:
        paths = args
    else:
        paths = sorted(
            p for ext in ("png", "jpg", "jpeg", "bmp")
            for p in glob.glob(os.path.join(IMAGE_DIR, f"*.{ext}"))
        )

    if not paths:
        print(f"No images found in {IMAGE_DIR}")
        return

    for path in paths:
        process(path, show=show)


if __name__ == "__main__":
    main(sys.argv[1:])
