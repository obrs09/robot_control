"""Local YuNet face boxes in the original IMX708 image coordinates."""
import hashlib
from pathlib import Path

import cv2
import numpy as np


# OpenCV 4.8 changed the output names and decoding used by FaceDetectorYN.
WEIGHTS = {"2022mar": "50ef07f702a31741ca46a4c0d947773b64143b9362780237bf0d427d6c79bab7",
           "2023mar": "8f2383e4dd3cfbb4553ea8718107fc0423210dc964f9f4280604804ed2552fa4"}


def weights_file(directory):
    if not hasattr(cv2,"FaceDetectorYN_create"):
        raise RuntimeError("OpenCV 缺少 FaceDetectorYN 人脸检测组件")
    version = tuple(int(n) for n in cv2.__version__.split(".")[:2])
    edition = "2022mar" if version < (4, 8) else "2023mar"
    return directory / f"face_detection_yunet_{edition}.onnx", WEIGHTS[edition]


class FaceDetector:
    size = (480, 288)

    def __init__(self):
        path, digest = weights_file(Path(__file__).resolve().with_name("yunet"))
        if hashlib.sha256(path.read_bytes()).hexdigest() != digest:
            raise ValueError("YuNet 人脸模型校验失败")
        cv2.setNumThreads(2)
        self.net = cv2.FaceDetectorYN_create(str(path), "", self.size, .80, .30, 100)

    def detect(self, image):
        h, w = image.shape[:2]
        dw, dh = self.size
        scale = min(dw/w, dh/h)
        sw, sh = max(1, round(w*scale)), max(1, round(h*scale))
        canvas = np.zeros((dh, dw, 3), np.uint8)
        canvas[:sh,:sw] = cv2.resize(image, (sw, sh), interpolation=cv2.INTER_AREA)
        _, rows = self.net.detect(canvas)
        faces = []
        if rows is not None:
            for row in rows:
                x, y, width, height = row[:4]
                box = np.clip([x, y, x+width, y+height], 0, [sw, sh, sw, sh])
                box = box * [w/sw, h/sh, w/sw, h/sh]
                if box[2] > box[0] and box[3] > box[1]:
                    faces.append({"box": box.round(2).tolist(), "score": float(row[-1])})
        return faces
