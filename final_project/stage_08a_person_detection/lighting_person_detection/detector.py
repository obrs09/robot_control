"""YOLOX-Nano COCO inference on one BGR image, using OpenCV DNN on CPU."""
import hashlib
import cv2
import numpy as np

from .detector_config import STAGE, THRESHOLDS


class PersonDetector:
    size = 416
    # Subclasses can fix a rectangular inference canvas. The public image and
    # returned boxes always stay in the original camera pixel coordinates.
    canvas_height = None

    @property
    def input_height(self):
        return self.canvas_height or self.size

    def __init__(self):
        file = STAGE/'assets/weights/yolox_nano.onnx'
        if hashlib.sha256(file.read_bytes()).hexdigest() != (STAGE/'config/weights.sha256').read_text().strip():
            raise ValueError('Invalid YOLOX-Nano weights')
        self.net = cv2.dnn.readNetFromONNX(str(file))
        self.net.setPreferableBackend(cv2.dnn.DNN_BACKEND_OPENCV)
        self.net.setPreferableTarget(cv2.dnn.DNN_TARGET_CPU)
        cv2.setNumThreads(2)
        self._layouts = {}
        self.set_size(self.size)

    def set_size(self, size):
        if size not in (256,288,416):
            raise ValueError("Unsupported input size")
        height = self.canvas_height or size
        if height % 32 or not 0 < height <= size:
            raise ValueError("Invalid input height")
        if size in self._layouts:
            self.size = size
            self.grids,self.strides = self._layouts[size]
            return
        grids, strides = [], []
        for stride in (8, 16, 32):
            rows, cols = height//stride, size//stride
            y, x = np.mgrid[:rows, :cols]
            grids.append(np.stack((x, y), -1).reshape(-1, 2))
            strides.append(np.full(rows*cols, stride))
        self.grids = np.concatenate(grids)
        self.strides = np.concatenate(strides)[:, None]
        self.size = size
        self._layouts[size] = self.grids,self.strides

    def detect(self, bgr, *, score_threshold=None):
        # The live console can override the cutoff per exposure without changing ROS defaults.
        threshold = THRESHOLDS['score_threshold'] if score_threshold is None else score_threshold
        if type(threshold) not in (int, float) or not .01 <= threshold <= 1:
            raise ValueError("Invalid person score threshold")
        self.best_person_score = None
        h, w = bgr.shape[:2]
        scale = min(self.input_height/h, self.size/w)
        resized = cv2.resize(bgr, (int(w*scale), int(h*scale)), interpolation=cv2.INTER_LINEAR)
        canvas = np.full((self.input_height, self.size, 3), 114, np.uint8)
        canvas[:resized.shape[0], :resized.shape[1]] = resized
        # The released ONNX expects unnormalized BGR with padding at bottom/right.
        self.net.setInput(cv2.dnn.blobFromImage(canvas))
        output = self.net.forward().reshape(-1, 85)
        if len(output) != len(self.grids):
            raise ValueError("YOLOX output does not match the inference canvas")
        scores = output[:, 4]*output[:, 5]  # COCO class 0 = person
        person = (output[:, 5:].argmax(axis=1) == 0) & np.isfinite(scores) & (scores >= 0) & (scores <= 1)
        if person.any():
            self.best_person_score = float(scores[person].max())
        keep = np.flatnonzero(person & (scores >= threshold))
        if not len(keep):
            return []
        anchors = self.strides[keep]
        xy = (output[keep, :2]+self.grids[keep])*anchors/scale
        wh = np.exp(output[keep, 2:4])*anchors/scale
        lower = np.clip(xy-wh/2, [0, 0], [w, h])
        upper = np.clip(xy+wh/2, [0, 0], [w, h])
        boxes = np.c_[lower, upper-lower]
        ids = cv2.dnn.NMSBoxes(boxes.tolist(), scores[keep].tolist(), threshold-1e-7, THRESHOLDS['nms_iou'])
        return [dict(box=np.r_[lower[i], upper[i]].round(3).tolist(), score=float(scores[keep[i]]))
                for i in np.asarray(ids, dtype=int).ravel()]
