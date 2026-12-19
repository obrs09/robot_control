"""Find an observed vertical tracking point in a cropped person detection."""
import cv2
import numpy as np
from tflite_runtime.interpreter import Interpreter


class PitchLandmark:
    def __init__(self, model):
        self.net = Interpreter(model_path=str(model), num_threads=2)
        self.net.allocate_tensors()
        self.input = self.net.get_input_details()[0]["index"]
        self.output = self.net.get_output_details()[0]["index"]

    def locate(self, image, person):
        height, width = image.shape[:2]
        x0, y0, x1, y1 = person["box"]
        pad = .08 * max(x1-x0, y1-y0)
        l, t = max(0, int(x0-pad)), max(0, int(y0-pad))
        r, b = min(width, int(x1+pad+1)), min(height, int(y1+pad+1))
        if min(r-l, b-t) < 12:
            return
        size = 192
        scale = size / max(r-l, b-t)
        w, h = max(1, round((r-l)*scale)), max(1, round((b-t)*scale))
        dx, dy = (size-w)//2, (size-h)//2
        canvas = np.zeros((size, size, 3), np.uint8)
        roi = cv2.resize(image[t:b,l:r], (w,h), interpolation=cv2.INTER_AREA)
        canvas[dy:dy+h, dx:dx+w] = cv2.cvtColor(roi, cv2.COLOR_BGR2RGB)
        self.net.set_tensor(self.input, canvas[None])
        self.net.invoke()
        y, x, score = self.net.get_tensor(self.output)[0,0].T
        y = t + (y*size-dy)*(b-t)/h
        x = l + (x*size-dx)*(r-l)/w
        visible = ((score >= .25) & (x >= max(4,x0-4)) & (x <= min(width-4,x1+4))
                   & (y >= max(4,y0-4)) & (y <= min(height-4,y1+4)))
        if visible[5] and visible[6] and abs(x[5]-x[6]) > .08*(x1-x0):
            person.update(pitch_source="shoulders", pitch_anchor_y=round(float((y[5]+y[6])/2),1))
        elif visible[0] and (visible[1] or visible[2]):
            person.update(pitch_source="face", pitch_anchor_y=round(float(y[0]),1))
        # Ground ranging needs observed ankles. A truncated detection box has no ground point.
        indices = [5, 6, 15, 16]
        if np.all(visible[indices] & (score[indices] >= .35)):
            shoulders = [float(x[5:7].mean()), float(y[5:7].mean())]
            ankles = [float(x[15:17].mean()), float(y[15:17].max())]
            person["follow_points"] = [[round(v, 2) for v in point] for point in (shoulders, ankles)]
