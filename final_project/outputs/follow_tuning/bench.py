"""Offline two-thread latency comparison on the same recorded BGR frame."""
from pathlib import Path
import statistics
import sys
import time
import cv2
import numpy as np

root = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(root/"stage_08a_person_detection"))
from lighting_person_detection.detector import PersonDetector

img = cv2.imread(str(root/"hardware/camera_live/results/20261120/person-live.jpg"))
assert img is not None
net = PersonDetector()
def run(engine,sizes):
    for size in sizes:
        net.set_size(size)
        samples = []
        for _ in range(24):
            start = time.perf_counter()
            persons = net.detect(img)
            samples.append(1000*(time.perf_counter()-start))
        assert not net.detect(np.zeros_like(img))
        print(engine,size,"median_ms",round(statistics.median(samples[4:]),2),
              "p95_ms",round(sorted(samples[4:])[-2],2),"boxes",len(persons),
              "highest",round(max((p["score"] for p in persons),default=0.),3),flush=True)
run("OpenCV",(416,288,256))
import onnxruntime as ort
options = ort.SessionOptions()
options.intra_op_num_threads,options.inter_op_num_threads = 2,1
session = ort.InferenceSession(str(root/"stage_08a_person_detection/assets/weights/yolox_nano.onnx"),
                               options,providers=["CPUExecutionProvider"])
class Ort:
    def setInput(self,x):
        self.x=x
    def forward(self):
        return session.run(None,{session.get_inputs()[0].name:self.x})[0]
net.net = Ort()
print("ONNX input",session.get_inputs()[0].shape)
run("ONNX Runtime",(416,))
# ORT enforces the original fixed 416 input. Benchmark smaller shapes by
# changing metadata on a temporary in-memory graph, never the shipped model.
import onnx
graph = onnx.load(str(root/"stage_08a_person_detection/assets/weights/yolox_nano.onnx"))
for size in (288,256):
    for dim in graph.graph.input[0].type.tensor_type.shape.dim[2:]:
        dim.dim_value = size
    graph.graph.output[0].type.tensor_type.shape.dim[1].dim_value = sum((size//s)**2 for s in (8,16,32))
    del graph.graph.value_info[:]
    session = ort.InferenceSession(graph.SerializeToString(),options,providers=["CPUExecutionProvider"])
    run("ORT in-memory shape",(size,))
