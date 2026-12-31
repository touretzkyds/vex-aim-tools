"""Barrel detector from an exported YOLO ONNX model, numpy + OpenCV only.
    det = YoloBarrels("barrel_detector.onnx"); det.detect(image) -> [{"type", "box": [x, y, w, h], "conf"}]"""
import cv2
import numpy as np

CLASSES = ("OrangeBarrel", "BlueBarrel")

class YoloBarrels:
    def __init__(self, path, size=(640, 480), conf=0.25, iou=0.7, agnostic=False):
        self.net = cv2.dnn.readNetFromONNX(path)
        self.size, self.conf, self.iou, self.agnostic = size, conf, iou, agnostic
        self.detections = []

    def detect(self, image):
        h0, w0 = image.shape[:2]
        W, H = self.size
        blob = cv2.dnn.blobFromImage(image, 1 / 255.0, (W, H), swapRB=False)
        self.net.setInput(blob)
        out = self.net.forward()[0].T                      # (anchors, 4 + classes)
        scores = out[:, 4:]
        cls = scores.argmax(1)
        conf = scores[np.arange(len(cls)), cls]
        keep = conf >= self.conf
        out, cls, conf = out[keep], cls[keep], conf[keep]
        sx, sy = w0 / W, h0 / H
        boxes = np.stack([(out[:, 0] - out[:, 2] / 2) * sx, (out[:, 1] - out[:, 3] / 2) * sy,
                          out[:, 2] * sx, out[:, 3] * sy], 1)
        if self.agnostic:     # one box per barrel, whatever its color
            idx = cv2.dnn.NMSBoxes(boxes.tolist(), conf.tolist(), self.conf, self.iou)
        else:
            idx = cv2.dnn.NMSBoxesBatched(boxes.tolist(), conf.tolist(), cls.tolist(), self.conf, self.iou)
        found = []
        for i in np.array(idx).reshape(-1):
            x, y, w, h = boxes[i]
            x0, y0 = max(0, round(x)), max(0, round(y))
            x1, y1 = min(w0, round(x + w)), min(h0, round(y + h))
            found.append({'type_str': 'yoloobj', 'name': CLASSES[cls[i]],
                          'originx': x0, 'originy': y0,
                          'width': (x1-x0), 'height': (y1-y0),
                          'score': int(100*conf[i])})
        self.detections = found
        return found

    def clear(self):
        self.detections = []
