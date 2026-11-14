# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""YOLOX-Nano (Apache-2.0) object detector via ONNX Runtime on CPU (PLAN.md decision A11).

The model file is not committed; fetch it with scripts/download_yolox_nano.sh. If the model
or onnxruntime is missing, `OnnxDetector.available` is False and the node falls back to the
classical detector only. Pre/post-processing are pure functions and unit-tested without the
model.
"""

import os
from dataclasses import dataclass
from typing import List, Optional, Tuple

import numpy as np

COCO_CLASSES = (
    'person', 'bicycle', 'car', 'motorcycle', 'airplane', 'bus', 'train', 'truck', 'boat',
    'traffic light', 'fire hydrant', 'stop sign', 'parking meter', 'bench', 'bird', 'cat', 'dog',
    'horse', 'sheep', 'cow', 'elephant', 'bear', 'zebra', 'giraffe', 'backpack', 'umbrella',
    'handbag', 'tie', 'suitcase', 'frisbee', 'skis', 'snowboard', 'sports ball', 'kite',
    'baseball bat', 'baseball glove', 'skateboard', 'surfboard', 'tennis racket', 'bottle',
    'wine glass', 'cup', 'fork', 'knife', 'spoon', 'bowl', 'banana', 'apple', 'sandwich', 'orange',
    'broccoli', 'carrot', 'hot dog', 'pizza', 'donut', 'cake', 'chair', 'couch', 'potted plant',
    'bed', 'dining table', 'toilet', 'tv', 'laptop', 'mouse', 'remote', 'keyboard', 'cell phone',
    'microwave', 'oven', 'toaster', 'sink', 'refrigerator', 'book', 'clock', 'vase', 'scissors',
    'teddy bear', 'hair drier', 'toothbrush')


@dataclass
class Detection:
    class_name: str
    score: float
    x1: float
    y1: float
    x2: float
    y2: float


def letterbox(bgr: np.ndarray, size: Tuple[int, int]) -> Tuple[np.ndarray, float]:
    """Resize keeping aspect ratio, pad bottom/right with 114. Returns (CHW float32, ratio)."""
    import cv2
    h, w = bgr.shape[:2]
    r = min(size[0] / h, size[1] / w)
    resized = cv2.resize(bgr, (int(w * r), int(h * r)), interpolation=cv2.INTER_LINEAR)
    padded = np.full((size[0], size[1], 3), 114, dtype=np.uint8)
    padded[:resized.shape[0], :resized.shape[1]] = resized
    return np.ascontiguousarray(padded.transpose(2, 0, 1), dtype=np.float32), r


def decode_outputs(raw: np.ndarray, input_size: Tuple[int, int],
                   strides=(8, 16, 32)) -> np.ndarray:
    """YOLOX grid decode. raw: (N, 5+C) with (dx, dy, log w, log h, obj, cls...)."""
    grids, expanded = [], []
    for s in strides:
        hs, ws = input_size[0] // s, input_size[1] // s
        xv, yv = np.meshgrid(np.arange(ws), np.arange(hs))
        grids.append(np.stack((xv, yv), 2).reshape(-1, 2))
        expanded.append(np.full((hs * ws, 1), s))
    grid = np.concatenate(grids, 0).astype(np.float32)
    stride = np.concatenate(expanded, 0).astype(np.float32)
    if raw.shape[0] != grid.shape[0]:
        raise ValueError(f'expected {grid.shape[0]} anchors, got {raw.shape[0]}')
    out = raw.astype(np.float32).copy()
    out[:, :2] = (out[:, :2] + grid) * stride
    out[:, 2:4] = np.exp(out[:, 2:4]) * stride
    return out


def nms(boxes: np.ndarray, scores: np.ndarray, iou_thr: float) -> List[int]:
    x1, y1, x2, y2 = boxes.T
    areas = (x2 - x1) * (y2 - y1)
    order = scores.argsort()[::-1]
    keep = []
    while order.size > 0:
        i = order[0]
        keep.append(int(i))
        xx1 = np.maximum(x1[i], x1[order[1:]])
        yy1 = np.maximum(y1[i], y1[order[1:]])
        xx2 = np.minimum(x2[i], x2[order[1:]])
        yy2 = np.minimum(y2[i], y2[order[1:]])
        inter = np.maximum(0.0, xx2 - xx1) * np.maximum(0.0, yy2 - yy1)
        iou = inter / (areas[i] + areas[order[1:]] - inter + 1e-9)
        order = order[1:][iou <= iou_thr]
    return keep


def postprocess(decoded: np.ndarray, ratio: float, score_thr: float = 0.35,
                iou_thr: float = 0.45, classes=COCO_CLASSES) -> List[Detection]:
    obj = decoded[:, 4:5]
    cls_scores = decoded[:, 5:] * obj
    cls_ids = cls_scores.argmax(1)
    scores = cls_scores[np.arange(len(cls_ids)), cls_ids]
    m = scores >= score_thr
    if not m.any():
        return []
    b = decoded[m, :4]
    boxes = np.stack([b[:, 0] - b[:, 2] / 2, b[:, 1] - b[:, 3] / 2,
                      b[:, 0] + b[:, 2] / 2, b[:, 1] + b[:, 3] / 2], 1) / ratio
    scores, cls_ids = scores[m], cls_ids[m]
    dets = []
    for c in np.unique(cls_ids):  # class-wise NMS
        idx = np.where(cls_ids == c)[0]
        for k in nms(boxes[idx], scores[idx], iou_thr):
            i = idx[k]
            name = classes[c] if c < len(classes) else str(c)
            dets.append(Detection(name, float(scores[i]), *map(float, boxes[i])))
    dets.sort(key=lambda d: d.score, reverse=True)
    return dets


class OnnxDetector:

    def __init__(self, model_path: str, input_size=(416, 416), score_thr=0.35, num_threads=2):
        self.input_size = input_size
        self.score_thr = score_thr
        self.session = None
        self.error: Optional[str] = None
        if not model_path or not os.path.isfile(model_path):
            self.error = f'model not found: {model_path!r}'
            return
        try:
            import onnxruntime as ort
            opts = ort.SessionOptions()
            opts.intra_op_num_threads = num_threads
            self.session = ort.InferenceSession(model_path, opts, providers=['CPUExecutionProvider'])
            self.input_name = self.session.get_inputs()[0].name
        except Exception as e:  # noqa: BLE001 - report any load failure and degrade
            self.error = f'onnxruntime load failed: {e}'
            self.session = None

    @property
    def available(self) -> bool:
        return self.session is not None

    def detect(self, bgr: np.ndarray) -> List[Detection]:
        if not self.available:
            return []
        blob, ratio = letterbox(bgr, self.input_size)
        raw = self.session.run(None, {self.input_name: blob[None]})[0][0]
        return postprocess(decode_outputs(raw, self.input_size), ratio, self.score_thr)
