# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""sensor_msgs/Image <-> numpy without cv_bridge (keeps the dependency surface small)."""

import numpy as np
from sensor_msgs.msg import Image

_CHANNELS = {'rgb8': 3, 'bgr8': 3, 'mono8': 1, 'rgba8': 4, 'bgra8': 4}


def image_to_bgr(msg: Image) -> np.ndarray:
    enc = msg.encoding.lower()
    if enc not in _CHANNELS:
        raise ValueError(f'unsupported encoding {msg.encoding}')
    ch = _CHANNELS[enc]
    buf = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    img = buf[:, :msg.width * ch].reshape(msg.height, msg.width, ch)
    if enc == 'rgb8':
        return img[:, :, ::-1].copy()
    if enc == 'bgr8':
        return img.copy()
    if enc == 'rgba8':
        return img[:, :, 2::-1].copy()
    if enc == 'bgra8':
        return img[:, :, :3].copy()
    return np.repeat(img, 3, axis=2)


def bgr_to_image(bgr: np.ndarray, header) -> Image:
    msg = Image()
    msg.header = header
    msg.height, msg.width = bgr.shape[:2]
    msg.encoding = 'bgr8'
    msg.step = msg.width * 3
    msg.data = np.ascontiguousarray(bgr).tobytes()
    return msg
