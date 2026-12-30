"""Preprocessing and NMS for the standard-operator RTMDet-tiny ONNX model."""

import cv2
import numpy as np


INPUT_SIZE = 640
SCORE_FLOOR = 0.001
NMS_IOU = 0.65
MAX_DETECTIONS = 100
MEAN = np.array([103.53, 116.28, 123.675], dtype=np.float32)
STD = np.array([57.375, 57.12, 58.395], dtype=np.float32)


def preprocess(bgr):
    """Return a normalized NCHW tensor and the real resize factors."""
    height, width = bgr.shape[:2]
    factor = min(INPUT_SIZE / width, INPUT_SIZE / height)
    scaled_w = max(1, int(width * factor + 0.5))
    scaled_h = max(1, int(height * factor + 0.5))
    if (scaled_w, scaled_h) != (width, height):
        bgr = cv2.resize(bgr, (scaled_w, scaled_h), interpolation=cv2.INTER_LINEAR)

    image = np.empty((1, 3, INPUT_SIZE, INPUT_SIZE), dtype=np.float32)
    for channel, (source, mean, std) in enumerate(zip(cv2.split(bgr), MEAN, STD)):
        plane = image[0, channel]
        # Letterboxing uses intensity 114 before the same float32 normalization.
        pad_value = (np.float32(114) - mean) / std
        plane[scaled_h:, :] = pad_value
        plane[:scaled_h, scaled_w:] = pad_value
        pixels = plane[:scaled_h, :scaled_w]
        np.subtract(source, mean, dtype=np.float32, out=pixels)
        np.divide(pixels, std, out=pixels)
    return image, (scaled_w / width, scaled_h / height)


def postprocess(raw, scale, image_shape):
    """Map raw input-space xyxy boxes back to the image and apply single-class NMS."""
    height, width = image_shape[:2]
    if raw.shape != (1, 8400, 5) or not np.isfinite(raw).all():
        raise ValueError(f"Invalid RTMDet outputs: {raw.shape}")
    candidates = raw[0]
    rows = candidates[candidates[:, 4] > SCORE_FLOOR].copy()
    rows[:, :4] /= np.array([*scale, *scale], dtype=np.float32)
    rows[:, (0, 2)] = np.clip(rows[:, (0, 2)], 0, width)
    rows[:, (1, 3)] = np.clip(rows[:, (1, 3)], 0, height)
    rows = rows[(rows[:, 2] > rows[:, 0]) & (rows[:, 3] > rows[:, 1])]
    if len(rows) == 0:
        return rows
    ranked = rows[np.argsort(-rows[:, 4], kind="stable")]
    limit = min(len(ranked), 512)
    # With ordinary greedy NMS, lower-scoring candidates cannot change the
    # retained prefix. Expand the prefix only until it fills the output cap.
    while True:
        subset = ranked[:limit]
        xywh = np.concatenate((subset[:, :2], subset[:, 2:4] - subset[:, :2]), axis=1)
        keep = cv2.dnn.NMSBoxes(xywh.tolist(), subset[:, 4].tolist(), SCORE_FLOOR, NMS_IOU)
        indices = np.asarray(keep, dtype=np.intp).reshape(-1)
        if len(indices) >= MAX_DETECTIONS or limit == len(ranked):
            return subset[indices[:MAX_DETECTIONS]]
        limit = min(limit * 2, len(ranked))
