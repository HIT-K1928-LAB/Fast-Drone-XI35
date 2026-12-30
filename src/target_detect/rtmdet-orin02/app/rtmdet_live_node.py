#!/usr/bin/env python3
"""Run RTMDet-tiny on the Hikrobot RGB stream and publish a compact JPEG."""

import argparse
import json
from pathlib import Path
import threading
import time

import cv2
import numpy as np
import rospy
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Float32, Header, String
import tensorrt as trt
import torch

from rtmdet_edge_io import INPUT_SIZE, postprocess, preprocess


INPUT_TOPIC = "/hikrobot_camera/rgb"
PREVIEW_WIDTH = 640
JPEG_QUALITY = 30
OUTPUT_TOPIC = "/rtmdet_tiny/annotated/compressed"
STATS_TOPIC = "/rtmdet_tiny/stats"
GPU_TOPIC = "/rtmdet_tiny/gpu_usage"
GPU_LOAD_PATH = Path("/sys/devices/gpu.0/load")
CONFIDENCE = 0.41358643770217896
REPORT_INTERVAL = 5.0


class Runtime:
    def __init__(self, engine_file):
        self.logger = trt.Logger(trt.Logger.WARNING)
        trt.init_libnvinfer_plugins(self.logger, "")
        self.runtime = trt.Runtime(self.logger)
        self.engine = self.runtime.deserialize_cuda_engine(engine_file.read_bytes())
        if self.engine is None:
            raise RuntimeError(f"Cannot load TensorRT engine {engine_file}")
        self.context = self.engine.create_execution_context()
        if self.context is None or self.engine.num_bindings != 2:
            raise RuntimeError("Expected one TensorRT input and one output")
        self.bindings = [0] * self.engine.num_bindings
        self.input = self.allocate("images", (1, 3, INPUT_SIZE, INPUT_SIZE), is_input=True)
        self.output = self.allocate("detections", (1, 8400, 5), is_input=False)

    def allocate(self, name, expected_shape, is_input):
        index = self.engine.get_binding_index(name)
        if (
            index < 0
            or self.engine.binding_is_input(index) != is_input
            or tuple(self.context.get_binding_shape(index)) != expected_shape
            or self.engine.get_binding_dtype(index) != trt.DataType.FLOAT
        ):
            raise RuntimeError(f"Unexpected TensorRT binding {name}, expected FP32 {expected_shape}")
        buffer = torch.empty(expected_shape, device="cuda", dtype=torch.float32)
        self.bindings[index] = buffer.data_ptr()
        return buffer

    def __call__(self, image):
        self.input.copy_(torch.from_numpy(image))
        stream = torch.cuda.current_stream()
        if not self.context.execute_async_v2(self.bindings, stream.cuda_stream):
            raise RuntimeError("TensorRT execution failed")
        return self.output.cpu().numpy()


def bgr_image(message):
    if message.encoding not in ("rgb8", "bgr8"):
        raise ValueError(f"Unsupported camera encoding {message.encoding}")
    pixels = np.ndarray(
        (message.height, message.width, 3), dtype=np.uint8,
        buffer=message.data, strides=(message.step, 3, 1),
    )
    if message.encoding == "rgb8":
        return cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)
    return pixels.copy()


def annotated_jpeg(frame, boxes, header):
    source_height, source_width = frame.shape[:2]
    height, width = source_height, source_width
    if source_width > PREVIEW_WIDTH:
        width = PREVIEW_WIDTH
        height = max(1, round(source_height * width / source_width))
        frame = cv2.resize(frame, (width, height), interpolation=cv2.INTER_AREA)
    scale = np.array([width / source_width, height / source_height] * 2)
    color = (60, 240, 60)
    for *coordinates, score in boxes:
        x1, y1, x2, y2 = np.clip(
            np.rint(np.asarray(coordinates) * scale).astype(int), 0, [width - 1, height - 1] * 2,
        )
        cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
        label = f"drone {score:.2f}"
        cv2.putText(frame, label, (x1, max(13, y1 - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3)
        cv2.putText(frame, label, (x1, max(13, y1 - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)
    ok, encoded = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
    if not ok:
        raise RuntimeError("JPEG encoding failed")
    return CompressedImage(
        header=Header(stamp=header.stamp, frame_id=header.frame_id),
        format="bgr8; jpeg compressed bgr8", data=encoded.tobytes(),
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--engine", required=True, type=Path)
    parser.add_argument("--confidence", type=float, default=CONFIDENCE)
    args = parser.parse_args(rospy.myargv()[1:])
    if not 0 <= args.confidence <= 1:
        parser.error("--confidence must be between 0 and 1")

    rospy.init_node("orin06_rtmdet_tiny")
    cv2.setNumThreads(1)
    torch.set_num_threads(2)
    if not torch.cuda.is_available():
        raise RuntimeError("CUDA is unavailable in fd_runtime")
    detector = Runtime(args.engine)
    publisher = rospy.Publisher(OUTPUT_TOPIC, CompressedImage, queue_size=1, tcp_nodelay=True)
    stats_publisher = rospy.Publisher(STATS_TOPIC, String, queue_size=8, latch=True)
    gpu_publisher = rospy.Publisher(GPU_TOPIC, Float32, queue_size=4)

    def publish_gpu_usage(_event):
        try:
            load = int(GPU_LOAD_PATH.read_text(encoding="ascii"))
            if not 0 <= load <= 1000:
                raise ValueError(f"GPU load out of range: {load}")
        except (OSError, ValueError) as error:
            rospy.logwarn_throttle(30.0, f"Cannot read GPU usage from {GPU_LOAD_PATH}: {error}")
            return
        # Jetson reports the whole-GPU load in permille.
        gpu_publisher.publish(Float32(data=load / 10.0))

    available = threading.Condition()
    latest = preview = preview_error = None
    finished = False
    received = overwritten = 0
    processed = preview_overwritten = published = 0
    samples = {
        "preprocess": [],
        "inference": [],
        "postprocess": [],
        "detect": [],
        "preview_work": [],
        "preview": [],
    }

    def receive(message):
        nonlocal latest, received, overwritten
        received_at = time.monotonic()
        with available:
            received += 1
            if latest is not None:
                overwritten += 1
            latest = (message, received_at)
            available.notify_all()

    def publish_preview():
        nonlocal preview, preview_error, published
        try:
            while True:
                with available:
                    available.wait_for(lambda: preview is not None or finished or rospy.is_shutdown())
                    if finished or rospy.is_shutdown():
                        return
                    frame, boxes, header, received_at = preview
                    preview = None
                started = time.monotonic()
                publisher.publish(annotated_jpeg(frame, boxes, header))
                now = time.monotonic()
                with available:
                    published += 1
                    samples["preview_work"].append((now - started) * 1000)
                    samples["preview"].append((now - received_at) * 1000)
        except Exception as error:
            with available:
                preview_error = error
                available.notify_all()

    def wake():
        with available:
            available.notify_all()

    rospy.on_shutdown(wake)
    subscription = rospy.Subscriber(
        INPUT_TOPIC, Image, receive, queue_size=1, buff_size=2**22, tcp_nodelay=True,
    )
    rospy.loginfo(
        "RTMDet-tiny %d / TensorRT %s / confidence %.4f | %s | %s -> %s",
        INPUT_SIZE, trt.__version__, args.confidence, args.engine, INPUT_TOPIC, OUTPUT_TOPIC,
    )
    worker = threading.Thread(target=publish_preview, name="rtmdet-preview", daemon=True)
    worker.start()
    last_processed = last_published = 0
    last_report = time.monotonic()
    gpu_timer = rospy.Timer(rospy.Duration(1.0), publish_gpu_usage)
    try:
        while not rospy.is_shutdown():
            with available:
                if not available.wait_for(
                    lambda: latest is not None or preview_error is not None or rospy.is_shutdown(),
                    timeout=8,
                ):
                    raise RuntimeError(f"No RGB frame received on {INPUT_TOPIC} for 8 seconds")
                if preview_error is not None:
                    raise RuntimeError("Annotated preview failed") from preview_error
                if rospy.is_shutdown():
                    break
                message, received_at = latest
                latest = None

            started = time.monotonic()
            frame = bgr_image(message)
            image, scale = preprocess(frame)
            preprocessed_at = time.monotonic()
            raw = detector(image)
            inference_at = time.monotonic()
            boxes = postprocess(raw, scale, frame.shape)
            boxes = boxes[boxes[:, 4] >= args.confidence]
            now = time.monotonic()
            processed += 1
            with available:
                if preview is not None:
                    preview_overwritten += 1
                preview = (frame, boxes, message.header, received_at)
                samples["preprocess"].append((preprocessed_at - started) * 1000)
                samples["inference"].append((inference_at - preprocessed_at) * 1000)
                samples["postprocess"].append((now - inference_at) * 1000)
                samples["detect"].append((now - received_at) * 1000)
                available.notify_all()
                elapsed = now - last_report
                if elapsed < REPORT_INTERVAL:
                    continue
                window = {name: values[:] for name, values in samples.items()}
                for values in samples.values():
                    values.clear()
                stats = dict(
                    engine=str(args.engine), confidence=args.confidence, window_s=elapsed,
                    source_stamp_ns=message.header.stamp.to_nsec(), received=received,
                    processed=processed, detection_overwritten=overwritten,
                    annotated_published=published, preview_overwritten=preview_overwritten,
                    detection_fps=(processed - last_processed) / elapsed,
                    annotated_fps=(published - last_published) / elapsed,
                )
                last_report, last_processed, last_published = now, processed, published
            stats["p95_ms"] = {
                name: round(float(np.percentile(values, 95)), 2) if values else None
                for name, values in window.items()
            }
            serialized = json.dumps(stats, allow_nan=False)
            stats_publisher.publish(String(data=serialized))
            rospy.loginfo("RTMDet %s", serialized)
    finally:
        gpu_timer.shutdown()
        subscription.unregister()
        with available:
            finished = True
            available.notify_all()
        worker.join(timeout=2)


if __name__ == "__main__":
    main()
