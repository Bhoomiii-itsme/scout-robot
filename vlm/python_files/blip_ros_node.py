#!/usr/bin/env python3
"""YOLOv8 + BLIP-Large ROS 2 node using the camera topics from scout_slam.

Subscribes:
  /camera/color/image_raw
  /camera/aligned_depth_to_color/image_raw

It does not open RealSense directly. Requires ROS 2 Humble, cv_bridge,
message_filters, sensor_msgs, and the same Python ML packages/models as before.
"""

# Patch for Jetson PyTorch builds without distributed support
import transformers.integrations.fsdp as _fsdp
import transformers.generation.utils as _gu
_fsdp.is_fsdp_managed_module = lambda module: False
_gu.is_fsdp_managed_module = lambda module: False

import argparse
import os
import sys
import time
import threading
import numpy as np
import torch
import torchvision
from PIL import Image
from ultralytics import YOLO
from transformers import BlipProcessor, BlipForConditionalGeneration

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image as ImageMsg
from std_msgs.msg import String
from cv_bridge import CvBridge
from message_filters import Subscriber, ApproximateTimeSynchronizer

# Run NMS on CPU if the CUDA NMS kernel is incompatible
_orig_nms = torchvision.ops.nms
def _cpu_nms(boxes, scores, iou_threshold):
    return _orig_nms(boxes.cpu(), scores.cpu(), iou_threshold).to(boxes.device)
torchvision.ops.nms = _cpu_nms

MODELS_DIR = "/workspace/models"
YOLO_WEIGHTS = os.path.join(MODELS_DIR, "yolov8n.pt")
VLM_NAME = os.path.join(MODELS_DIR, "blip-large")
CONF = 0.25
IMGSZ = 640
YOLO_HALF = True
MAX_NEW_TOKENS = 40
WARMUP = True
DEBUG = True


def load_models():
    for path in (YOLO_WEIGHTS, VLM_NAME):
        if not os.path.exists(path):
            raise FileNotFoundError(f"Missing model path: {path}")

    has_cuda = torch.cuda.is_available()
    yolo_device = 0 if has_cuda else "cpu"
    vlm_device = "cuda" if has_cuda else "cpu"
    vlm_dtype = torch.float16 if has_cuda else torch.float32
    print("CUDA available:", has_cuda, flush=True)
    if has_cuda:
        print("GPU:", torch.cuda.get_device_name(0), flush=True)

    print("Loading YOLO...", flush=True)
    yolo = YOLO(YOLO_WEIGHTS)
    print("Loading BLIP processor...", flush=True)
    processor = BlipProcessor.from_pretrained(VLM_NAME)
    print("Loading BLIP-Large model...", flush=True)
    vlm = BlipForConditionalGeneration.from_pretrained(
        VLM_NAME, torch_dtype=vlm_dtype, low_cpu_mem_usage=True
    ).to(vlm_device)
    vlm.eval()
    if has_cuda:
        torch.cuda.synchronize()
    print("Model device:", next(vlm.parameters()).device, flush=True)
    return yolo, processor, vlm, has_cuda, yolo_device, vlm_device, vlm_dtype


def depth_to_metres(array, encoding):
    # RealSense ROS depth is usually 16UC1 in millimetres; 32FC1 is metres.
    if encoding == "16UC1" or array.dtype == np.uint16:
        return array.astype(np.float32) * 0.001
    if encoding == "32FC1" or np.issubdtype(array.dtype, np.floating):
        return array.astype(np.float32)
    raise ValueError(f"Unsupported depth encoding {encoding!r}, dtype={array.dtype}")


def box_distance(depth_m, x1, y1, x2, y2):
    h_img, w_img = depth_m.shape[:2]
    x1, x2 = max(0, min(int(x1), w_img - 1)), max(1, min(int(x2), w_img))
    y1, y2 = max(0, min(int(y1), h_img - 1)), max(1, min(int(y2), h_img))
    if x2 <= x1 or y2 <= y1:
        return None
    w, h = x2 - x1, y2 - y1
    cx1, cx2 = x1 + int(w * 0.4), x2 - int(w * 0.4)
    cy1, cy2 = y1 + int(h * 0.4), y2 - int(h * 0.4)
    patch = depth_m[max(cy1, 0):max(cy2, cy1 + 1),
                    max(cx1, 0):max(cx2, cx1 + 1)]
    patch = patch[np.isfinite(patch) & (patch > 0)]
    return float(np.median(patch)) if patch.size else None


class ScoutVLMNode(Node):
    def __init__(self, interval=10.0, once=False):
        super().__init__("scout_vlm_blip")
        self.interval = max(0.1, float(interval))
        self.once = once
        self.bridge = CvBridge()
        self.caption_pub = self.create_publisher(String, "/vlm/caption", 10)
        self.get_logger().info("Loading YOLO and BLIP-Large models...")
        t0 = time.perf_counter()
        (self.yolo, self.processor, self.vlm, self.has_cuda, self.yolo_device,
         self.vlm_device, self.vlm_dtype) = load_models()
        self.load_time = time.perf_counter() - t0

        # Keep only the latest synchronized pair; don't accumulate a backlog.
        self.lock = threading.Lock()
        self.latest_pair = None
        self.new_pair = threading.Event()
        self.stopping = threading.Event()
        self.first_result = True

        self.rgb_sub = Subscriber(self, ImageMsg, "/camera/color/image_raw")
        self.depth_sub = Subscriber(
            self, ImageMsg, "/camera/aligned_depth_to_color/image_raw"
        )
        self.sync = ApproximateTimeSynchronizer(
            [self.rgb_sub, self.depth_sub], queue_size=5, slop=0.20
        )
        self.sync.registerCallback(self.image_callback)

        self.get_logger().info(
            "Subscribed to scout_slam RGB and aligned-depth topics; waiting for frames."
        )
        self.worker = threading.Thread(target=self.inference_loop, daemon=True)
        self.worker.start()

    def image_callback(self, rgb_msg, depth_msg):
        try:
            rgb = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding="rgb8")
            depth_raw = self.bridge.imgmsg_to_cv2(
                depth_msg, desired_encoding="passthrough"
            )
            depth_m = depth_to_metres(np.asarray(depth_raw), depth_msg.encoding)
            if depth_m.shape[:2] != rgb.shape[:2]:
                self.get_logger().warning(
                    f"RGB/depth dimensions differ: {rgb.shape[:2]} vs {depth_m.shape[:2]}"
                )
                return
            image = Image.fromarray(np.ascontiguousarray(rgb), "RGB")
            with self.lock:
                self.latest_pair = (image, depth_m)
            self.new_pair.set()
        except Exception as exc:
            self.get_logger().error(f"Camera message conversion failed: {exc}")

    def cuda_sync(self):
        if self.has_cuda:
            torch.cuda.synchronize()

    def pipeline(self, img, depth_m):
        timings = {}
        self.cuda_sync()
        total_start = time.perf_counter()

        t = time.perf_counter()
        results = self.yolo.predict(
            img, conf=CONF, imgsz=IMGSZ, device=self.yolo_device,
            half=YOLO_HALF and self.has_cuda, verbose=False
        )
        self.cuda_sync()
        timings["yolo"] = time.perf_counter() - t

        t = time.perf_counter()
        boxes = results[0].boxes
        n_boxes = 0 if boxes is None else len(boxes)
        if DEBUG:
            print("[debug] detections:", n_boxes,
                  boxes.conf.cpu().tolist() if n_boxes else "", flush=True)

        crop, label, distance = img, "full image (no detections)", None
        if n_boxes:
            xyxy = boxes.xyxy.cpu().numpy()
            areas = (xyxy[:, 2] - xyxy[:, 0]) * (xyxy[:, 3] - xyxy[:, 1])
            i = int(areas.argmax())
            x1, y1, x2, y2 = [int(v) for v in xyxy[i]]
            crop = img.crop((x1, y1, x2, y2))
            class_id = int(boxes.cls[i])
            label = f"{results[0].names[class_id]} box ({x1},{y1},{x2},{y2})"
            distance = box_distance(depth_m, x1, y1, x2, y2)
        timings["crop"] = time.perf_counter() - t

        t = time.perf_counter()
        inputs = self.processor(images=crop, return_tensors="pt")
        inputs = {k: v.to(self.vlm_device) for k, v in inputs.items()}
        inputs["pixel_values"] = inputs["pixel_values"].to(self.vlm_dtype)
        with torch.inference_mode():
            out = self.vlm.generate(
                **inputs, max_new_tokens=MAX_NEW_TOKENS, do_sample=False
            )
        self.cuda_sync()
        caption = self.processor.decode(out[0], skip_special_tokens=True).strip()
        timings["vlm"] = time.perf_counter() - t
        timings["total"] = time.perf_counter() - total_start
        return caption, label, crop, distance, timings

    def report(self, caption, label, distance, tm):
        print("\n========== BLIP-LARGE RESULTS (ROS RealSense) ==========")
        if self.first_result:
            print(f"Model load time    : {self.load_time * 1000:.1f} ms")
        print(f"Selected region    : {label}")
        if distance is not None:
            print(f"Object distance    : {distance:.2f} m")
        print(f"Caption            : {caption}")
        print(f"YOLO time          : {tm['yolo'] * 1000:.1f} ms")
        print(f"Crop time          : {tm['crop'] * 1000:.1f} ms")
        print(f"BLIP-Large time    : {tm['vlm'] * 1000:.1f} ms")
        print(f"TOTAL inference    : {tm['total'] * 1000:.1f} ms")
        if self.has_cuda:
            print(f"GPU memory allocated: {torch.cuda.memory_allocated()/1024**2:.1f} MB")
            print(f"GPU memory reserved : {torch.cuda.memory_reserved()/1024**2:.1f} MB")
            print(f"GPU peak allocated : {torch.cuda.max_memory_allocated()/1024**2:.1f} MB")
        print("========================================================", flush=True)
        self.first_result = False

    def inference_loop(self):
        warmed_up = not WARMUP
        next_run = time.monotonic()
        while not self.stopping.is_set():
            self.new_pair.wait(timeout=0.5)
            if self.stopping.is_set():
                break
            if not self.new_pair.is_set():
                continue
            with self.lock:
                pair = self.latest_pair
                self.new_pair.clear()
            if pair is None:
                continue

            if not warmed_up:
                try:
                    self.get_logger().info("Running model warm-up on first camera pair...")
                    self.pipeline(*pair)
                except Exception as exc:
                    self.get_logger().error(f"Warm-up failed: {exc}")
                warmed_up = True
                next_run = time.monotonic()
                if self.once:
                    continue

            wait = next_run - time.monotonic()
            if wait > 0:
                self.stopping.wait(wait)
                if self.stopping.is_set():
                    break
                with self.lock:
                    pair = self.latest_pair
                    self.new_pair.clear()
                if pair is None:
                    continue

            try:
                img, depth_m = pair
                img.save("captured_frame.jpg")
                caption, label, crop, distance, tm = self.pipeline(img, depth_m)
                crop.save("biggest_crop_blip.jpg")
                self.report(caption, label, distance, tm)
                result_msg = String()
                distance_text = f"{distance:.2f}" if distance is not None else "unknown"
                result_msg.data = f"caption={caption}; object={label}; distance_m={distance_text}"
                self.caption_pub.publish(result_msg)
                print("Published result    : /vlm/caption")
                print("Saved frame         : captured_frame.jpg")
                print("Saved crop          : biggest_crop_blip.jpg", flush=True)
                if self.once:
                    self.stopping.set()
                    rclpy.shutdown()
                    return
                next_run = max(next_run + self.interval, time.monotonic())
            except Exception as exc:
                self.get_logger().error(f"Inference failed: {exc}")
                next_run = time.monotonic() + self.interval

    def destroy_node(self):
        self.stopping.set()
        self.new_pair.set()
        if self.worker.is_alive():
            self.worker.join(timeout=3.0)
        super().destroy_node()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--interval", type=float, default=10.0,
                        help="Seconds between inference starts (default 10)")
    parser.add_argument("--once", action="store_true",
                        help="Run one inference and exit")
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = None
    try:
        node = ScoutVLMNode(interval=args.interval, once=args.once)
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\nStopped by user.", flush=True)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
