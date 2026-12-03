# Patch for Jetson PyTorch builds without distributed support
import transformers.integrations.fsdp as _fsdp
import transformers.generation.utils as _gu

_fsdp.is_fsdp_managed_module = lambda module: False
_gu.is_fsdp_managed_module = lambda module: False

import os
import sys
import time
import argparse
import numpy as np
import torch
import torchvision

# pyrealsense2 was installed to a non-standard path
sys.path.append("/usr/local/OFF")
import pyrealsense2 as rs

# Run NMS on CPU if the CUDA NMS kernel is incompatible
_orig_nms = torchvision.ops.nms

def _cpu_nms(boxes, scores, iou_threshold):
    return _orig_nms(
        boxes.cpu(), scores.cpu(), iou_threshold
    ).to(boxes.device)

torchvision.ops.nms = _cpu_nms

from PIL import Image
from ultralytics import YOLO
from transformers import BlipProcessor, BlipForConditionalGeneration

# ---------------- Arguments ----------------
parser = argparse.ArgumentParser()
parser.add_argument("--live", action="store_true",
                    help="Keep capturing and captioning until Ctrl+C")
parser.add_argument("--interval", type=float, default=0.0,
                    help="Seconds to wait between captures in --live mode")
parser.add_argument("--width", type=int, default=640)
parser.add_argument("--height", type=int, default=480)
parser.add_argument("--fps", type=int, default=30)
args = parser.parse_args()

MODELS_DIR = "/workspace/models"
YOLO_WEIGHTS = os.path.join(MODELS_DIR, "yolov8n.pt")
VLM_NAME = os.path.join(MODELS_DIR, "blip-large")

PROMPT = "Describe this image briefly."
CONF = 0.25
IMGSZ = 640
YOLO_HALF = True
MAX_NEW_TOKENS = 40
WARMUP = True
DEBUG = True
CAMERA_WARMUP_FRAMES = 30   # lets auto-exposure settle

for p in (YOLO_WEIGHTS, VLM_NAME):
    if not os.path.exists(p):
        sys.exit(f"Missing model path: {p}")

HAS_CUDA = torch.cuda.is_available()
YOLO_DEVICE = 0 if HAS_CUDA else "cpu"
VLM_DEVICE = "cuda" if HAS_CUDA else "cpu"
VLM_DTYPE = torch.float16 if HAS_CUDA else torch.float32

print("CUDA available:", HAS_CUDA)
if HAS_CUDA:
    print("GPU:", torch.cuda.get_device_name(0))

def sync():
    if HAS_CUDA:
        torch.cuda.synchronize()

# ---------------- Load models ----------------
t0 = time.perf_counter()

print("Loading YOLO...")
yolo = YOLO(YOLO_WEIGHTS)

print("Loading BLIP processor...")
processor = BlipProcessor.from_pretrained(VLM_NAME)

print("Loading BLIP-Large model...")
vlm = BlipForConditionalGeneration.from_pretrained(
    VLM_NAME,
    torch_dtype=VLM_DTYPE,
    low_cpu_mem_usage=True
)

vlm = vlm.to(VLM_DEVICE)
vlm.eval()

sync()
load_time = time.perf_counter() - t0

print("Model device:", next(vlm.parameters()).device)

# ---------------- RealSense setup ----------------
print("Starting RealSense camera...")
rs_pipe = rs.pipeline()
rs_cfg = rs.config()
rs_cfg.enable_stream(rs.stream.color, args.width, args.height,
                     rs.format.rgb8, args.fps)
rs_cfg.enable_stream(rs.stream.depth, args.width, args.height,
                     rs.format.z16, args.fps)

try:
    profile = rs_pipe.start(rs_cfg)
except RuntimeError as e:
    sys.exit(
        f"Could not start camera: {e}\n"
        "Check that no other program is using it "
        "(run: jobs; ps aux | grep -i realsense)"
    )

depth_scale = profile.get_device().first_depth_sensor().get_depth_scale()
align = rs.align(rs.stream.color)

def capture():
    """Return (PIL RGB image, depth array in meters) from the camera."""
    frames = align.process(rs_pipe.wait_for_frames())
    color = frames.get_color_frame()
    depth = frames.get_depth_frame()
    if not color or not depth:
        raise RuntimeError("Got an incomplete frame from the camera")
    img = Image.fromarray(np.asanyarray(color.get_data()), "RGB")
    depth_m = np.asanyarray(depth.get_data()).astype(np.float32) * depth_scale
    return img, depth_m

def box_distance(depth_m, x1, y1, x2, y2):
    """Median depth (m) of the central part of a box, ignoring zeros."""
    w, h = x2 - x1, y2 - y1
    cx1, cx2 = x1 + int(w * 0.4), x2 - int(w * 0.4)
    cy1, cy2 = y1 + int(h * 0.4), y2 - int(h * 0.4)
    patch = depth_m[max(cy1, 0):max(cy2, cy1 + 1),
                    max(cx1, 0):max(cx2, cx1 + 1)]
    patch = patch[patch > 0]
    return float(np.median(patch)) if patch.size else None

def pipeline(img, depth_m):
    timings = {}
    sync()
    t_total = time.perf_counter()

    # 1. YOLO object detection
    t = time.perf_counter()

    results = yolo.predict(
        img,
        conf=CONF,
        imgsz=IMGSZ,
        device=YOLO_DEVICE,
        half=YOLO_HALF and HAS_CUDA,
        verbose=False
    )

    sync()
    timings["yolo"] = time.perf_counter() - t

    # 2. Select the largest detected object
    t = time.perf_counter()

    boxes = results[0].boxes
    n_boxes = 0 if boxes is None else len(boxes)

    if DEBUG:
        print(
            f"[debug] detections: {n_boxes}",
            boxes.conf.cpu().tolist() if n_boxes else ""
        )

    crop = img
    label = "full image (no detections)"
    distance = None

    if n_boxes > 0:
        xyxy = boxes.xyxy.cpu().numpy()
        areas = (
            (xyxy[:, 2] - xyxy[:, 0]) *
            (xyxy[:, 3] - xyxy[:, 1])
        )

        i = int(areas.argmax())
        x1, y1, x2, y2 = [int(v) for v in xyxy[i]]

        crop = img.crop((x1, y1, x2, y2))
        class_id = int(boxes.cls[i])

        label = (
            f"{results[0].names[class_id]} "
            f"box ({x1},{y1},{x2},{y2})"
        )
        distance = box_distance(depth_m, x1, y1, x2, y2)

    timings["crop"] = time.perf_counter() - t

    # 3. BLIP-Large image captioning
    t = time.perf_counter()

    inputs = processor(
        images=crop,
        return_tensors="pt"
    )

    inputs = {
        k: v.to(VLM_DEVICE)
        for k, v in inputs.items()
    }

    # Match the model dtype (fp16 on GPU) for pixel values
    inputs["pixel_values"] = inputs["pixel_values"].to(VLM_DTYPE)

    with torch.inference_mode():
        out = vlm.generate(
            **inputs,
            max_new_tokens=MAX_NEW_TOKENS,
            do_sample=False
        )

    sync()

    caption = processor.decode(
        out[0],
        skip_special_tokens=True
    ).strip()

    timings["vlm"] = time.perf_counter() - t
    timings["total"] = time.perf_counter() - t_total

    return caption, label, crop, distance, timings

def report(caption, label, distance, tm, show_load=False):
    print("\n========== BLIP-LARGE RESULTS (RealSense) ==========")
    if show_load:
        print(f"Model load time    : {load_time * 1000:.1f} ms")
    print(f"Selected region    : {label}")
    if distance is not None:
        print(f"Object distance    : {distance:.2f} m")
    print(f"Caption            : {caption}")
    print(f"YOLO time          : {tm['yolo'] * 1000:.1f} ms")
    print(f"Crop time          : {tm['crop'] * 1000:.1f} ms")
    print(f"BLIP-Large time    : {tm['vlm'] * 1000:.1f} ms")
    print(f"TOTAL inference    : {tm['total'] * 1000:.1f} ms")
    if HAS_CUDA:
        print(f"GPU memory allocated: "
              f"{torch.cuda.memory_allocated() / 1024**2:.1f} MB")
        print(f"GPU memory reserved : "
              f"{torch.cuda.memory_reserved() / 1024**2:.1f} MB")
        print(f"GPU peak allocated : "
              f"{torch.cuda.max_memory_allocated() / 1024**2:.1f} MB")
    print("====================================================")

try:
    # Let auto-exposure settle
    print(f"Warming up camera ({CAMERA_WARMUP_FRAMES} frames)...")
    for _ in range(CAMERA_WARMUP_FRAMES):
        rs_pipe.wait_for_frames()

    # Warm-up model run (first CUDA call is slow)
    if WARMUP:
        print("Running model warm-up...")
        img, depth_m = capture()
        pipeline(img, depth_m)

    first = True
    while True:
        img, depth_m = capture()
        img.save("captured_frame.jpg")

        caption, label, crop, distance, tm = pipeline(img, depth_m)
        crop.save("biggest_crop_blip.jpg")

        report(caption, label, distance, tm, show_load=first)
        print("Saved frame         : captured_frame.jpg")
        print("Saved crop          : biggest_crop_blip.jpg")
        first = False

        if not args.live:
            break
        if args.interval > 0:
            time.sleep(args.interval)

except KeyboardInterrupt:
    print("\nStopped by user.")
finally:
    rs_pipe.stop()
    print("Camera released.")
