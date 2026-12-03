# Patch for Jetson PyTorch builds without distributed support
import transformers.integrations.fsdp as _fsdp
import transformers.generation.utils as _gu

_fsdp.is_fsdp_managed_module = lambda module: False
_gu.is_fsdp_managed_module = lambda module: False

import os
import sys
import time
import requests
import torch
import torchvision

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

IMAGE_SOURCE = sys.argv[1] if len(sys.argv) > 1 else \
    "https://ultralytics.com/images/bus.jpg"

MODELS_DIR = "/workspace/vlm/models"
YOLO_WEIGHTS = os.path.join(MODELS_DIR, "yolov8n.pt")
VLM_NAME = os.path.join(MODELS_DIR, "blip-large")

PROMPT = "Describe this image briefly."
CONF = 0.25
IMGSZ = 640
YOLO_HALF = True
MAX_NEW_TOKENS = 40
WARMUP = True
DEBUG = True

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

def load_image(src):
    if src.startswith("http"):
        response = requests.get(src, timeout=30)
        response.raise_for_status()
        from io import BytesIO
        return Image.open(BytesIO(response.content)).convert("RGB")
    return Image.open(src).convert("RGB")

# Load models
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

image = load_image(IMAGE_SOURCE)

def pipeline(img):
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

    return caption, label, crop, timings

# Warm-up run
if WARMUP:
    print("Running warm-up...")
    pipeline(image)

# Actual benchmark
print("Running benchmark...")
caption, label, crop, tm = pipeline(image)

crop.save("biggest_crop_blip.jpg")

print("\n========== BLIP-LARGE RESULTS ==========")
print(f"Model load time    : {load_time * 1000:.1f} ms")
print(f"Selected region    : {label}")
print(f"Caption            : {caption}")
print(f"YOLO time          : {tm['yolo'] * 1000:.1f} ms")
print(f"Crop time          : {tm['crop'] * 1000:.1f} ms")
print(f"BLIP-Large time    : {tm['vlm'] * 1000:.1f} ms")
print(f"TOTAL inference    : {tm['total'] * 1000:.1f} ms")

if HAS_CUDA:
    print(
        f"GPU memory allocated: "
        f"{torch.cuda.memory_allocated() / 1024**2:.1f} MB"
    )
    print(
        f"GPU memory reserved : "
        f"{torch.cuda.memory_reserved() / 1024**2:.1f} MB"
    )
    print(
        f"GPU peak allocated : "
        f"{torch.cuda.max_memory_allocated() / 1024**2:.1f} MB"
    )

print("Saved crop          : biggest_crop_blip.jpg")
print("========================================")
