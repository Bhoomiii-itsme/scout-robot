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

from PIL import Image
from ultralytics import YOLO
from transformers import AutoModelForCausalLM, AutoTokenizer


_orig_nms = torchvision.ops.nms


def _cpu_nms(boxes, scores, iou_threshold):
    return _orig_nms(
        boxes.cpu(),
        scores.cpu(),
        iou_threshold
    ).to(boxes.device)


torchvision.ops.nms = _cpu_nms


def mem_line():
    info = {}

    with open("/proc/meminfo") as f:
        for line in f:
            k, v = line.split(":")
            info[k] = int(v.split()[0]) // 1024

    return (
        f"free={info['MemFree']}MB  "
        f"cache={info['Cached']}MB  "
        f"available={info['MemAvailable']}MB"
    )


def drop_caches():
    print("[mem] before:", mem_line())

    try:
        os.sync()

        with open("/proc/sys/vm/drop_caches", "w") as f:
            f.write("3")

        with open("/proc/sys/vm/compact_memory", "w") as f:
            f.write("1")

        print("[mem] after :", mem_line())

    except Exception as e:
        print(f"[mem] could not drop caches ({e}).")
        print("Run with suitable privileges or drop caches on the host.")


IMAGE_SOURCE = (
    sys.argv[1]
    if len(sys.argv) > 1
    else "https://ultralytics.com/images/bus.jpg"
)

MODELS_DIR = "/workspace/models"
YOLO_WEIGHTS = os.path.join(MODELS_DIR, "yolov8n.pt")
MOONDREAM_DIR = os.path.join(MODELS_DIR, "moondream2")

PROMPT = "Describe the main object in this image briefly."
CONF = 0.25
IMGSZ = 640
YOLO_HALF = True
WARMUP = True
DEBUG = True

for p in (YOLO_WEIGHTS, MOONDREAM_DIR):
    if not os.path.exists(p):
        sys.exit(f"Missing model path: {p}")

HAS_CUDA = torch.cuda.is_available()

YOLO_DEVICE = 0 if HAS_CUDA else "cpu"
VLM_DEVICE = "cuda" if HAS_CUDA else "cpu"
VLM_DTYPE = torch.float16 if HAS_CUDA else torch.float32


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


def gpu_memory():
    if not HAS_CUDA:
        return "CUDA unavailable"

    allocated = torch.cuda.memory_allocated() / (1024 ** 2)
    reserved = torch.cuda.memory_reserved() / (1024 ** 2)
    peak = torch.cuda.max_memory_allocated() / (1024 ** 2)

    return (
        f"allocated={allocated:.1f}MB  "
        f"reserved={reserved:.1f}MB  "
        f"peak={peak:.1f}MB"
    )


drop_caches()

t0 = time.perf_counter()

print("Loading Moondream2 tokenizer...")

tokenizer = AutoTokenizer.from_pretrained(
    MOONDREAM_DIR,
    trust_remote_code=True
)

print("Loading Moondream2 model...")

moondream = AutoModelForCausalLM.from_pretrained(
    MOONDREAM_DIR,
    trust_remote_code=True,
    torch_dtype=VLM_DTYPE,
    low_cpu_mem_usage=True
)

moondream = moondream.to(VLM_DEVICE)
moondream.eval()

print("Moondream2 device:", next(moondream.parameters()).device)

print("Loading YOLO...")

yolo = YOLO(YOLO_WEIGHTS)

sync()

load_time = time.perf_counter() - t0

print("[mem] after load:", mem_line())
print("[gpu] after load:", gpu_memory())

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
            (xyxy[:, 2] - xyxy[:, 0])
            * (xyxy[:, 3] - xyxy[:, 1])
        )

        i = int(areas.argmax())

        x1, y1, x2, y2 = [
            int(v) for v in xyxy[i]
        ]

        crop = img.crop((x1, y1, x2, y2))

        class_id = int(boxes.cls[i])

        label = (
            f"{results[0].names[class_id]} "
            f"box ({x1},{y1},{x2},{y2})"
        )

    timings["crop"] = time.perf_counter() - t

    # 3. Encode the crop using Moondream2

    sync()
    t = time.perf_counter()

    with torch.inference_mode():
        encoded_image = moondream.encode_image(crop)

        answer = moondream.answer_question(
            encoded_image,
            PROMPT,
            tokenizer
        )

    sync()

    timings["vlm"] = time.perf_counter() - t

    timings["total"] = time.perf_counter() - t_total

    return answer, label, crop, timings


if WARMUP:
    print("\nRunning warm-up inference...")

    pipeline(image)

    if HAS_CUDA:
        torch.cuda.reset_peak_memory_stats()

    print("[mem] after warm-up:", mem_line())
    print("[gpu] after warm-up:", gpu_memory())


print("\nRunning benchmark...")

caption, label, crop, tm = pipeline(image)

crop.save("biggest_crop.jpg")

print("\n========== RESULTS ==========")

print(f"Model load time    : {load_time * 1000:.1f} ms")
print(f"Selected region    : {label}")
print(f"Caption            : {caption}")

print(f"YOLO time (GPU)    : {tm['yolo'] * 1000:.1f} ms")
print(f"Crop time          : {tm['crop'] * 1000:.1f} ms")
print(f"Moondream2 time    : {tm['vlm'] * 1000:.1f} ms")
print(f"TOTAL inference    : {tm['total'] * 1000:.1f} ms")

print("\nSystem memory:")
print(mem_line())

print("\nGPU memory:")
print(gpu_memory())

print("\nSaved crop: biggest_crop.jpg")
