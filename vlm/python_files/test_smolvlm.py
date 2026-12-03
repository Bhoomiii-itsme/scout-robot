# Patch for Jetson PyTorch builds without distributed support
import transformers.integrations.fsdp as _fsdp
import transformers.generation.utils as _gu
_fsdp.is_fsdp_managed_module = lambda module: False
_gu.is_fsdp_managed_module = lambda module: False

import os, sys, time, requests
import torch
import torchvision

# Run only NMS on CPU (torchvision's CUDA NMS kernel doesn't match this GPU)
_orig_nms = torchvision.ops.nms
def _cpu_nms(boxes, scores, iou_threshold):
    return _orig_nms(boxes.cpu(), scores.cpu(), iou_threshold).to(boxes.device)
torchvision.ops.nms = _cpu_nms

from PIL import Image
from ultralytics import YOLO
from transformers import AutoConfig, AutoProcessor, AutoModelForVision2Seq

# ---------- config ----------
IMAGE_SOURCE = sys.argv[1] if len(sys.argv) > 1 else \
    "https://ultralytics.com/images/bus.jpg"   # local path or URL
MODELS_DIR = "/workspace/models"
YOLO_WEIGHTS = os.path.join(MODELS_DIR, "yolov8n.pt")
VLM_NAME = os.path.join(MODELS_DIR, "smolvlm")
PROMPT = "Describe this image briefly."
CONF = 0.25            # try 0.1 if nothing is detected
IMGSZ = 640            # lower (e.g. 320) for more speed / less memory
YOLO_HALF = True       # set False if you get errors or odd results
MAX_NEW_TOKENS = 40
IMAGE_SPLITTING = False  # False = one tile per image (faster, fewer image tokens)
WARMUP = True          # exclude one-time CUDA init from timing
DEBUG = True           # print detection info

# Fail early with a clear message if a model is missing
for p in (YOLO_WEIGHTS, VLM_NAME):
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
        return Image.open(requests.get(src, stream=True).raw).convert("RGB")
    return Image.open(src).convert("RGB")


# ---------- load models (timed separately) ----------
t0 = time.perf_counter()

yolo = YOLO(YOLO_WEIGHTS)

print("Loading config...")
config = AutoConfig.from_pretrained(VLM_NAME, trust_remote_code=True)

print("Loading processor...")
processor = AutoProcessor.from_pretrained(VLM_NAME, trust_remote_code=True)
processor.image_processor.do_image_splitting = IMAGE_SPLITTING

# Workarounds for transformers 4.46.3 + SmolVLM-500M
tile = processor.image_processor.max_image_size["longest_edge"]   # 512
processor.image_processor.size = {"longest_edge": tile}           # must not exceed max_image_size
processor.image_seq_len = 64                                      # 500M model: 64 image tokens per tile
if DEBUG:
    print("[debug] image_processor.size:", processor.image_processor.size)
    print("[debug] image_processor.max_image_size:", processor.image_processor.max_image_size)
    print("[debug] processor.image_seq_len:", processor.image_seq_len)

print("Loading model...")
vlm = AutoModelForVision2Seq.from_pretrained(
    VLM_NAME,
    torch_dtype=VLM_DTYPE,
    device_map=VLM_DEVICE,
    low_cpu_mem_usage=True,
)
vlm.eval()
sync()
load_time = time.perf_counter() - t0
print("Model device:", next(vlm.parameters()).device)

# Chat-formatted prompt with one image slot
messages = [{
    "role": "user",
    "content": [
        {"type": "image"},
        {"type": "text", "text": PROMPT},
    ],
}]
chat_prompt = processor.apply_chat_template(messages, add_generation_prompt=True)

image = load_image(IMAGE_SOURCE)


def pipeline(img):
    timings = {}
    sync()
    t_total = time.perf_counter()

    # 1) YOLO detection (GPU, NMS on CPU)
    t = time.perf_counter()
    results = yolo.predict(img, conf=CONF, imgsz=IMGSZ, device=YOLO_DEVICE,
                           half=YOLO_HALF and HAS_CUDA, verbose=False)
    sync()
    timings["yolo"] = time.perf_counter() - t

    # 2) Pick the biggest box (by area)
    t = time.perf_counter()
    boxes = results[0].boxes
    n_boxes = 0 if boxes is None else len(boxes)
    if DEBUG:
        print(f"[debug] detections: {n_boxes}",
              boxes.conf.cpu().tolist() if n_boxes else "")
    crop, label = img, "full image (no detections)"
    if n_boxes > 0:
        xyxy = boxes.xyxy.cpu().numpy()
        areas = (xyxy[:, 2] - xyxy[:, 0]) * (xyxy[:, 3] - xyxy[:, 1])
        i = int(areas.argmax())
        x1, y1, x2, y2 = [int(v) for v in xyxy[i]]
        crop = img.crop((x1, y1, x2, y2))
        label = f"{results[0].names[int(boxes.cls[i])]} box ({x1},{y1},{x2},{y2})"
    timings["crop"] = time.perf_counter() - t

    # 3) SmolVLM description of the crop (GPU)
    sync()
    t = time.perf_counter()
    inputs = processor(text=chat_prompt, images=[crop], return_tensors="pt")
    inputs = {
        k: (v.to(VLM_DEVICE, VLM_DTYPE) if v.is_floating_point() else v.to(VLM_DEVICE))
        for k, v in inputs.items()
    }
    with torch.inference_mode():
        out = vlm.generate(**inputs, max_new_tokens=MAX_NEW_TOKENS, do_sample=False)
    sync()
    # Drop the prompt tokens so only the new text is decoded
    new_tokens = out[0][inputs["input_ids"].shape[1]:]
    caption = processor.decode(new_tokens, skip_special_tokens=True).strip()
    timings["vlm"] = time.perf_counter() - t

    timings["total"] = time.perf_counter() - t_total
    return caption, label, crop, timings


if WARMUP:
    pipeline(image)

caption, label, crop, tm = pipeline(image)
crop.save("biggest_crop.jpg")

print(f"Model load time    : {load_time*1000:.1f} ms (not part of inference)")
print(f"Selected region    : {label}")
print(f"Caption            : {caption}")
print(f"YOLO time (GPU)    : {tm['yolo']*1000:.1f} ms")
print(f"Crop time          : {tm['crop']*1000:.1f} ms")
print(f"SmolVLM time (GPU) : {tm['vlm']*1000:.1f} ms")
print(f"TOTAL inference    : {tm['total']*1000:.1f} ms")
