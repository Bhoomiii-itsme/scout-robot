#!/usr/bin/env python3
"""Compare VLMs (BLIP-Large, SmolVLM-500M, distilled SmolVLM-256M) behind YOLOv8s, on live
L515 frames, while Stage 1 (with GPU VO) runs. Read-only for ROS: it only subscribes.

Per model: load time, YOLO / VLM / total time per frame (mean, p50, p90), GPU memory, system RAM,
the /vo and colour rates seen while that model runs, and the captions.

usage (vlm-transformer container):
  source /opt/ros/humble/install/setup.bash
  python3 compare_vlms.py [--models kd,smol500,blip] [--runs 10] [--label name] [--yolo yolov8s.pt]
Writes python_files/outputs/compare_<label>.json and .md
"""
# Patch for Jetson PyTorch builds without distributed support (as in test_smolvlm.py)
import transformers.integrations.fsdp as _fsdp
import transformers.generation.utils as _gu
_fsdp.is_fsdp_managed_module = lambda module: False
_gu.is_fsdp_managed_module = lambda module: False

import argparse, gc, json, os, statistics, threading, time
import numpy as np
import torch
import torchvision
from PIL import Image

# Run only NMS on CPU (torchvision's CUDA NMS kernel doesn't match this GPU)
_orig_nms = torchvision.ops.nms
torchvision.ops.nms = lambda b, s, t: _orig_nms(b.cpu(), s.cpu(), t).to(b.device)

from ultralytics import YOLO
from transformers import (AutoModelForVision2Seq, AutoProcessor, BlipForConditionalGeneration,
                          BlipProcessor)
import rclpy
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image as ImageMsg

MODELS_DIR = "/workspace/vlm/models"
OUT_DIR = "/workspace/vlm/python_files/outputs"
PROMPT = "Describe this image briefly."
MAX_NEW_TOKENS = 40
CONF, IMGSZ = 0.25, 640
DEV, DT = "cuda", torch.float16

MODELS = {
    # key: (label, weights dir, processor dir, kind)
    "kd":      ("SmolVLM-256M distilled (response KD)", "smolvlm-256m-kd", "smolvlm", "smol"),
    "smol500": ("SmolVLM-500M (teacher)", "smolvlm", "smolvlm", "smol"),
    "blip":    ("BLIP-Large", "blip-large", "blip-large", "blip"),
}


def sync():
    torch.cuda.synchronize()


def ram_used_mb():
    m = {}
    for line in open("/proc/meminfo"):
        k, v = line.split(":"); m[k] = int(v.split()[0])
    return (m["MemTotal"] - m["MemAvailable"]) / 1024


class Feed:
    """Latest colour frame + /vo and colour message counters (subscribe only)."""
    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node("vlm_compare_probe")
        self.lock = threading.Lock(); self.frame = None
        self.count = {"vo": 0, "color": 0}
        self.node.create_subscription(ImageMsg, "/camera/color/image_raw", self.on_img, qos_profile_sensor_data)
        self.node.create_subscription(Odometry, "/vo", self.on_vo, 10)
        threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True).start()

    def on_img(self, msg):
        self.count["color"] += 1
        if msg.encoding not in ("rgb8", "bgr8"):
            return
        a = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
        a = a.reshape(msg.height, msg.width, 3)
        if msg.encoding == "bgr8":
            a = a[:, :, ::-1]
        with self.lock:
            self.frame = Image.fromarray(np.ascontiguousarray(a), "RGB")

    def on_vo(self, msg):
        self.count["vo"] += 1

    def latest(self, timeout=10.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            with self.lock:
                if self.frame is not None:
                    return self.frame.copy()
            time.sleep(0.05)
        raise RuntimeError("no frame on /camera/color/image_raw (is Stage 1 up, same DDS config?)")

    def snapshot(self):
        return dict(self.count), time.time()


def load_vlm(key):
    label, wdir, pdir, kind = MODELS[key]
    w, p = os.path.join(MODELS_DIR, wdir), os.path.join(MODELS_DIR, pdir)
    if kind == "blip":
        proc = BlipProcessor.from_pretrained(p)
        model = BlipForConditionalGeneration.from_pretrained(w, torch_dtype=DT, low_cpu_mem_usage=True).to(DEV)
        return label, kind, proc, model.eval(), None
    # SmolVLM: same workarounds as test_smolvlm.py (transformers 4.46.3). The distilled model
    # was saved by transformers 5.x without preprocessor files; it shares tokenizer and image
    # processing with the 500M teacher, so the teacher's processor is used for both.
    proc = AutoProcessor.from_pretrained(p)
    proc.image_processor.do_image_splitting = False
    proc.image_processor.size = {"longest_edge": proc.image_processor.max_image_size["longest_edge"]}
    proc.image_seq_len = 64
    # load on the CPU, then move once: device_map="cuda" allocates tensor by tensor and hit
    # NvMap ENOMEM on the Jetson with Stage 1 running (BLIP, loaded this way, was fine)
    model = AutoModelForVision2Seq.from_pretrained(w, torch_dtype=DT, low_cpu_mem_usage=True).to(DEV)
    msgs = [{"role": "user", "content": [{"type": "image"}, {"type": "text", "text": PROMPT}]}]
    return label, kind, proc, model.eval(), proc.apply_chat_template(msgs, add_generation_prompt=True)


def caption(kind, proc, model, chat_prompt, crop):
    if kind == "blip":
        inp = proc(images=crop, return_tensors="pt")
        inp = {k: v.to(DEV) for k, v in inp.items()}
        inp["pixel_values"] = inp["pixel_values"].to(DT)
        with torch.inference_mode():
            out = model.generate(**inp, max_new_tokens=MAX_NEW_TOKENS, do_sample=False)
        return proc.decode(out[0], skip_special_tokens=True).strip(), int(out.shape[1])
    inp = proc(text=chat_prompt, images=[crop], return_tensors="pt")
    inp = {k: (v.to(DEV, DT) if v.is_floating_point() else v.to(DEV)) for k, v in inp.items()}
    with torch.inference_mode():
        out = model.generate(**inp, max_new_tokens=MAX_NEW_TOKENS, do_sample=False)
    new = out[0][inp["input_ids"].shape[1]:]
    return proc.decode(new, skip_special_tokens=True).strip(), int(new.shape[0])


def detect(yolo, img):
    r = yolo.predict(img, conf=CONF, imgsz=IMGSZ, device=0, half=True, verbose=False)[0]
    b = r.boxes
    if b is None or len(b) == 0:
        return img, "full image (no detections)"
    xyxy = b.xyxy.cpu().numpy()
    i = int(((xyxy[:, 2] - xyxy[:, 0]) * (xyxy[:, 3] - xyxy[:, 1])).argmax())
    x1, y1, x2, y2 = [int(v) for v in xyxy[i]]
    return img.crop((x1, y1, x2, y2)), f"{r.names[int(b.cls[i])]} {float(b.conf[i]):.2f}"


def stats(xs):
    xs = sorted(xs)
    return {"mean": round(statistics.mean(xs) * 1000), "p50": round(xs[len(xs) // 2] * 1000),
            "p90": round(xs[min(len(xs) - 1, int(len(xs) * 0.9))] * 1000)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--models", default="kd,smol500,blip")
    ap.add_argument("--runs", type=int, default=10)
    ap.add_argument("--label", default=time.strftime("%Y%m%d_%H%M"))
    ap.add_argument("--yolo", default="yolov8s.pt")
    a = ap.parse_args()
    os.makedirs(OUT_DIR, exist_ok=True)
    feed = Feed()
    ram0 = ram_used_mb()
    t = time.perf_counter(); yolo = YOLO(os.path.join(MODELS_DIR, a.yolo))
    yolo.predict(feed.latest(), imgsz=IMGSZ, device=0, half=True, verbose=False)   # warm-up
    yolo_load = time.perf_counter() - t
    print(f"YOLO {a.yolo} loaded + warmed in {yolo_load:.1f}s", flush=True)
    results = {"label": a.label, "yolo": a.yolo, "runs": a.runs, "ram_before_mb": round(ram0), "models": []}

    for key in a.models.split(","):
        torch.cuda.reset_peak_memory_stats()
        t = time.perf_counter()
        label, kind, proc, model, chat = load_vlm(key)
        sync(); load_s = time.perf_counter() - t
        crop, _ = detect(yolo, feed.latest())
        caption(kind, proc, model, chat, crop); sync()            # warm-up (CUDA init not timed)
        ty, tv, tt, caps, ntok = [], [], [], [], []
        c0, w0 = feed.snapshot(); ram_peak = ram_used_mb()
        for i in range(a.runs):
            img = feed.latest(); sync(); t0 = time.perf_counter()
            crop, det = detect(yolo, img); sync(); t1 = time.perf_counter()
            cap, n = caption(kind, proc, model, chat, crop); sync(); t2 = time.perf_counter()
            ty.append(t1 - t0); tv.append(t2 - t1); tt.append(t2 - t0); ntok.append(n)
            caps.append(f"[{det}] {cap}"); ram_peak = max(ram_peak, ram_used_mb())
            print(f"{key} {i}: yolo {1000*(t1-t0):.0f} ms  vlm {1000*(t2-t1):.0f} ms  {det}: {cap}", flush=True)
        c1, w1 = feed.snapshot(); dt = w1 - w0
        r = {"key": key, "model": label,
             "params_M": round(sum(p.numel() for p in model.parameters()) / 1e6, 1),
             "load_s": round(load_s, 1), "yolo_ms": stats(ty), "vlm_ms": stats(tv), "total_ms": stats(tt),
             "tokens_per_s": round(sum(ntok) / sum(tv), 1),
             "gpu_peak_alloc_mb": round(torch.cuda.max_memory_allocated() / 2**20),
             "ram_used_peak_mb": round(ram_peak),
             "vo_hz_during": round((c1["vo"] - c0["vo"]) / dt, 1),
             "color_hz_during": round((c1["color"] - c0["color"]) / dt, 1),
             "captions": caps[:5]}
        results["models"].append(r)
        print(json.dumps({k: v for k, v in r.items() if k != "captions"}), flush=True)
        del model, proc; gc.collect(); torch.cuda.empty_cache(); time.sleep(3)

    base = os.path.join(OUT_DIR, f"compare_{a.label}")
    json.dump(results, open(base + ".json", "w"), indent=2)
    with open(base + ".md", "w") as f:
        f.write(f"# VLM comparison {a.label} (YOLO {a.yolo}, {a.runs} live frames per model)\n\n")
        f.write("| Model | Params | Load s | YOLO ms | VLM ms mean / p90 | Total ms | tok/s | GPU peak MB | RAM used peak MB | VO Hz | Colour Hz |\n|---|---|---|---|---|---|---|---|---|---|---|\n")
        for r in results["models"]:
            f.write(f"| {r['model']} | {r['params_M']}M | {r['load_s']} | {r['yolo_ms']['mean']} | "
                    f"{r['vlm_ms']['mean']} / {r['vlm_ms']['p90']} | {r['total_ms']['mean']} | {r['tokens_per_s']} | "
                    f"{r['gpu_peak_alloc_mb']} | {r['ram_used_peak_mb']} | {r['vo_hz_during']} | {r['color_hz_during']} |\n")
        f.write("\n## Sample captions\n")
        for r in results["models"]:
            f.write(f"\n**{r['model']}**\n" + "".join(f"- {c}\n" for c in r["captions"]))
    print("wrote", base + ".md", flush=True)
    os._exit(0)


if __name__ == "__main__":
    main()
