#!/usr/bin/env python3
"""YOLOv8s + distilled SmolVLM-256M (response KD) ROS 2 node. Final VLM for the Scout robot.

Event-triggered, not back to back:
  * YOLOv8s checks the newest frame every --detect_period seconds (~50 ms on the GPU).
  * A caption runs when YOLO sees an object (conf >= --trigger_conf; seen once is enough) that
    Scout's MEMORY does not have at that place: the box's depth + bearing + TF give its map position,
    and object_memory's list (/memory/objects) is checked for the same class within same_radius()
    (--known_radius for small things, larger for big ones such as a bed). Known object at a known place
    -> no caption. Novelty is judged ONLY in the map frame and only once object_memory's list has
    arrived: before that (start-up, RTAB-Map still loading) nothing counts as new. With the map but no
    depth for a box, the old rule is used: a class unseen for --forget seconds counts as new.
    Every new placed detection is also published on /vlm/new_objects, so object_memory stores all of
    them, not only the one the caption names.
    Also on request (/vlm/trigger). --interval > 0 adds a slow timer caption (default off).
    Never closer than --min_gap. The new object's own box is the one captioned.
  * The models load BEFORE any subscription, so the node can (and should) start before
    Stage 1 / Nav2 and reserve its GPU memory first.

Subscribes : /camera/color/image_raw, /camera/aligned_depth_to_color/image_raw, /vlm/trigger (Empty)
Publishes  : /vlm/caption (String, same format as blip_ros_node.py)
             caption=<text>; object=<class> box (x1,y1,x2,y2); distance_m=<m|unknown>; trigger=<why>; stamp=<s>
             /vlm/new_objects (String, JSON {"stamp": s, "objects": [{"label", "box": [x1,y1,x2,y2], "distance"}]})
Read-only for motion: it publishes nothing the base listens to.

usage (vlm-transformer container):
  source /opt/ros/humble/install/setup.bash
  python3 smolvlm_kd_ros_node.py [--interval 30] [--detect_period 1.0] [--min_gap 3]
"""
# Patch for Jetson PyTorch builds without distributed support (as in test_smolvlm.py)
import transformers.integrations.fsdp as _fsdp
import transformers.generation.utils as _gu
_fsdp.is_fsdp_managed_module = lambda module: False
_gu.is_fsdp_managed_module = lambda module: False

import argparse, json, math, os, threading, time
import numpy as np
import torch
import torchvision
from PIL import Image

# Run only NMS on CPU (torchvision's CUDA NMS kernel doesn't match this GPU)
_orig_nms = torchvision.ops.nms
torchvision.ops.nms = lambda b, s, t: _orig_nms(b.cpu(), s.cpu(), t).to(b.device)

from ultralytics import YOLO
from transformers import AutoModelForVision2Seq, AutoProcessor
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image as ImageMsg
from std_msgs.msg import Empty, String
from sensor_msgs.msg import CameraInfo
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)

MODELS_DIR = "/workspace/vlm/models"
YOLO_WEIGHTS = os.path.join(MODELS_DIR, "yolov8s.pt")
VLM_PROCESSOR = os.path.join(MODELS_DIR, "smolvlm")   # KD model was saved without preprocessor files
VLM_WEIGHTS = {"kd": os.path.join(MODELS_DIR, "smolvlm-256m-kd"),      # final model (default)
               "smol500": os.path.join(MODELS_DIR, "smolvlm")}        # teacher, for comparison
PROMPT = "Describe this image briefly."
MAX_NEW_TOKENS = 40
CONF, IMGSZ = 0.25, 640
DEV, DT = "cuda", torch.float16


def load_models(model_key):
    weights = VLM_WEIGHTS[model_key]
    for p in (YOLO_WEIGHTS, weights, VLM_PROCESSOR):
        if not os.path.exists(p):
            raise FileNotFoundError(p)
    proc = AutoProcessor.from_pretrained(VLM_PROCESSOR)
    proc.image_processor.do_image_splitting = False
    proc.image_processor.size = {"longest_edge": proc.image_processor.max_image_size["longest_edge"]}
    proc.image_seq_len = 64
    # load on the CPU, then move once: device_map="cuda" hit NvMap ENOMEM on the Jetson
    vlm = AutoModelForVision2Seq.from_pretrained(weights, torch_dtype=DT,
                                                 low_cpu_mem_usage=True).to(DEV).eval()
    msgs = [{"role": "user", "content": [{"type": "image"}, {"type": "text", "text": PROMPT}]}]
    chat = proc.apply_chat_template(msgs, add_generation_prompt=True)
    yolo = YOLO(YOLO_WEIGHTS)
    # warm-up on a blank frame so CUDA kernels and memory are in place before ROS starts
    blank = Image.new("RGB", (640, 480))
    yolo.predict(blank, imgsz=IMGSZ, device=0, half=True, verbose=False)
    caption(proc, vlm, chat, blank)
    torch.cuda.synchronize()
    return yolo, proc, vlm, chat


def caption(proc, vlm, chat, img):
    inp = proc(text=chat, images=[img], return_tensors="pt")
    inp = {k: (v.to(DEV, DT) if v.is_floating_point() else v.to(DEV)) for k, v in inp.items()}
    with torch.inference_mode():
        out = vlm.generate(**inp, max_new_tokens=MAX_NEW_TOKENS, do_sample=False)
    return proc.decode(out[0][inp["input_ids"].shape[1]:], skip_special_tokens=True).strip()


def to_rgb(msg):
    a = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
    a = a.reshape(msg.height, msg.width, 3)
    if msg.encoding == "bgr8":
        a = a[:, :, ::-1]
    return Image.fromarray(np.ascontiguousarray(a), "RGB")


def to_metres(msg):
    if msg.encoding == "16UC1":
        a = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.step // 2)[:, :msg.width]
        return a.astype(np.float32) * 0.001
    if msg.encoding == "32FC1":
        return np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.step // 4)[:, :msg.width]
    return None


def box_distance(depth_m, x1, y1, x2, y2):
    """Median depth of the centre 20 % of the box (same idea as blip_ros_node.py)."""
    if depth_m is None:
        return None
    h, w = depth_m.shape[:2]
    x1, x2 = max(0, min(x1, w - 1)), max(1, min(x2, w))
    y1, y2 = max(0, min(y1, h - 1)), max(1, min(y2, h))
    if x2 <= x1 or y2 <= y1:
        return None
    bw, bh = x2 - x1, y2 - y1
    patch = depth_m[y1 + int(bh * 0.4):max(y2 - int(bh * 0.4), y1 + int(bh * 0.4) + 1),
                    x1 + int(bw * 0.4):max(x2 - int(bw * 0.4), x1 + int(bw * 0.4) + 1)]
    patch = patch[np.isfinite(patch) & (patch > 0)]
    return float(np.median(patch)) if patch.size else None


# Big things: the box centre moves a lot with the viewpoint, so "the same object" needs a larger radius.
# Must match same_radius() in agent_nodes/object_memory.py.
BIG_RADIUS = {"bed": 1.5, "couch": 1.5, "sofa": 1.5, "dining table": 1.2, "refrigerator": 1.0, "tv": 1.0,
              "bench": 1.2, "toilet": 0.9, "oven": 0.9, "sink": 0.9}


def same_radius(label, base, width_m=None, other_width_m=None):
    """Distance within which a detection of `label` is the SAME object as a remembered one (m, <= 2.0)."""
    w = max([v for v in (width_m, other_width_m) if v] or [0.0])
    return min(2.0, max(base, BIG_RADIUS.get(label.lower(), 0.0), 0.5 * w + 0.4))


class Prof:
    """Where the VLM node's CPU goes (5 Dec 2026). The worker marks the end of each stage; every `every_s` the
    node logs, per stage, the worker thread's CPU and wall time, and the CPU of all OTHER threads (ROS callbacks
    receiving the camera frames, the TF listener, PyTorch's helper threads) as process CPU - worker CPU."""

    STAGES = ("grab", "decode", "yolo", "novelty", "caption")

    def __init__(self, every_s: float):
        self.every_s = every_s
        self.reset()

    def reset(self):
        self.cpu = dict.fromkeys(self.STAGES, 0.0)
        self.wall = dict.fromkeys(self.STAGES, 0.0)
        self.n = dict.fromkeys(self.STAGES, 0)
        self.t0, self.p0, self.w0 = time.monotonic(), time.process_time(), time.thread_time()
        self.start()

    def start(self):
        self.lc, self.lw = time.thread_time(), time.monotonic()

    def mark(self, stage: str):
        c, w = time.thread_time(), time.monotonic()
        self.cpu[stage] += c - self.lc
        self.wall[stage] += w - self.lw
        self.n[stage] += 1
        self.lc, self.lw = c, w

    def report(self):
        """One log line, or None until every_s has passed."""
        el = time.monotonic() - self.t0
        if el < self.every_s:
            return None
        proc = time.process_time() - self.p0
        work = time.thread_time() - self.w0
        pc = lambda x: 100.0 * x / el
        parts = ", ".join(f"{k} {pc(self.cpu[k]):.0f}% ({1000 * self.wall[k] / max(self.n[k], 1):.0f} ms x{self.n[k]})"
                          for k in self.STAGES)
        line = (f"profile {el:.0f}s: process {pc(proc):.0f}% of a core = worker {pc(work):.0f}% [{parts}]"
                f" + other threads {pc(proc - work):.0f}% (frame callbacks, TF, torch threads)")
        self.reset()
        return line


class KdVlmNode(Node):
    def __init__(self, a, models, load_s):
        super().__init__("scout_vlm_kd")
        self.a = a
        self.yolo, self.proc, self.vlm, self.chat = models
        self.get_logger().info(
            f"{a.model}: models ready in {load_s:.1f}s, GPU reserved {torch.cuda.memory_reserved() / 2**20:.0f} MB")
        self.pub = self.create_publisher(String, "/vlm/caption", 10)
        self.new_pub = self.create_publisher(String, "/vlm/new_objects", 10)
        # callbacks only keep the newest raw message; decoding happens in the worker, when needed
        self.lock = threading.Lock()
        self.asked = threading.Event()
        self.stopping = threading.Event()
        # Raw frames (5 Dec 2026): rclpy unpacking EVERY image (~0.6-0.9 MB, 6-10/s) cost ~40 % of a core,
        # so on 4 Dec the image subscriptions were opened only while a frame was wanted. Under full CPU a
        # fresh subscription got no frame within frame_timeout, so YOLO never ran and no caption came out
        # (not even on /vlm/trigger). Now the subscriptions stay open with raw=True: the callback keeps
        # only the newest serialized bytes, and the worker unpacks the one pair it uses.
        self.rgb_raw = self.depth_raw = None   # (arrival monotonic, bytes)
        self.frame_new = threading.Condition(self.lock)
        self.create_subscription(ImageMsg, "/camera/color/image_raw", self.on_rgb,
                                 qos_profile_sensor_data, raw=True)
        self.create_subscription(ImageMsg, "/camera/aligned_depth_to_color/image_raw", self.on_depth,
                                 qos_profile_sensor_data, raw=True)
        self.create_subscription(Empty, "/vlm/trigger", lambda _m: self.asked.set(), 10)
        self.seen = {}           # class name -> last time seen (monotonic)
        self.memory = []         # object_memory's list: [{label, frame, x, y, ...}]
        self.memory_ready = False  # set when object_memory has published its list (it starts after the VLM)
        self.K = None            # (fx, cx) of the colour camera
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.create_subscription(String, "/memory/objects", self.on_memory, LATCHED)
        self.create_subscription(CameraInfo, "/camera/color/camera_info", self.on_info, qos_profile_sensor_data)
        self.streak = {}         # class name -> detections in a row
        self.worker = threading.Thread(target=self.loop, daemon=True)
        self.worker.start()

    def on_memory(self, msg):
        try:
            self.memory = json.loads(msg.data)
            if not self.memory_ready:
                self.get_logger().info(f"object memory received ({len(self.memory)} objects): novelty checks on")
            self.memory_ready = True
        except ValueError:
            pass

    def on_info(self, msg):
        if msg.k[0] > 0:
            self.K = (msg.k[0], msg.k[2])

    def map_ok(self):
        """The memory frame (map) exists. No odom fallback any more: odom restarts at every stack start,
        so odom positions never match the memory again (22 stale odom entries on 4 Dec 2026)."""
        try:
            self.tf.lookup_transform(self.a.memory_frame, "camera_link", Time())
            return True
        except Exception:
            return False

    def place(self, x1, x2, dist):
        """(frame, x, y, width_m) of a box centre at distance dist in the memory frame, or None."""
        if dist is None or self.K is None:
            return None
        fx, cx = self.K
        u = 0.5 * (x1 + x2)
        lx, ly = dist, -(u - cx) * dist / fx
        frame = self.a.memory_frame
        try:
            t = self.tf.lookup_transform(frame, "camera_link", Time())
        except Exception:
            return None
        q, tr = t.transform.rotation, t.transform.translation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return (frame, tr.x + math.cos(yaw) * lx - math.sin(yaw) * ly, tr.y + math.sin(yaw) * lx + math.cos(yaw) * ly,
                (x2 - x1) * dist / fx)

    def known(self, label, where):
        frame, x, y, w = where
        lab = label.lower()
        return any(o.get("label") == lab and o.get("frame") == frame
                   and math.hypot(o["x"] - x, o["y"] - y) <= same_radius(lab, self.a.known_radius, w, o.get("width_m"))
                   for o in self.memory)

    def on_rgb(self, raw):
        with self.lock:
            self.rgb_raw = (time.monotonic(), raw)
            self.frame_new.notify_all()

    def on_depth(self, raw):
        with self.lock:
            self.depth_raw = (time.monotonic(), raw)
            self.frame_new.notify_all()

    def grab(self):
        """Worker thread: the newest colour frame that arrived after this call (up to frame_timeout s), with
        the newest depth that arrived within depth_wait s of it; returns (rgb, depth) or (None, None)."""
        asked_at = time.monotonic()
        with self.lock:
            if not self.frame_new.wait_for(lambda: self.rgb_raw is not None and self.rgb_raw[0] >= asked_at,
                                           timeout=self.a.frame_timeout):
                return None, None
            t_rgb, rgb_b = self.rgb_raw
            self.frame_new.wait_for(lambda: self.depth_raw is not None and self.depth_raw[0] >= t_rgb - 0.3,
                                    timeout=self.a.depth_wait)
            d = self.depth_raw
        rgb = deserialize_message(rgb_b, ImageMsg)
        depth = deserialize_message(d[1], ImageMsg) if d is not None and abs(d[0] - t_rgb) <= self.a.depth_wait else None
        return rgb, depth

    def loop(self):
        a = self.a
        last_cap = time.monotonic() - a.interval + a.first_after   # first fallback caption soon after start
        prof = Prof(a.profile_s) if a.profile_s > 0 else None
        while not self.stopping.wait(a.detect_period):
            if prof:
                line = prof.report()
                if line:
                    self.get_logger().info(line)
                prof.start()                       # the wait above is idle time, not a stage
            rgb, depth = self.grab()
            if prof:
                prof.mark("grab")                  # waiting for a fresh frame + unpacking the pair
            if rgb is None or rgb.encoding not in ("rgb8", "bgr8"):
                continue
            try:
                img = to_rgb(rgb)
                if prof:
                    prof.mark("decode")
                t0 = time.perf_counter()
                r = self.yolo.predict(img, conf=CONF, imgsz=IMGSZ, device=0, half=True, verbose=False)[0]
                yolo_ms = 1000 * (time.perf_counter() - t0)
                if prof:
                    prof.mark("yolo")
                now = time.monotonic()
                names, dets = [], []          # dets: (label, index) above trigger_conf
                if r.boxes is not None:
                    for k, (c, cf) in enumerate(zip(r.boxes.cls.tolist(), r.boxes.conf.tolist())):
                        if cf >= a.trigger_conf:
                            names.append(r.names[int(c)])
                            dets.append((r.names[int(c)], k))
                present = set(names)
                for n in list(self.streak):
                    if n not in present:
                        del self.streak[n]
                for n in present:
                    self.streak[n] = self.streak.get(n, 0) + 1
                confirmed = {n for n in present if self.streak[n] >= a.confirm}
                # memory check: a detection is new unless memory has the same class at that place
                new_idx, newset, placed_new = [], set(), []
                dm = None
                if dets and depth is not None and (depth.height, depth.width) == (rgb.height, rgb.width):
                    dm = to_metres(depth)
                xyxy_all = r.boxes.xyxy.cpu().numpy() if dets else None
                # Novelty only once the memory list has arrived and the map frame exists: before that
                # every object would look new (start-up, RTAB-Map still loading its map).
                judge = self.memory_ready and self.map_ok()
                for lab, k in dets:
                    if lab not in confirmed or not judge:
                        continue
                    bx1, by1, bx2, by2 = [int(v) for v in xyxy_all[k]]
                    bd = box_distance(dm, bx1, by1, bx2, by2)
                    xy = self.place(bx1, bx2, bd)
                    if xy is not None:
                        is_new = not self.known(lab, xy)
                        if is_new:
                            placed_new.append({"label": lab, "box": [bx1, by1, bx2, by2], "distance": round(bd, 3)})
                    else:
                        is_new = now - self.seen.get(lab, -1e9) > a.forget     # no depth for the box: time rule
                    if is_new:
                        new_idx.append(k); newset.add(lab)
                if placed_new:
                    # object_memory stores ALL of them now (before: only the captioned one, so the others
                    # stayed "new" and triggered again a few seconds later)
                    st = rgb.header.stamp
                    self.new_pub.publish(String(data=json.dumps({"stamp": f"{st.sec}.{st.nanosec:09d}",
                                                                 "objects": placed_new})))
                new = sorted(newset)
                for n in confirmed:
                    self.seen[n] = now
                why = None
                if self.asked.is_set():
                    why = "request"
                elif new:
                    why = "new:" + ",".join(new)
                elif a.interval > 0 and now - last_cap >= a.interval:
                    why = "timer"
                if prof:
                    prof.mark("novelty")           # detections -> map places -> memory check
                if why is None or now - last_cap < a.min_gap:
                    continue
                self.asked.clear()

                frame, label, dist = img, "full image (no detections)", None
                if r.boxes is not None and len(r.boxes):
                    xyxy = r.boxes.xyxy.cpu().numpy()
                    area = (xyxy[:, 2] - xyxy[:, 0]) * (xyxy[:, 3] - xyxy[:, 1])
                    i = int(max(new_idx, key=lambda k: area[k])) if (why.startswith("new") and new_idx) else int(area.argmax())
                    x1, y1, x2, y2 = [int(v) for v in xyxy[i]]
                    # The VLM sees the WHOLE frame (user's choice, 4 Dec 2026), not a crop of the box: captions
                    # describe the scene. The box still names the object and gives its distance, which
                    # semantic_bridge uses to place it in the map.
                    label = f"{r.names[int(r.boxes.cls[i])]} box ({x1},{y1},{x2},{y2})"
                    if depth is not None and (depth.height, depth.width) == (rgb.height, rgb.width):
                        dist = box_distance(to_metres(depth), x1, y1, x2, y2)
                t1 = time.perf_counter()
                text = caption(self.proc, self.vlm, self.chat, frame)
                vlm_ms = 1000 * (time.perf_counter() - t1)
                last_cap = time.monotonic()
                d = f"{dist:.2f}" if dist is not None else "unknown"
                st = rgb.header.stamp          # the frame's time: listeners place the object with the TF of THEN
                self.pub.publish(String(data=f"caption={text}; object={label}; distance_m={d}; trigger={why}; "
                                             f"stamp={st.sec}.{st.nanosec:09d}"))
                self.get_logger().info(
                    f"[{why}] yolo {yolo_ms:.0f} ms, vlm {vlm_ms:.0f} ms | {label} @ {d} m | {text}")
                if prof:
                    prof.mark("caption")           # box distance + SmolVLM + publish
            except Exception as exc:   # keep the node alive; one bad frame shouldn't stop captions
                self.get_logger().error(f"inference failed: {exc}")

    def destroy_node(self):
        self.stopping.set()
        self.worker.join(timeout=5.0)
        super().destroy_node()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--interval", type=float, default=0.0, help="timer caption every N s (default 0 = off)")
    ap.add_argument("--known_radius", type=float, default=0.75,
                    help="same class in memory within N m = already known, no caption (default 0.75)")
    ap.add_argument("--memory_frame", default="map", help="frame of object_memory's positions (default map)")
    ap.add_argument("--confirm", type=int, default=1, help="checks in a row before a class counts (default 1 = seen once is enough)")
    ap.add_argument("--detect_period", type=float, default=1.0, help="YOLO check every N s (default 1)")
    ap.add_argument("--frame_timeout", type=float, default=2.0, help="give up on a frame after N s (default 2)")
    # 1.5 s (was 0.6): depth runs ~5 Hz under load, so 0.6 s often ended with no depth -> no distance ->
    # the object could not be placed in memory (4 Dec 2026)
    ap.add_argument("--depth_wait", type=float, default=1.5,
                    help="wait up to N s for depth once colour has arrived (default 1.5)")
    ap.add_argument("--profile_s", type=float, default=60.0,
                    help="log where the CPU goes every N s (0 = off; default 60)")
    ap.add_argument("--min_gap", type=float, default=3.0, help="never caption closer than N s (default 3)")
    ap.add_argument("--forget", type=float, default=120.0,
                    help="a class counts as new if unseen for N s (default 120)")
    ap.add_argument("--trigger_conf", type=float, default=0.5, help="YOLO confidence to trigger (default 0.5)")
    ap.add_argument("--model", choices=sorted(VLM_WEIGHTS), default="kd",
                    help="kd = distilled SmolVLM-256M (default), smol500 = SmolVLM-500M teacher")
    ap.add_argument("--first_after", type=float, default=5.0, help="first fallback caption after N s")
    a, ros_args = ap.parse_known_args()
    t = time.perf_counter()
    models = load_models(a.model)          # before rclpy: reserve GPU memory before the robot stack grows
    load_s = time.perf_counter() - t
    rclpy.init(args=ros_args)
    node = KdVlmNode(a, models, load_s)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
