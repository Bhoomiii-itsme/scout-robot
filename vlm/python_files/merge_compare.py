#!/usr/bin/env python3
"""Merge compare_<label>_<model>.json files into compare_<label>.md. usage: merge_compare.py <label>"""
import glob, json, sys
L = sys.argv[1]; D = "/workspace/vlm/python_files/outputs"
rows = []
for f in sorted(glob.glob(f"{D}/compare_{L}_*.json")):
    j = json.load(open(f)); rows += j["models"]
with open(f"{D}/compare_{L}.md", "w") as f:
    f.write(f"# VLM comparison {L}\n\n| Model | Params | Load s | YOLO ms | VLM ms mean / p90 | Total ms | tok/s | GPU peak MB | RAM used peak MB | VO Hz | Colour Hz |\n|---|---|---|---|---|---|---|---|---|---|---|\n")
    for r in rows:
        f.write(f"| {r['model']} | {r['params_M']}M | {r['load_s']} | {r['yolo_ms']['mean']} | {r['vlm_ms']['mean']} / {r['vlm_ms']['p90']} | {r['total_ms']['mean']} | {r['tokens_per_s']} | {r['gpu_peak_alloc_mb']} | {r['ram_used_peak_mb']} | {r['vo_hz_during']} | {r['color_hz_during']} |\n")
    f.write("\n## Sample captions\n")
    for r in rows:
        f.write(f"\n**{r['model']}**\n" + "".join(f"- {c}\n" for c in r["captions"]))
print(open(f"{D}/compare_{L}.md").read())
