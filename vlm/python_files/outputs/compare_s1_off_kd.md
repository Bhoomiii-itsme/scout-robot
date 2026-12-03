# VLM comparison s1_off_kd (YOLO yolov8s.pt, 8 live frames per model)

| Model | Params | Load s | YOLO ms | VLM ms mean / p90 | Total ms | tok/s | GPU peak MB | RAM used peak MB | VO Hz | Colour Hz |
|---|---|---|---|---|---|---|---|---|---|---|
| SmolVLM-256M distilled (response KD) | 256.5M | 11.1 | 57 | 2254 / 2313 | 2311 | 5.8 | 664 | 4658 | 10.0 | 14.9 |

## Sample captions

**SmolVLM-256M distilled (response KD)**
- [laptop 0.96] In this image we can see a laptop on a table.
- [laptop 0.96] In this image we can see a laptop on a table.
- [laptop 0.97] In this image we can see a laptop on a table.
- [laptop 0.97] In this image we can see a laptop on a table.
- [laptop 0.96] In this image we can see a laptop on a table.
