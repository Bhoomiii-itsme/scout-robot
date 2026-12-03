# VLM comparison s1_gftt_orb_kd (YOLO yolov8s.pt, 8 live frames per model)

| Model | Params | Load s | YOLO ms | VLM ms mean / p90 | Total ms | tok/s | GPU peak MB | RAM used peak MB | VO Hz | Colour Hz |
|---|---|---|---|---|---|---|---|---|---|---|
| SmolVLM-256M distilled (response KD) | 256.5M | 9.1 | 54 | 2082 / 2281 | 2136 | 5.7 | 664 | 4910 | 10.6 | 14.8 |

## Sample captions

**SmolVLM-256M distilled (response KD)**
- [suitcase 0.25] In this image we can see a laptop and a microphone.
- [suitcase 0.36] In this image we can see a laptop.
- [laptop 0.96] In this image we can see a laptop on a table.
- [suitcase 0.32] In this image we can see a laptop on the table.
- [suitcase 0.38] In this image we can see a laptop and a pen.
