# VLM comparison s1_gftt

| Model | Params | Load s | YOLO ms | VLM ms mean / p90 | Total ms | tok/s | GPU peak MB | RAM used peak MB | VO Hz | Colour Hz |
|---|---|---|---|---|---|---|---|---|---|---|
| BLIP-Large | 469.7M | 18.1 | 49 | 1194 / 1289 | 1243 | 11.7 | 1072 | 5119 | 7.1 | 14.8 |
| SmolVLM-256M distilled (response KD) | 256.5M | 10.7 | 54 | 2409 / 2478 | 2463 | 5.4 | 664 | 5042 | 10.5 | 14.7 |

## Sample captions

**BLIP-Large**
- [laptop 0.96] there is a laptop computer sitting on a desk with a mouse
- [laptop 0.96] there is a laptop computer sitting on a desk with a mouse
- [laptop 0.97] there is a laptop computer sitting on a desk with a mouse
- [laptop 0.96] there is a laptop computer sitting on a desk with a mouse
- [laptop 0.96] there is a laptop computer sitting on a desk with a mouse

**SmolVLM-256M distilled (response KD)**
- [laptop 0.96] In this image we can see a laptop on a table.
- [laptop 0.97] In this image we can see a laptop on a table.
- [laptop 0.96] In this image we can see a laptop on a table.
- [laptop 0.96] In this image we can see a laptop on a table.
- [laptop 0.97] In this image we can see a laptop on a table.
