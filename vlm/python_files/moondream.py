import os

os.environ["PYTORCH_CUDA_ALLOC_CONF"] = "max_split_size_mb:128"

import csv
import time
import torch

from PIL import Image
from transformers import AutoTokenizer, AutoModelForCausalLM


# ============================================================
# PATHS
# ============================================================

MODEL_PATH = "/workspace/models/moondream2"
IMAGE_DIR = "/workspace/Images"

OUTPUT_CSV = "/workspace/python_files/moondream_results.csv"
OUTPUT_DIR = "/workspace/python_files/outputs"

os.makedirs(OUTPUT_DIR, exist_ok=True)


# ============================================================
# PROMPTS
# ============================================================

PROMPTS = [

    "Describe this image in detail.",

    "List every visible object in the image.",

    "Describe where the important objects are located.",

    "How many people are visible? Describe each person.",

    "If a mobile robot had to navigate through this scene, what obstacles should it avoid?",

    "Identify any hazards or dangerous objects visible in the scene.",

    "What kind of environment is this? Explain briefly.",

    "Summarize everything important a robot should know about this scene."

]


# ============================================================
# INFO
# ============================================================

print("=" * 80)
print("MOONDREAM2 BENCHMARK")
print("=" * 80)

print("PyTorch:", torch.__version__)
print("CUDA:", torch.cuda.is_available())

if torch.cuda.is_available():
    print("GPU:", torch.cuda.get_device_name(0))


# ============================================================
# TOKENIZER
# ============================================================

print("\nLoading tokenizer...")

tokenizer = AutoTokenizer.from_pretrained(
    MODEL_PATH,
    trust_remote_code=True
)


# ============================================================
# MODEL LOAD
# ============================================================

print("\nLoading model...")


start = time.perf_counter()


model = AutoModelForCausalLM.from_pretrained(
    MODEL_PATH,
    trust_remote_code=True,
    torch_dtype=torch.float32,
    low_cpu_mem_usage=True
)


model.eval()


load_time = time.perf_counter() - start


print(
    f"Model loaded in {load_time:.2f} sec"
)


# ============================================================
# MOVE VISION ENCODER ONLY TO GPU
# ============================================================

if torch.cuda.is_available():

    print("\nMoving vision encoder to GPU...")

    model.vision_encoder.to(
        "cuda",
        dtype=torch.float16
    )

    print("Vision encoder: CUDA")

else:

    print("CUDA unavailable")


print("Language model: CPU")


# ============================================================
# IMAGES
# ============================================================

images = sorted(
    [
        f for f in os.listdir(IMAGE_DIR)
        if f.lower().endswith(
            (
                ".jpg",
                ".jpeg",
                ".png",
                ".webp"
            )
        )
    ]
)


if len(images) == 0:
    raise RuntimeError(
        "No images found"
    )


print("\nImages found:")

for img in images:
    print(img)



# ============================================================
# WARMUP
# ============================================================

print("\nWarmup...")


warm_image = Image.open(
    os.path.join(
        IMAGE_DIR,
        images[0]
    )
).convert("RGB")


with torch.no_grad():

    encoded = model.encode_image(
        warm_image
    )

    answer = model.answer_question(
        encoded.cpu(),
        "Describe this image.",
        tokenizer
    )


print("\nWarmup answer:")
print(answer)

print("\nWarmup complete")


# ============================================================
# BENCHMARK
# ============================================================


rows = []

total_generation = 0
count = 0



for img_name in images:


    print("\n")
    print("=" * 80)
    print("IMAGE:", img_name)
    print("=" * 80)


    image = Image.open(
        os.path.join(
            IMAGE_DIR,
            img_name
        )
    ).convert("RGB")


    # -------------------------
    # IMAGE ENCODING
    # -------------------------

    if torch.cuda.is_available():
        torch.cuda.synchronize()


    start = time.perf_counter()


    with torch.no_grad():

        encoded_image = model.encode_image(
            image
        )


    if torch.cuda.is_available():
        torch.cuda.synchronize()


    encode_time = time.perf_counter() - start



    txt_path = os.path.join(
        OUTPUT_DIR,
        img_name + ".txt"
    )


    with open(
        txt_path,
        "w"
    ) as txt:


        txt.write(
            "IMAGE: " + img_name + "\n\n"
        )


        for i, prompt in enumerate(PROMPTS):


            print("\n")
            print("-"*70)

            print(
                f"Prompt {i+1}/{len(PROMPTS)}"
            )

            print(prompt)



            if torch.cuda.is_available():
                torch.cuda.synchronize()


            start = time.perf_counter()


            with torch.no_grad():

                answer = model.answer_question(
                    encoded_image.cpu(),
                    prompt,
                    tokenizer
                )


            if torch.cuda.is_available():
                torch.cuda.synchronize()


            generation_time = (
                time.perf_counter()
                -
                start
            )


            total_time = (
                encode_time
                +
                generation_time
            )


            tokens = len(
                tokenizer.encode(answer)
            )


            token_speed = (
                tokens / generation_time
            )


            print("\nAnswer:")
            print(answer)


            print("\nTiming:")
            print(
                f"Encode      : {encode_time:.3f}s"
            )

            print(
                f"Generation  : {generation_time:.3f}s"
            )

            print(
                f"Total       : {total_time:.3f}s"
            )

            print(
                f"Tokens/sec  : {token_speed:.2f}"
            )


            rows.append(
                [
                    img_name,
                    prompt,
                    encode_time,
                    generation_time,
                    total_time,
                    tokens,
                    token_speed,
                    answer
                ]
            )


            txt.write("="*70)
            txt.write("\nPROMPT:\n")
            txt.write(prompt)

            txt.write("\n\nANSWER:\n")
            txt.write(answer)

            txt.write("\n\n")


            total_generation += generation_time
            count += 1



# ============================================================
# SAVE CSV
# ============================================================


with open(
    OUTPUT_CSV,
    "w",
    newline=""
) as f:


    writer = csv.writer(f)


    writer.writerow(
        [
            "Image",
            "Prompt",
            "Encode_sec",
            "Generation_sec",
            "Total_sec",
            "Tokens",
            "Tokens_sec",
            "Answer"
        ]
    )


    writer.writerows(rows)



# ============================================================
# SUMMARY
# ============================================================

print("\n")
print("=" * 80)
print("SUMMARY")
print("=" * 80)


print(
    "Images:",
    len(images)
)


print(
    "Queries:",
    count
)


print(
    "Average generation:",
    total_generation/count,
    "sec"
)


print("\nSaved:")
print(OUTPUT_CSV)
print(OUTPUT_DIR)
