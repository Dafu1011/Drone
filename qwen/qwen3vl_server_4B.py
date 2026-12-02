# ============================================================
# qwen3vl_server.py
# 2026-10-04
# - Windows 本地 Qwen3-VL-4B-Instruct 服务
# - 使用 Transformers 直接加载，不依赖 vLLM
# - OpenAI 兼容接口：GET /v1/models / POST /v1/chat/completions
# ============================================================

import os
import gc
import time
import uuid
import threading


# 2026-xx-xx 修改：本进程只使用物理 GPU1（nvidia-smi 中 Index=1）
# 注意：必须放在 import torch 之前
os.environ["CUDA_VISIBLE_DEVICES"] = "1"

# 2026-10-04 修改：降低动态 CUDA 分配产生的显存碎片风险
os.environ.setdefault(
    "PYTORCH_CUDA_ALLOC_CONF",
    "expandable_segments:True",
)




import torch
from fastapi import FastAPI, HTTPException
from pydantic import BaseModel, ConfigDict
from transformers import AutoProcessor, AutoModelForMultimodalLM

MODEL_PATH = r"C:\hjy\models\Qwen3-VL-4B-Instruct"
MODEL_NAME = "qwen3-vl-4b"

HOST = "127.0.0.1"
PORT = 8001

# 2026-10-04 修改：限制 Qwen 模型权重占用 GPU，给 DINO/SAM 留显存
GPU_MAX_MEMORY = "20GiB"
CPU_MAX_MEMORY = "24GiB"
OFFLOAD_FOLDER = r"C:\hjy\models\qwen3vl_offload"

os.makedirs(OFFLOAD_FOLDER, exist_ok=True)

# 2026-10-04 修改：限制同时只执行一个本地模型请求，避免并发叠加显存
MODEL_LOCK = threading.Lock()


def print_cuda_memory(tag):
    """简短打印当前 Qwen 进程与整卡可用显存。"""
    if not torch.cuda.is_available():
        return

    allocated = torch.cuda.memory_allocated(0) / 1024**3
    reserved = torch.cuda.memory_reserved(0) / 1024**3

    try:
        free_bytes, total_bytes = torch.cuda.mem_get_info(0)
        free_gb = free_bytes / 1024**3
        total_gb = total_bytes / 1024**3

        print(
            f"[LOCAL QWEN][VRAM] {tag} | "
            f"allocated={allocated:.2f}GB | "
            f"reserved={reserved:.2f}GB | "
            f"global_free={free_gb:.2f}/{total_gb:.2f}GB"
        )
    except Exception:
        print(
            f"[LOCAL QWEN][VRAM] {tag} | "
            f"allocated={allocated:.2f}GB | "
            f"reserved={reserved:.2f}GB"
        )


print("=" * 70)
print("[LOCAL QWEN] Loading Qwen3-VL-4B-Instruct...")
print("[LOCAL QWEN] MODEL_PATH =", MODEL_PATH)
print("[LOCAL QWEN] GPU_MAX_MEMORY =", GPU_MAX_MEMORY)
print("[LOCAL QWEN] CPU_MAX_MEMORY =", CPU_MAX_MEMORY)

load_start = time.perf_counter()

processor = AutoProcessor.from_pretrained(
    MODEL_PATH,
    local_files_only=True,
)

# ============================================================
# 原代码：
#
# model = AutoModelForMultimodalLM.from_pretrained(
#     MODEL_PATH,
#     device_map="auto",
#     attn_implementation="sdpa",
#     local_files_only=True,
# )
# ============================================================

# 2026-10-04 修改：限制 GPU 权重占用，超出部分自动放到 CPU
model = AutoModelForMultimodalLM.from_pretrained(
    MODEL_PATH,
    device_map="auto",
    max_memory={
        0: GPU_MAX_MEMORY,
        "cpu": CPU_MAX_MEMORY,
    },
    offload_folder=OFFLOAD_FOLDER,
    offload_state_dict=True,
    attn_implementation="sdpa",
    local_files_only=True,
)

model.eval()

print(
    f"[LOCAL QWEN] Model loaded in "
    f"{time.perf_counter() - load_start:.2f}s"
)

# 2026-10-04 修改：输出实际 device_map，确认是否发生 CPU offload
if hasattr(model, "hf_device_map"):
    print("[LOCAL QWEN] hf_device_map =", model.hf_device_map)

if torch.cuda.is_available():
    print("[LOCAL QWEN] CUDA device:", torch.cuda.get_device_name(0))

    capability = torch.cuda.get_device_capability(0)
    print("[LOCAL QWEN] CUDA compute capability:", capability)

    if capability < (8, 9):
        print(
            "[LOCAL QWEN WARNING] GPU compute capability is below 8.9. "
            "FP8 may not be supported efficiently on this GPU."
        )

    print_cuda_memory("after model load")

print("=" * 70)

app = FastAPI(
    title="Local Qwen3-VL-4B OpenAI-compatible Server"
)


class ChatRequest(BaseModel):
    model_config = ConfigDict(extra="allow")

    model: str = MODEL_NAME
    messages: list
    max_tokens: int | None = 16
    temperature: float | None = 0.0


def convert_openai_messages(messages):
    converted_messages = []

    for message in messages:
        role = message.get("role", "user")
        content = message.get("content", "")

        if isinstance(content, str):
            converted_messages.append(
                {
                    "role": role,
                    "content": [
                        {"type": "text", "text": content}
                    ],
                }
            )
            continue

        converted_content = []

        for item in content:
            item_type = item.get("type")

            if item_type == "text":
                converted_content.append(
                    {
                        "type": "text",
                        "text": item.get("text", ""),
                    }
                )

            elif item_type == "image_url":
                image_url_obj = item.get("image_url", {})

                if isinstance(image_url_obj, dict):
                    image_url = image_url_obj.get("url")
                else:
                    image_url = image_url_obj

                if not image_url:
                    raise ValueError(
                        "image_url item does not contain url"
                    )

                converted_content.append(
                    {
                        "type": "image",
                        "image": image_url,
                    }
                )

            elif item_type == "image":
                image_value = item.get("image")

                if not image_value:
                    raise ValueError(
                        "image item does not contain image"
                    )

                converted_content.append(
                    {
                        "type": "image",
                        "image": image_value,
                    }
                )

        converted_messages.append(
            {
                "role": role,
                "content": converted_content,
            }
        )

    return converted_messages


@app.get("/")
def root():
    return {
        "status": "ok",
        "model": MODEL_NAME,
        "api": "http://127.0.0.1:8001/v1",
    }


@app.get("/v1/models")
def models():
    return {
        "object": "list",
        "data": [
            {
                "id": MODEL_NAME,
                "object": "model",
                "owned_by": "local",
            }
        ],
    }


@app.post("/v1/chat/completions")
def chat_completions(req: ChatRequest):
    total_start = time.perf_counter()

    if req.model != MODEL_NAME:
        raise HTTPException(
            status_code=404,
            detail=(
                f"Unknown local model: {req.model}. "
                f"Use {MODEL_NAME}."
            ),
        )

    # 2026-10-04 修改：显式初始化，便于 finally 释放临时 Tensor
    inputs = None
    generated_ids = None
    generated_ids_trimmed = None

    try:
        # 2026-10-04 修改：单请求串行，避免多个 generate 同时占 GPU
        with MODEL_LOCK:
            print_cuda_memory("before request")

            qwen_messages = convert_openai_messages(req.messages)

            preprocess_start = time.perf_counter()

            inputs = processor.apply_chat_template(
                qwen_messages,
                tokenize=True,
                add_generation_prompt=True,
                return_dict=True,
                return_tensors="pt",
            )

            inputs.pop("token_type_ids", None)

            # 保留原行为：把输入送到模型主执行设备
            inputs = inputs.to(model.device)

            preprocess_time = (
                time.perf_counter() - preprocess_start
            )

            print(
                f"[LOCAL QWEN] preprocess = "
                f"{preprocess_time:.3f}s"
            )

            print_cuda_memory("after preprocess")

            inference_start = time.perf_counter()

            max_new_tokens = req.max_tokens or 16
            max_new_tokens = max(1, min(int(max_new_tokens), 64))

            with torch.inference_mode():
                generated_ids = model.generate(
                    **inputs,
                    max_new_tokens=max_new_tokens,
                    do_sample=False,
                    use_cache=True,
                )

            if torch.cuda.is_available():
                torch.cuda.synchronize()

            inference_time = (
                time.perf_counter() - inference_start
            )

            print_cuda_memory("after inference")

            generated_ids_trimmed = [
                output_ids[len(input_ids):]
                for input_ids, output_ids
                in zip(inputs.input_ids, generated_ids)
            ]

            decode_start = time.perf_counter()

            output_text = processor.batch_decode(
                generated_ids_trimmed,
                skip_special_tokens=True,
                clean_up_tokenization_spaces=False,
            )[0].strip()

            decode_time = (
                time.perf_counter() - decode_start
            )

            total_time = (
                time.perf_counter() - total_start
            )

            print(
                f"[LOCAL QWEN] inference = "
                f"{inference_time:.3f}s"
            )
            print(
                f"[LOCAL QWEN] decode = "
                f"{decode_time:.3f}s"
            )
            print(
                f"[LOCAL QWEN] total = "
                f"{total_time:.3f}s"
            )
            print(
                f"[LOCAL QWEN] result = "
                f"{output_text!r}"
            )

            response = {
                "id": f"chatcmpl-{uuid.uuid4().hex[:12]}",
                "object": "chat.completion",
                "created": int(time.time()),
                "model": MODEL_NAME,
                "choices": [
                    {
                        "index": 0,
                        "message": {
                            "role": "assistant",
                            "content": output_text,
                        },
                        "finish_reason": "stop",
                    }
                ],
                "usage": {
                    "prompt_tokens": 0,
                    "completion_tokens": 0,
                    "total_tokens": 0,
                },
            }

            return response

    except Exception as e:
        print("[LOCAL QWEN] ERROR:", repr(e))

        raise HTTPException(
            status_code=500,
            detail=f"{type(e).__name__}: {e}",
        )

    finally:
        # ============================================================
        # 2026-10-04 修改：
        # 请求结束后释放输入、输出和临时 CUDA cache。
        # 不卸载模型权重，不改变模型结果。
        # ============================================================
        generated_ids_trimmed = None
        generated_ids = None
        inputs = None

        gc.collect()

        if torch.cuda.is_available():
            torch.cuda.empty_cache()
            print_cuda_memory("after cleanup")


if __name__ == "__main__":
    import uvicorn

    print(
        f"[LOCAL QWEN] Starting server at "
        f"http://{HOST}:{PORT}"
    )

    uvicorn.run(
        app,
        host=HOST,
        port=PORT,
        log_level="info",
    )
