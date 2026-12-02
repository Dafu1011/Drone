# -*- coding: utf-8 -*-
r"""CityAVOS local Qwen3.5 multimodal OpenAI-compatible server.

Supports (auto-detected from config.json):
  - Qwen3.5-9B-FP8            (compressed-tensors FP8)
  - Qwen3.5-35B-A3B-GPTQ-Int4 (GPTQ 4-bit)

Routes: GET /, GET /v1/models, POST /v1/chat/completions.
Chat completions return exactly one CityAVOS action, constrained during decoding.
The latest user's currently legal set is honored; otherwise use seven moves.
Thinking and free-form output are disabled; token budget covers an action + EOS.
The model must fit on the chosen physical GPU; other GPUs are hidden.

Example (Windows CMD):
    conda activate qwen_vl
    set QWEN_MODEL_PATH=C:\hjy\models\Qwen3.5-35B-A3B-GPTQ-Int4
    set QWEN_GPU=1
    python qwen3vl_server.py
"""

import os
import ast
import re
import json
import time
import uuid
import threading
import traceback
import subprocess
from pathlib import Path

# Must precede importing torch.
# Resolve the physical nvidia-smi index to a UUID: CUDA's ordering can differ.
# Hide all other GPUs even from loaders that override device_map.
PHYSICAL_GPU_INDEX = int(os.getenv("QWEN_GPU", "1"))
gpu_uuid = subprocess.check_output(
    ["nvidia-smi", f"--id={PHYSICAL_GPU_INDEX}", "--query-gpu=uuid", "--format=csv,noheader"],
    text=True,
).strip()
if not gpu_uuid.startswith("GPU-") or "\n" in gpu_uuid:
    raise RuntimeError(f"Cannot resolve QWEN_GPU={PHYSICAL_GPU_INDEX} to one GPU UUID")
os.environ["CUDA_VISIBLE_DEVICES"] = gpu_uuid
os.environ.setdefault("PYTORCH_CUDA_ALLOC_CONF", "expandable_segments:True")
if os.name == "nt":
    # Eager Torch avoids Inductor's Triton compiler dependency on Windows.
    os.environ.setdefault("TORCHDYNAMO_DISABLE", "1")

import torch
from fastapi import FastAPI, HTTPException
from pydantic import BaseModel, ConfigDict
from transformers import AutoProcessor, AutoModelForImageTextToText
from transformers.models.auto.configuration_auto import CONFIG_MAPPING

if "qwen3_5_moe" not in CONFIG_MAPPING:
    raise RuntimeError(
        "Installed Transformers does not support Qwen3.5 MoE. "
        'In qwen_vl run: python -m pip install -U "transformers>=5.5.0,<6" accelerate optimum'
    )

# Only needed for FP8 (compressed-tensors) models.
try:
    from transformers import CompressedTensorsConfig
except ImportError:
    CompressedTensorsConfig = None


# -------- User-configurable settings --------
MODEL_PATH = Path(os.getenv("QWEN_MODEL_PATH", r"C:\hjy\models\Qwen3.5-35B-A3B-GPTQ-Int4"))
MODEL_NAME = os.getenv("QWEN_MODEL_NAME", MODEL_PATH.name.lower())
GPU_INDEX = 0  # Logical index after masking to the selected physical GPU.
HOST = os.getenv("QWEN_HOST", "127.0.0.1")
PORT = int(os.getenv("QWEN_PORT", "8001"))
# Accept up to 5 images per request; QWEN_MAX_IMAGES overrides this default.
MAX_IMAGES = int(os.getenv("QWEN_MAX_IMAGES", "5"))
# Pin to the only visible GPU, with no automatic offload.
DEVICE_MAP = "cuda:0"

MODEL_LOCK = threading.Lock()
app = FastAPI(title="CityAVOS Qwen3.5 Local Vision API")


class ChatRequest(BaseModel):
    model_config = ConfigDict(extra="allow")
    model: str = MODEL_NAME
    messages: list
    max_tokens: int | None = 64
    temperature: float | None = 0.0
    chat_template_kwargs: dict | None = None
    stream: bool = False


ACTION_NAMES = ("Go Up", "Go Down", "Turn Left", "Turn Right",
                "Go Forward", "Go Left", "Go Right", "Stop")


def legal_actions(messages):
    """Honor the current CityAVOS boundary/loop restrictions, not old turns."""
    message = next((m for m in reversed(messages) if m.get("role") == "user"), {})
    content = message.get("content", "")
    text = content if isinstance(content, str) else "\n".join(
        item.get("text", "") for item in content if item.get("type") == "text"
    )
    declarations = list(re.finditer(r"currently legal set\s*:\s*([^\r\n]*)", text, re.I))
    if not declarations:
        # CityAVOS excludes Stop from normal navigation choices.
        return list(ACTION_NAMES[:-1])
    match = re.match(r"\s*(\[[^\]]*\])", declarations[-1].group(1))
    if match is None:
        raise ValueError("Malformed currently legal set")
    try:
        actions = ast.literal_eval(match.group(1))
    except (ValueError, SyntaxError) as exc:
        raise ValueError("Malformed currently legal set") from exc
    if not isinstance(actions, list) or not actions or any(
        not isinstance(action, str) or action not in ACTION_NAMES for action in actions
    ):
        raise ValueError("Currently legal set must contain supported CityAVOS actions")
    return list(dict.fromkeys(actions))


def action_token_constraint(tokenizer, actions, prompt_tokens, eos_token_id):
    """Only permit token paths spelling one legal action followed by EOS."""
    if isinstance(eos_token_id, (list, tuple)):
        eos_token_id = eos_token_id[0] if eos_token_id else None
    if eos_token_id is None:
        raise RuntimeError("Action generation requires an EOS token")
    prefixes = {}
    longest = 0
    for action in actions:
        ids = tokenizer.encode(action, add_special_tokens=False)
        if not ids or tokenizer.decode(ids, skip_special_tokens=True) != action:
            raise RuntimeError(f"Cannot tokenize action exactly: {action!r}")
        longest = max(longest, len(ids) + 1)
        path = ids + [int(eos_token_id)]
        for index, token in enumerate(path):
            prefixes.setdefault(tuple(path[:index]), set()).add(token)

    def allowed_tokens(batch_id, input_ids):
        suffix = tuple(input_ids[prompt_tokens:].tolist())
        allowed = prefixes.get(suffix)
        if not allowed:
            raise RuntimeError("Generated tokens left the legal action prefix tree")
        return sorted(allowed)

    return allowed_tokens, longest, int(eos_token_id)


def log_gpu(tag: str):
    if not torch.cuda.is_available():
        return
    device = torch.device(f"cuda:{GPU_INDEX}")
    free_bytes, total_bytes = torch.cuda.mem_get_info(device)
    print(
        f"[QWEN35][GPU {GPU_INDEX}] {tag}: "
        f"allocated={torch.cuda.memory_allocated(device) / 2**30:.2f} GiB, "
        f"reserved={torch.cuda.memory_reserved(device) / 2**30:.2f} GiB, "
        f"free={free_bytes / 2**30:.2f}/{total_bytes / 2**30:.2f} GiB",
        flush=True,
    )


def detect_quant_method(model_path: Path) -> str:
    """Return a normalized quantization method string from config.json."""
    cfg_path = model_path / "config.json"
    if not cfg_path.exists():
        return "unknown"
    with cfg_path.open("r", encoding="utf-8") as f:
        cfg = json.load(f)
    qcfg = cfg.get("quantization_config") or {}
    method = (
        qcfg.get("quant_method")
        or qcfg.get("quantization_method")
        or qcfg.get("quantization")
        or "none"
    )
    return str(method).lower().replace("_", "-")


def convert_messages(messages: list):
    """Convert OpenAI image_url messages into HF multimodal image messages."""
    output = []
    image_count = 0
    for message in messages:
        if not isinstance(message, dict):
            raise ValueError("Each message must be an object")
        role = message.get("role", "user")
        content = message.get("content", "")
        if isinstance(content, str):
            output.append({"role": role, "content": [{"type": "text", "text": content}]})
            continue
        if not isinstance(content, list):
            raise ValueError("Message content must be a string or list")
        items = []
        for item in content:
            kind = item.get("type")
            if kind == "text":
                items.append({"type": "text", "text": item.get("text", "")})
            elif kind in ("image_url", "image"):
                image_url = item.get("image_url") if kind == "image_url" else item.get("image")
                if isinstance(image_url, dict):
                    image_url = image_url.get("url")
                if not isinstance(image_url, str) or not image_url:
                    raise ValueError("Image has no URL/base64 data")
                # Do not silently rewrite/resize images; comparable visual inputs matter.
                items.append({"type": "image", "image": image_url})
                image_count += 1
            else:
                raise ValueError(f"Unsupported content item type: {kind}")
        output.append({"role": role, "content": items})
    if image_count > MAX_IMAGES:
        raise ValueError(f"This endpoint accepts at most {MAX_IMAGES} image(s) per request")
    return output, image_count


# -------- Pre-flight checks --------
if not MODEL_PATH.is_dir():
    raise RuntimeError(
        f"Model directory does not exist: {MODEL_PATH}. "
        "Set QWEN_MODEL_PATH to the folder containing config.json."
    )
if not (MODEL_PATH / "config.json").exists():
    raise RuntimeError(f"Missing config.json in {MODEL_PATH}; model download may be incomplete")
if not torch.cuda.is_available():
    raise RuntimeError("CUDA is not available. Install compatible CUDA-enabled PyTorch in qwen_vl.")
if not (0 <= GPU_INDEX < torch.cuda.device_count()):
    raise RuntimeError(f"QWEN_GPU={GPU_INDEX} is invalid; detected {torch.cuda.device_count()} GPU(s)")

QUANT_METHOD = detect_quant_method(MODEL_PATH)
CAPABILITY = torch.cuda.get_device_capability(GPU_INDEX)
IS_FP8 = QUANT_METHOD in ("compressed-tensors", "fp8", "compressed")
IS_GPTQ = QUANT_METHOD == "gptq"

if IS_GPTQ:
    try:
        from gptqmodel import GPTQModel, BACKEND
    except ImportError as exc:
        raise RuntimeError(
            "GPTQModel is missing or cannot be imported in this Python environment. "
            "In qwen_vl run: python -m pip install -U gptqmodel --no-build-isolation "
            '\"huggingface-hub>=1.31.0,<2.0\". '
            f"Original import error: {exc}"
        ) from exc

if IS_FP8 and CAPABILITY < (8, 9):
    raise RuntimeError(
        f"FP8 optimized inference needs SM89+ but GPU {GPU_INDEX} is "
        f"SM{CAPABILITY[0]}{CAPABILITY[1]}. Use a non-FP8 model or another GPU."
    )
if IS_GPTQ and CAPABILITY < (8, 0):
    raise RuntimeError(
        f"GPTQ inference needs SM80+ (Ampere or newer) but GPU {GPU_INDEX} is "
        f"SM{CAPABILITY[0]}{CAPABILITY[1]}."
    )
if IS_FP8 and CompressedTensorsConfig is None:
    raise RuntimeError(
        "Model uses compressed-tensors FP8 but Transformers lacks CompressedTensorsConfig. "
        "Upgrade transformers / compressed-tensors."
    )

DEVICE = torch.device(f"cuda:{GPU_INDEX}")
print("[QWEN35] Model path:", MODEL_PATH, flush=True)
print("[QWEN35] Served model name:", MODEL_NAME, flush=True)
print("[QWEN35] Quantization:", QUANT_METHOD, flush=True)
print("[QWEN35] GPU:", GPU_INDEX, torch.cuda.get_device_name(GPU_INDEX), flush=True)
print("[QWEN35] Physical GPU:", PHYSICAL_GPU_INDEX, gpu_uuid, flush=True)
print("[QWEN35] CUDA capability:", CAPABILITY, flush=True)
print("[QWEN35] Device map:", DEVICE_MAP, flush=True)
log_gpu("before load")

# Build load kwargs based on the detected quantization format.
load_kwargs = dict(
    local_files_only=True,
    dtype="auto",
    device_map=DEVICE_MAP,
    attn_implementation="sdpa",
)
if IS_FP8:
    load_kwargs["quantization_config"] = CompressedTensorsConfig(use_optimized_inference=True)
# GPTQ uses the native architecture-aware loader below, with the Torch backend.

load_started = time.perf_counter()
try:
    processor = AutoProcessor.from_pretrained(str(MODEL_PATH), local_files_only=True)
    if IS_GPTQ:
        # Native loader understands Qwen3.5 MoE exclusions and expert layout.
        # Torch backend avoids runtime compilation of ExLlama/Triton on Windows.
        print("[QWEN35] Loading via native GPTQModel / GPTQ_TORCH", flush=True)
        gptq_wrapper = GPTQModel.from_quantized(
            str(MODEL_PATH),
            device_map={"": DEVICE_MAP} if DEVICE_MAP.startswith("cuda:") else DEVICE_MAP,
            backend=BACKEND.GPTQ_TORCH,
            # This local checkpoint stores symmetric int4 zeros as 0x88888888
            # (v2), but omits format metadata. Avoid adding the v1 zero offset.
            format=os.getenv("QWEN_GPTQ_FORMAT", "gptq_v2"),
            local_files_only=True,
            dtype=torch.bfloat16,
            attn_implementation="sdpa",
        )
        model = gptq_wrapper.model.eval()
    else:
        model = AutoModelForImageTextToText.from_pretrained(str(MODEL_PATH), **load_kwargs).eval()
except Exception as exc:
    print("[QWEN35] Model failed to load:", repr(exc), flush=True)
    print(
        "[QWEN35] Check transformers, torch, accelerate, gptqmodel/optimum, "
        "and GPU free VRAM.",
        flush=True,
    )
    raise

print(f"[QWEN35] Loaded in {time.perf_counter() - load_started:.2f}s", flush=True)
print("[QWEN35] Device map:", getattr(model, "hf_device_map", "not reported"), flush=True)
log_gpu("after load")


@app.get("/")
def root():
    return {"status": "ok", "model": MODEL_NAME, "gpu_index": GPU_INDEX,
            "physical_gpu_index": PHYSICAL_GPU_INDEX, "gpu_uuid": gpu_uuid, "quant": QUANT_METHOD}


@app.get("/v1/models")
def models():
    return {
        "object": "list",
        "data": [{"id": MODEL_NAME, "object": "model", "owned_by": "local"}],
    }


@app.post("/v1/chat/completions")
def chat_completions(req: ChatRequest):
    if req.model != MODEL_NAME:
        raise HTTPException(
            status_code=404,
            detail=f"Model {req.model!r} unavailable; use {MODEL_NAME!r}",
        )
    if req.stream:
        raise HTTPException(status_code=400, detail="Streaming is not implemented by this local server")

    with MODEL_LOCK:
        started = time.perf_counter()
        try:
            converted, image_count = convert_messages(req.messages)
            actions = legal_actions(req.messages)
            thinking = False
            converted.append({"role": "user", "content": [{"type": "text", "text":
                "Return exactly one action from: " + ", ".join(actions)
                + ". Output only its exact name, without explanation or punctuation."}]})

            preprocess_started = time.perf_counter()
            inputs = processor.apply_chat_template(
                converted,
                tokenize=True,
                add_generation_prompt=True,
                enable_thinking=thinking,
                return_dict=True,
                return_tensors="pt",
            )
            inputs.pop("token_type_ids", None)
            inputs = inputs.to(DEVICE)

            # GPTQ models sometimes need the vision tensors to match the model's
            # compute dtype (usually bf16 for Qwen3.5 MoE). Cast defensively.
            if "pixel_values" in inputs and inputs["pixel_values"].is_floating_point():
                target_dtype = getattr(model, "dtype", None)
                if target_dtype is not None and inputs["pixel_values"].dtype != target_dtype:
                    inputs["pixel_values"] = inputs["pixel_values"].to(target_dtype)

            if image_count and not any(k.startswith("pixel_values") for k in inputs.keys()):
                raise RuntimeError(
                    "Image inputs were not processed (no pixel_values). "
                    "Check Qwen3.5-compatible Transformers / AutoProcessor."
                )
            prompt_tokens = int(inputs["input_ids"].shape[-1])
            preprocess_s = time.perf_counter() - preprocess_started

            allowed_tokens, max_new_tokens, eos_token_id = action_token_constraint(
                processor.tokenizer, actions, prompt_tokens,
                model.generation_config.eos_token_id,
            )
            # Reserve exactly enough space for every action plus EOS, even if
            # a client requests too few tokens. Never return a partial action.
            infer_started = time.perf_counter()
            with torch.inference_mode():
                generated = model.generate(
                    **inputs,
                    max_new_tokens=max_new_tokens,
                    do_sample=False,
                    use_cache=True,
                    prefix_allowed_tokens_fn=allowed_tokens,
                    eos_token_id=eos_token_id,
                    min_new_tokens=0,
                    min_length=0,
                    num_beams=1,
                    forced_bos_token_id=None,
                    forced_eos_token_id=None,
                )
            torch.cuda.synchronize(DEVICE)
            inference_s = time.perf_counter() - infer_started

            new_ids = generated[0, inputs["input_ids"].shape[-1]:]
            completion_tokens = int(new_ids.numel())
            response_text = processor.decode(
                new_ids,
                skip_special_tokens=True,
                clean_up_tokenization_spaces=False,
            ).strip()
            if response_text not in actions:
                raise RuntimeError(f"Model did not return a legal action: {response_text!r}")
            finish = "stop"
            elapsed = time.perf_counter() - started
            print(
                f"[QWEN35] images={image_count} thinking={thinking} "
                f"prompt_tokens={prompt_tokens} output_tokens={completion_tokens} "
                f"preprocess={preprocess_s:.2f}s inference={inference_s:.2f}s "
                f"total={elapsed:.2f}s result={response_text[:100]!r}",
                flush=True,
            )
            return {
                "id": "chatcmpl-" + uuid.uuid4().hex[:12],
                "object": "chat.completion",
                "created": int(time.time()),
                "model": MODEL_NAME,
                "choices": [{
                    "index": 0,
                    "message": {"role": "assistant", "content": response_text},
                    "finish_reason": finish,
                }],
                "usage": {
                    "prompt_tokens": prompt_tokens,
                    "completion_tokens": completion_tokens,
                    "total_tokens": prompt_tokens + completion_tokens,
                },
            }
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        except HTTPException:
            raise
        except Exception as exc:
            print("[QWEN35] ERROR", repr(exc), flush=True)
            traceback.print_exc()
            raise HTTPException(status_code=500, detail=f"{type(exc).__name__}: {exc}") from exc
        # Intentionally do NOT gc.collect() / empty_cache() per request.
        # Avoids repeated allocator churn.


if __name__ == "__main__":
    import uvicorn
    print(f"[QWEN35] Serving at http://{HOST}:{PORT}", flush=True)
    uvicorn.run(app, host=HOST, port=PORT, log_level="info", workers=1)
