# Qwen3.5 本地服务

模型：`C:\hjy\models\Qwen3.5-35B-A3B-GPTQ-Int4`。
环境：`C:\hjy\software\anconda\envs\qwen_vl`。
监听 `127.0.0.1:8001`。启动脚本固定模型使用物理 GPU 1，仿真使用 GPU 0。
用 `start_simulation_gpu0.cmd` 启动仿真，固定 Unreal 图形适配器为 0。
服务在导入 Torch 前将所选物理 GPU 的 UUID 写入 `CUDA_VISIBLE_DEVICES`，
让加载器只看见这一张卡。日志中的 `cuda:0` 是进程内编号；
`Physical GPU` 日志和健康接口的 `physical_gpu_index`、`gpu_uuid` 标识物理卡。

## 环境准备

本机检查：Python 3.11、torch 2.11.0+cu128，CUDA 可用；
原 Transformers 4.51.0 不支持 Qwen3.5 MoE，需要升级。
依赖已在本机安装，通常直接运行 `start_qwen.cmd`。以下命令用于环境准备。

```bat
conda activate qwen_vl
cd /d C:\hjy\project\qwen
python -m pip freeze > requirements-before-upgrade.txt
python -m pip install -U "transformers>=5.5.0,<6" "huggingface-hub>=1.31.0,<2.0" accelerate optimum
python -m pip install -U gptqmodel --no-build-isolation "huggingface-hub>=1.31.0,<2.0"
python -m pip check
python -c "from transformers import Qwen3_5MoeForConditionalGeneration; import gptqmodel, torch; print(torch.__version__, torch.cuda.is_available())"
python qwen3vl_server.py
```

服务现使用 GPTQModel 原生 Qwen3.5 MoE 加载器及 GPTQ_TORCH 后端，
不再经过 Optimum 的通用量化层替换路径，也不编译 ExLlama/Triton 扩展。
Torch 后端仍使用指定 GPU，但性能需要实际测量。原来的 auto-gptq 0.7.1 不能代替 GPTQModel。
这份本地权重缺少 format 字段；跨分片抽查的对称 int4 零点为 `0x88888888`。
服务显式使用 `gptq_v2`，避免按 v1 再加零点偏移导致重复乱码。
这是针对当前权重的设置，换其他 GPTQ 权重时需核对，可用 `QWEN_GPTQ_FORMAT` 覆盖。
Windows 默认设置 `TORCHDYNAMO_DISABLE=1`，避免 Torch Inductor 编译依赖。

2026-10-17 验证：原生加载成功；聊天接口对 `Reply with only OK.` 返回 `OK`，
`finish_reason=stop`。这是文本冒烟测试，图片请求尚未验证。
Windows 的 GPTQModel 安装及内核兼容性需要实际验证；若安装失败，应保留完整错误信息，
按 GPTQModel 官方安装说明匹配 PyTorch/Windows 版本，不要反复安装旧 AutoGPTQ。

依赖就绪后，也可运行 `start_qwen.cmd`，脚本会激活环境并启动服务。
首次加载需要读取全部权重；单卡显存是否足够需以实际加载与请求为准。
服务固定单卡，忽略 `QWEN_DEVICE_MAP`；显存不足时报错，不自动占用仿真显卡。

## 验证接口

在另一个 PowerShell 窗口执行：

```powershell
Invoke-RestMethod http://127.0.0.1:8001/v1/models
$body = @{
    model = 'qwen3.5-35b-a3b-gptq-int4'
    messages = @(@{role='user'; content='Hello'})
    max_tokens = 64
    stream = $false
} | ConvertTo-Json -Depth 6
Invoke-RestMethod http://127.0.0.1:8001/v1/chat/completions -Method Post -ContentType 'application/json' -Body $body
```

客户端 Base URL：`http://127.0.0.1:8001/v1`；模型名：`qwen3.5-35b-a3b-gptq-int4`。
当前接口不支持流式输出，默认最多生成 64 token、每次接收 5 张图片。
可用 `QWEN_MAX_GENERATE_TOKENS` 调整输出上限。直接运行 Python 时，`QWEN_GPU`
选择 nvidia-smi 的物理显卡编号（默认 1）；启动脚本固定该值为 1。

参考：
- https://huggingface.co/docs/transformers/v5.5.0/en/model_doc/qwen3_5_moe
- https://huggingface.co/docs/transformers/main/en/quantization/gptq
- https://github.com/ModelCloud/GPTQModel

