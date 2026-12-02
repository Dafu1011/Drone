@echo off
setlocal
rem GPTQ_TORCH does not require an MSVC/CUDA extension build.
set "PYTHONIOENCODING=utf-8"
call "C:\hjy\software\anconda\condabin\conda.bat" activate qwen_vl
if errorlevel 1 exit /b 1
cd /d "%~dp0"
if not defined QWEN_MODEL_PATH set "QWEN_MODEL_PATH=C:\hjy\models\Qwen3.5-35B-A3B-GPTQ-Int4"
set "QWEN_GPU=1"
python qwen3vl_server.py
exit /b %errorlevel%
