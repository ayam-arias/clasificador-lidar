@echo off
chcp 65001 >nul
title GeoIAN - servidor local con GPU
cd /d "%~dp0"
echo ============================================================
echo  GeoIAN - Clasificador LiDAR en local (GPU / CPU)
echo ============================================================
where python >nul 2>nul || (echo [!] No se encontro Python. Instalalo desde https://www.python.org/downloads/ marcando "Add python.exe to PATH". & pause & exit /b 1)
if not exist ".instalado" (
  echo Instalando dependencias por unica vez...
  python -m pip install --upgrade pip
  python -m pip install -r requirements.txt || (echo [!] Fallo la instalacion. & pause & exit /b 1)
  where nvidia-smi >nul 2>nul && (
    echo Tarjeta NVIDIA detectada: instalando CuPy para CUDA 12...
    python -m pip install cupy-cuda12x || echo [!] CuPy no se pudo instalar: se usara la CPU.
  )
  echo ok> .instalado
)
python servidor_geoian.py --raiz "%~dp0..\.."
pause
