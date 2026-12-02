@echo off
title Monitor de Vibraciones - Motor AC
cd /d "%~dp0"
echo Iniciando Dashboard de Vibraciones (ESP32 + MPU6050)...
python server.py
pause
