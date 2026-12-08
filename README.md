# Monitor de Vibraciones y Aceleración — Motor AC (ESP32 + MPU6050)

Sistema embebido + dashboard web local en tiempo real para medir vibraciones, aceleración y armónicos (FFT) en un motor AC usando **ESP32 DevKit**, **MPU6050 (GY-521)** y **LED RGB**.

## Características principales

- **Firmware ESP32 Wi-Fi + USB sin librerías externas** ([monitor_vibraciones_mpu6050.ino](firmware_esp32/monitor_vibraciones_mpu6050/monitor_vibraciones_mpu6050.ino)):
  - **Conectividad Wi-Fi inalámbrica** (TCP puerto `3333` + autodescubrimiento UDP puerto `4210`) sin tener la PC pegada al motor, con respaldo automático a Punto de Acceso propio (`MonitorMotorAC`, IP `192.168.4.1`) y soporte simultáneo por USB Serial.
  - Muestreo por registros I2C a **500 Hz** (rango `±8g`) con autodetección de `SDA`/`SCL` (`22/21` o `21/22`) y direcciones `0x68`/`0x69`.
  - **Compensación automática de gravedad** (seguidor DC ~1.0 Hz) sin necesidad de calibración manual.
  - Detección de **MPU desconectado** y recuperación automática del bus I2C (9 pulsos en `SCL`).
  - Indicador visual con **LED RGB** (secuencia `Rojo → Verde → Azul` al conectar; Azul: todo bien, Verde: alerta, Rojo: MPU desconectado / motor apagado / pico peligroso).
- **Dashboard en vivo y servidor local** ([server.py](server.py) + [static/index.html](static/index.html)):
  - **Auto-ajuste por armónicos (Señales y Sistemas):** al cambiar de motor, analiza 5 s de vibración en el dominio de la frecuencia (FFT 3D, frecuencia fundamental $f_1$, armónicos $2f_1\dots 5f_1$, $\text{THD}_v$, RMS, Factor de Cresta y piso de ruido) para calcular y sincronizar automáticamente los umbrales de Reposo, Alerta y Peligro.
  - Gráfica en tiempo real de aceleración en ejes `X, Y, Z` (`m/s²`) y espectro de frecuencia **FFT** en vivo.
  - Alertas automáticas: **MPU desconectado**, **motor apagado / en reposo** y **picos elevados / peligrosos**.
  - **Exportación CSV por sesión** con nombre único automático, **selección de rango horario específico** (ej. `15:30:00` a `15:45:00`) y opción de descargar **solo resumen**, **solo sesión completa** o **ambos archivos**.
  - **Modo Simulación** integrado para pruebas sin hardware conectado.

## Formato del CSV de resumen

```csv
Eje,Tiempo_Reposo_s,Porcentaje_Reposo,Pico_Max,Pico_Min,Promedio_Picos,Mediana_Picos,Frecuencia_Dominante_Hz
```

## Conexiones finales (ESP32 de 30 pines)

| Señal | ESP32 DevKit (30 pines) | Protección / Componente | Destino |
| :--- | :--- | :--- | :--- |
| Alimentación | `3V3` | Capacitor `100 nF (104)` entre `VCC` y `GND` junto al sensor | `GY-521 VCC` |
| Tierra | `GND` | Malla del cable blindado aterrizada **solo en la ESP32** | `GY-521 GND` y `AD0` |
| I2C Datos | `D22` (`GPIO 22`) | Resistencia `150 Ω` en serie (lado ESP32) | `GY-521 SDA` |
| I2C Reloj | `D21` (`GPIO 21`) | Resistencia `150 Ω` en serie (lado ESP32) | `GY-521 SCL` |
| LED Rojo | `D25` (`GPIO 25`) | Resistencia limitadora | LED RGB (R) |
| LED Azul | `D26` (`GPIO 26`) | Resistencia limitadora | LED RGB (B) |
| LED Verde | `D27` (`GPIO 27`) | Resistencia limitadora | LED RGB (G) |

## Requisitos y ejecución

1. **Requisitos en PC:** Python 3.9+ y `pyserial` (`pip install pyserial`).
2. **Cargar firmware:** abre `firmware_esp32/monitor_vibraciones_mpu6050/monitor_vibraciones_mpu6050.ino` en Arduino IDE y súbelo a tu ESP32.
3. **Abrir dashboard:** ejecuta `iniciar_dashboard.bat` (Windows) o corre:
   ```bash
   python server.py
   ```
   Luego abre `http://127.0.0.1:8000` en tu navegador.
