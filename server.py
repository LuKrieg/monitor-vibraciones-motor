"""
Servidor local y analizador en tiempo real para Monitor de Vibraciones de Motor AC
==================================================================================
Conectividad: Wi-Fi (TCP puerto 3333 + autodescubrimiento UDP 4210), USB Serial
              y Modo Simulacion integrado.
Analisis:     FFT, caracterizacion armonica automatica del motor (Senales y Sistemas:
              fundamental f1, armonicos 2f1..5f1, THD, RMS espectral, factor de cresta
              y piso de ruido para auto-calcular umbrales al cambiar de motor),
              deteccion de fallos y exportacion CSV con seleccion de rango horario.

Requisitos: Python 3.9+ y pyserial (sin dependencias adicionales).
Ejecucion:  python server.py
Dashboard:  http://127.0.0.1:8000
"""

from __future__ import annotations

import array
import bisect
import csv
import datetime as dt
import json
import math
import os
import random
import re
import socket
import statistics
import threading
import time
import urllib.parse
import webbrowser
from collections import deque
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import serial
import serial.tools.list_ports

BASE_DIR = Path(__file__).resolve().parent
STATIC_DIR = BASE_DIR / "static"
SESSIONS_DIR = BASE_DIR / "sesiones_csv"
SESSIONS_DIR.mkdir(parents=True, exist_ok=True)

UDP_BEACON_PORT = 4210
DEFAULT_WIFI_PORT = 3333

CSV_HEADERS = [
    "Eje",
    "Tiempo_Reposo_s",
    "Porcentaje_Reposo",
    "Pico_Max",
    "Pico_Min",
    "Promedio_Picos",
    "Mediana_Picos",
    "Frecuencia_Dominante_Hz",
]

FAVICON_SVG = (
    '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 64 64">'
    '<rect width="64" height="64" rx="14" fill="#0b1120"/>'
    '<circle cx="32" cy="32" r="24" fill="none" stroke="#1e293b" stroke-width="3"/>'
    '<path d="M8 34 H17 L22 18 L28 48 L35 14 L41 44 L46 28 L50 34 H56" '
    'fill="none" stroke="#38bdf8" stroke-width="4" stroke-linecap="round" stroke-linejoin="round"/>'
    '<circle cx="35" cy="14" r="3.2" fill="#22c55e"/>'
    '</svg>'
).encode("utf-8")


# ===================== FFT EN PYTHON PURO (RADIX-2) =====================
def fft_radix2(signal: Sequence[float]) -> List[complex]:
    """FFT iterativa Cooley-Tukey para longitudes potencia de 2."""
    n = len(signal)
    if n == 0 or (n & (n - 1)) != 0:
        raise ValueError("La longitud de la FFT debe ser potencia de 2.")

    a = [complex(x, 0.0) for x in signal]
    j = 0
    for i in range(1, n):
        bit = n >> 1
        while j & bit:
            j ^= bit
            bit >>= 1
        j ^= bit
        if i < j:
            a[i], a[j] = a[j], a[i]

    length = 2
    while length <= n:
        ang = -2.0 * math.pi / length
        wlen = complex(math.cos(ang), math.sin(ang))
        half = length // 2
        for i in range(0, n, length):
            w = 1.0 + 0.0j
            for k in range(half):
                u = a[i + k]
                v = a[i + k + half] * w
                a[i + k] = u + v
                a[i + k + half] = u - v
                w *= wlen
        length <<= 1
    return a


def compute_fft_spectrum(
    ts: Sequence[float],
    vals: Sequence[float],
    max_n: int = 512,
    min_freq_hz: float = 1.5,
) -> Tuple[List[float], List[float], float]:
    """
    Calcula espectro de magnitud (con ventana de Hanning) y frecuencia dominante.
    Retorna: (freqs_hz, magnitudes, dominant_freq_hz).
    """
    count = len(vals)
    if count < 32:
        return [], [], 0.0

    n = 1
    limit = min(count, max_n)
    while (n << 1) <= limit:
        n <<= 1
    if n < 32:
        return [], [], 0.0

    seg_t = ts[-n:]
    seg_v = vals[-n:]

    span = seg_t[-1] - seg_t[0]
    fs = (n - 1) / span if span > 1e-4 else 500.0
    if fs <= 10.0 or fs > 5000.0:
        fs = 500.0

    mean_v = sum(seg_v) / n
    windowed = [
        (seg_v[i] - mean_v) * (0.5 - 0.5 * math.cos(2.0 * math.pi * i / (n - 1)))
        for i in range(n)
    ]

    spectrum = fft_radix2(windowed)
    half = n // 2
    scale = 2.0 / (n * 0.5)

    freqs = [k * fs / n for k in range(half)]
    mags = [abs(spectrum[k]) * scale for k in range(half)]

    best_k = -1
    best_mag = 0.0
    for k in range(1, half):
        if freqs[k] < min_freq_hz:
            continue
        if mags[k] > best_mag:
            best_mag = mags[k]
            best_k = k

    if best_k <= 0 or best_mag < 1e-3:
        return freqs, mags, 0.0

    dom_freq = freqs[best_k]
    if 1 < best_k < half - 1:
        y0, y1, y2 = mags[best_k - 1], mags[best_k], mags[best_k + 1]
        denom = (y0 - 2.0 * y1 + y2)
        if abs(denom) > 1e-9:
            delta = 0.5 * (y0 - y2) / denom
            delta = max(-0.5, min(0.5, delta))
            dom_freq = (best_k + delta) * fs / n

    return freqs, mags, round(dom_freq, 2)


# ======= CARACTERIZACION ARMONICA AUTOMATICA (SENALES Y SISTEMAS) =======
def profile_motor_harmonics(
    ts: Sequence[float],
    xs: Sequence[float],
    ys: Sequence[float],
    zs: Sequence[float],
) -> Tuple[bool, Dict[str, object]]:
    """
    Analiza la vibracion normal de cualquier motor AC en el dominio de la frecuencia
    (FFT + armonicos 1x..5x + THD + RMS + Factor de Cresta + piso de ruido) y calcula
    automaticamente los umbrales de Reposo, Alerta y Peligro adaptados a ese motor.
    """
    n = len(ts)
    if n < 128:
        return False, {"error": "Se necesitan al menos 128 muestras (~0.5 s) con el motor encendido."}

    # Verificar que el motor realmente este vibrando (no apagado)
    def axis_rms(vals: Sequence[float]) -> float:
        m = sum(vals) / len(vals)
        return math.sqrt(sum((v - m) ** 2 for v in vals) / len(vals))

    rms_x = axis_rms(xs)
    rms_y = axis_rms(ys)
    rms_z = axis_rms(zs)
    rms_max_axis = max(rms_x, rms_y, rms_z)
    rms_3d = math.sqrt(rms_x ** 2 + rms_y ** 2 + rms_z ** 2)

    peak_x = max(abs(v) for v in xs)
    peak_y = max(abs(v) for v in ys)
    peak_z = max(abs(v) for v in zs)
    overall_peak = max(peak_x, peak_y, peak_z)
    if overall_peak < 0.20 or rms_3d < 0.12:
        return False, {
            "error": (
                f"El motor parece apagado (RMS 3D = {rms_3d:.3f} m/s², pico = {overall_peak:.3f} m/s²). "
                "Enciende el motor en operacion normal antes de auto-detectar sus armonicos."
            )
        }

    # 1) FFT de alta resolucion en los 3 ejes y espectro combinado 3D (invariante a la orientacion)
    fx, mx, _ = compute_fft_spectrum(ts, xs, max_n=2048, min_freq_hz=4.0)
    _, my, _ = compute_fft_spectrum(ts, ys, max_n=2048, min_freq_hz=4.0)
    _, mz, _ = compute_fft_spectrum(ts, zs, max_n=2048, min_freq_hz=4.0)
    if len(fx) < 16:
        return False, {"error": "No fue posible calcular el espectro FFT del motor."}

    mag_3d = [math.sqrt(mx[k] ** 2 + my[k] ** 2 + mz[k] ** 2) for k in range(len(fx))]
    nyquist = fx[-1]

    # 2) Encontrar frecuencia fundamental dominante f1 (>= 5 Hz)
    best_k = -1
    best_mag = 0.0
    for k in range(1, len(fx)):
        if fx[k] < 5.0:
            continue
        if mag_3d[k] > best_mag:
            best_mag = mag_3d[k]
            best_k = k

    if best_k <= 0 or best_mag < 0.02:
        return False, {"error": "No se detecto un pico fundamental claro en el espectro del motor."}

    # Interpolacion parabolica para f1 exacta
    df = fx[1] - fx[0] if len(fx) > 1 else 1.0
    f1 = fx[best_k]
    if 1 < best_k < len(fx) - 1:
        y0, y1, y2 = mag_3d[best_k - 1], mag_3d[best_k], mag_3d[best_k + 1]
        denom = y0 - 2.0 * y1 + y2
        if abs(denom) > 1e-9:
            delta = max(-0.5, min(0.5, 0.5 * (y0 - y2) / denom))
            f1 = (best_k + delta) * df

    # 3) Extraer amplitud de armonicos 1*f1, 2*f1, 3*f1, 4*f1, 5*f1 dentro de Nyquist
    harmonics: List[Dict[str, float]] = []
    harmonic_bins = set()
    for order in range(1, 6):
        target_f = order * f1
        if target_f >= nyquist * 0.99:
            break
        tol_hz = max(2.5, 0.045 * target_f)
        amp = 0.0
        peak_freq = target_f
        for k in range(1, len(fx)):
            if abs(fx[k] - target_f) <= tol_hz:
                harmonic_bins.add(k)
                if mag_3d[k] > amp:
                    amp = mag_3d[k]
                    peak_freq = fx[k]
        harmonics.append({
            "orden": order,
            "frecuencia_hz": round(peak_freq, 2),
            "amplitud_ms2": round(amp, 4),
        })

    a1 = harmonics[0]["amplitud_ms2"] if harmonics else best_mag
    higher_sq = sum(h["amplitud_ms2"] ** 2 for h in harmonics[1:])
    thd_pct = (math.sqrt(higher_sq) / max(a1, 1e-6)) * 100.0

    # 4) Piso de ruido espectral (bins fuera de las bandas armonicas) y verificacion SNR
    noise_bins = [
        mag_3d[k] for k in range(1, len(fx))
        if fx[k] >= 3.0 and k not in harmonic_bins
    ]
    noise_floor_spec = statistics.median(noise_bins) if noise_bins else 0.02
    if best_mag / max(noise_floor_spec, 1e-6) < 4.0:
        return False, {
            "error": (
                "No se detecto una señal periodica clara sobre el ruido de fondo (SNR bajo). "
                "Asegurate de que el motor este encendido y el sensor firme."
            )
        }
    noise_floor_time = noise_floor_spec * math.sqrt(max(1, len(fx) / 4.0))

    # 5) Envolvente de picos normales (percentil 95 en bloques de 50 ms)

    block_peaks: List[float] = []
    idx = 0
    while idx < n:
        t0 = ts[idx]
        end = idx + 1
        while end < n and (ts[end] - t0) < 0.05:
            end += 1
        bp = max(max(abs(xs[i]), abs(ys[i]), abs(zs[i])) for i in range(idx, end))
        block_peaks.append(bp)
        idx = end

    block_peaks.sort()
    p95_idx = min(len(block_peaks) - 1, int(0.95 * len(block_peaks)))
    a_base = block_peaks[p95_idx] if block_peaks else overall_peak
    crest_factor = a_base / max(rms_max_axis, 1e-6)

    # 6) Calculo automatico de umbrales adaptados a ESTE motor (criterio ISO relativo +6 dB / +10 dB):
    # - Reposo: entre piso de ruido y 18% de la amplitud normal del motor
    umbral_reposo = max(0.15, min(0.20 * a_base, max(0.18, 2.2 * noise_floor_time)))
    umbral_reposo = round(min(umbral_reposo, 0.35 * a_base), 2)
    if umbral_reposo < 0.10:
        umbral_reposo = 0.10

    # Si el motor ya tiene THD elevada (>45%), estrechamos ligeramente el margen de alerta
    thd_factor = 0.90 if thd_pct > 45.0 else (0.95 if thd_pct > 25.0 else 1.0)
    umbral_alerta = round(max(umbral_reposo + 0.5, a_base * 1.80 * thd_factor), 2)
    umbral_peligro = round(max(umbral_alerta + 1.0, a_base * 3.10 * thd_factor), 2)

    # Diagnostico cualitativo de salud armonica
    if thd_pct < 25.0 and crest_factor < 2.6:
        estado_armonico = "Balanceado (baja distorsion armonica)"
    elif thd_pct < 55.0:
        estado_armonico = "Armonicos moderados (posible ligera desalineacion o carga)"
    else:
        estado_armonico = "Armonicos altos (revisar alineacion, fijacion o rodamientos)"

    profile = {
        "timestamp": dt.datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        "samples_analyzed": n,
        "frecuencia_fundamental_hz": round(f1, 2),
        "rpm_2polos_est": round(f1 * 60.0, 0),
        "rpm_4polos_est": round(f1 * 30.0, 0),
        "armonicos": harmonics,
        "thd_pct": round(thd_pct, 2),
        "rms_3d_ms2": round(rms_3d, 3),
        "rms_max_eje_ms2": round(rms_max_axis, 3),
        "amplitud_base_p95_ms2": round(a_base, 3),
        "factor_cresta": round(crest_factor, 2),
        "piso_ruido_ms2": round(noise_floor_time, 3),
        "estado_armonico": estado_armonico,
        "umbrales": {
            "reposo": umbral_reposo,
            "alerta": umbral_alerta,
            "peligro": umbral_peligro,
        },
    }
    return True, profile


# ===================== CALCULO DE METRICAS CSV =====================
def compute_axis_metrics(
    axis_name: str,
    ts: Sequence[float],
    vals: Sequence[float],
    umbral_reposo: float,
) -> Dict[str, object]:
    """Calcula exactamente las 8 columnas solicitadas para un eje."""
    n = len(vals)
    if n == 0:
        return {
            "Eje": axis_name,
            "Tiempo_Reposo_s": 0.0,
            "Porcentaje_Reposo": 0.0,
            "Pico_Max": 0.0,
            "Pico_Min": 0.0,
            "Promedio_Picos": 0.0,
            "Mediana_Picos": 0.0,
            "Frecuencia_Dominante_Hz": 0.0,
        }

    total_time = 0.0
    rest_time = 0.0
    win_start = 0
    while win_start < n:
        t0 = ts[win_start]
        win_end = win_start + 1
        while win_end < n and (ts[win_end] - t0) < 0.10:
            win_end += 1
        win_dt = 0.0
        for i in range(win_start + 1, min(win_end + 1, n)):
            d = ts[i] - ts[i - 1]
            if 0.0 < d <= 0.25:
                win_dt += d
        win_peak = max(abs(vals[k]) for k in range(win_start, win_end))
        total_time += win_dt
        if win_peak <= umbral_reposo:
            rest_time += win_dt
        win_start = win_end

    pct_rest = (rest_time / total_time * 100.0) if total_time > 0.0 else (
        100.0 if max(abs(v) for v in vals) <= umbral_reposo else 0.0
    )

    pico_max = max(vals)
    pico_min = min(vals)

    peaks_mag: List[float] = []
    for i in range(1, n - 1):
        v = vals[i]
        if v > umbral_reposo and v > vals[i - 1] and v >= vals[i + 1]:
            peaks_mag.append(abs(v))
        elif v < -umbral_reposo and v < vals[i - 1] and v <= vals[i + 1]:
            peaks_mag.append(abs(v))

    if peaks_mag:
        prom_picos = sum(peaks_mag) / len(peaks_mag)
        med_picos = statistics.median(peaks_mag)
    else:
        prom_picos = 0.0
        med_picos = 0.0

    max_abs = max(abs(pico_max), abs(pico_min))
    if max_abs <= umbral_reposo or n < 32:
        dom_freq = 0.0
    else:
        n_fft = 1
        limit = min(n, 4096)
        while (n_fft << 1) <= limit:
            n_fft <<= 1
        if n > n_fft:
            best_start = n - n_fft
            best_energy = -1.0
            step = max(1, (n - n_fft) // 16)
            for start in range(0, n - n_fft + 1, step):
                energy = sum(vals[k] * vals[k] for k in range(start, start + n_fft, 4))
                if energy > best_energy:
                    best_energy = energy
                    best_start = start
            _, _, dom_freq = compute_fft_spectrum(
                ts[best_start:best_start + n_fft],
                vals[best_start:best_start + n_fft],
                max_n=n_fft,
            )
        else:
            _, _, dom_freq = compute_fft_spectrum(ts, vals, max_n=4096)

    return {
        "Eje": axis_name,
        "Tiempo_Reposo_s": round(rest_time, 3),
        "Porcentaje_Reposo": round(pct_rest, 2),
        "Pico_Max": round(pico_max, 4),
        "Pico_Min": round(pico_min, 4),
        "Promedio_Picos": round(prom_picos, 4),
        "Mediana_Picos": round(med_picos, 4),
        "Frecuencia_Dominante_Hz": round(dom_freq, 2),
    }


def sanitize_filename(name: str) -> str:
    cleaned = re.sub(r"[^a-zA-Z0-9_\-]", "_", name.strip())
    cleaned = re.sub(r"_+", "_", cleaned).strip("_")
    return cleaned or "sesion_motor"


def build_unique_csv_path(session_name: str, range_tag: str = "", suffix: str = "") -> Path:
    base = sanitize_filename(session_name)
    stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    tag_part = f"_{range_tag}" if range_tag else ""
    candidate = SESSIONS_DIR / f"{base}{tag_part}_{stamp}{suffix}.csv"
    idx = 1
    while candidate.exists():
        candidate = SESSIONS_DIR / f"{base}{tag_part}_{stamp}_{idx:02d}{suffix}.csv"
        idx += 1
    return candidate


def parse_hms_to_epoch(hms: str, anchor_epoch: float) -> Optional[float]:
    hms = hms.strip()
    if not hms:
        return None
    parts = hms.split(":")
    if len(parts) not in (2, 3):
        return None
    try:
        hh = int(parts[0])
        mm = int(parts[1])
        ss = int(parts[2]) if len(parts) == 3 else 0
    except ValueError:
        return None
    if not (0 <= hh <= 23 and 0 <= mm <= 59 and 0 <= ss <= 59):
        return None
    anchor_dt = dt.datetime.fromtimestamp(anchor_epoch)
    target_dt = anchor_dt.replace(hour=hh, minute=mm, second=ss, microsecond=0)
    return target_dt.timestamp()


def format_epoch_hms(epoch: float, with_ms: bool = False) -> str:
    d = dt.datetime.fromtimestamp(epoch)
    if with_ms:
        return d.strftime("%H:%M:%S.") + f"{d.microsecond // 1000:03d}"
    return d.strftime("%H:%M:%S")


# ===================== GESTOR DE ADQUISICION Y ESTADO =====================
class VibrationMonitor:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.ser: Optional[serial.Serial] = None
        self.tcp_sock: Optional[socket.socket] = None
        self.worker_thread: Optional[threading.Thread] = None
        self.stop_event = threading.Event()

        # Estado de conexion y hardware
        self.mode: str = "disconnected"  # "disconnected" | "real" | "wifi" | "sim"
        self.port: str = ""              # COMx o IP:3333
        self.baudrate: int = 460800
        self.mpu_ok: bool = False
        self.capturing: bool = False
        self.last_data_wall_time: float = 0.0
        self.sim_scenario: str = "normal"

        # Auto-perfilado armonico del motor
        self.profiling: bool = False
        self.profiling_progress: int = 0
        self.motor_profile: Optional[Dict[str, object]] = None

        # Umbrales configurables (en m/s^2)
        self.umbral_reposo: float = 0.35
        self.umbral_alerta: float = 5.0
        self.umbral_peligro: float = 12.0

        # Buffers compactos en memoria para sesiones largas
        self.session_wall = array.array("d")
        self.session_t = array.array("f")
        self.session_x = array.array("f")
        self.session_y = array.array("f")
        self.session_z = array.array("f")

        # Buffers rapidos para graficas en vivo
        self.live_t: deque = deque(maxlen=600)
        self.live_x: deque = deque(maxlen=600)
        self.live_y: deque = deque(maxlen=600)
        self.live_z: deque = deque(maxlen=600)

        self.events: deque = deque(maxlen=40)
        self.last_saved_files: List[str] = []
        self._last_diag_line: str = ""

        self._last_fft_compute: float = 0.0
        self._cached_fft: Dict[str, object] = {
            "freqs": [], "mag_x": [], "mag_y": [], "mag_z": [],
            "dom_x": 0.0, "dom_y": 0.0, "dom_z": 0.0,
        }
        self._log("Sistema listo (Wi-Fi, USB y auto-perfilado armonico activos).", "info")

    def _log(self, msg: str, level: str = "info") -> None:
        ts = dt.datetime.now().strftime("%H:%M:%S")
        self.events.append({"time": ts, "level": level, "msg": msg})

    def list_ports(self) -> List[Dict[str, str]]:
        return [
            {"device": p.device, "description": p.description or p.device}
            for p in serial.tools.list_ports.comports()
        ]

    def discover_wifi_devices(self, timeout_s: float = 2.5) -> List[Dict[str, object]]:
        """Escucha beacons UDP (puerto 4210) enviados por ESP32 en la red local."""
        found: Dict[str, Dict[str, object]] = {}
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind(("", UDP_BEACON_PORT))
            sock.settimeout(0.25)
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline:
                try:
                    data, addr = sock.recvfrom(256)
                except socket.timeout:
                    continue
                text = data.decode("ascii", errors="ignore").strip()
                # Formato: MOTOR_ESP32,<IP>,<PUERTO>,<MPU_OK>
                if text.startswith("MOTOR_ESP32,"):
                    parts = text.split(",")
                    ip = parts[1] if len(parts) >= 2 and parts[1] != "0.0.0.0" else addr[0]
                    port = int(parts[2]) if len(parts) >= 3 and parts[2].isdigit() else DEFAULT_WIFI_PORT
                    mpu_ok = (parts[3] == "1") if len(parts) >= 4 else True
                    found[ip] = {"ip": ip, "port": port, "mpu_ok": mpu_ok}
        except OSError:
            pass
        finally:
            sock.close()
        return list(found.values())

    def connect_serial(self, port: str, baudrate: int = 460800) -> Tuple[bool, str]:
        self.disconnect()
        try:
            ser = serial.Serial(port=port, baudrate=baudrate, timeout=0.1)
            time.sleep(0.3)
            ser.reset_input_buffer()
        except Exception as exc:
            with self.lock:
                self._log(f"Error al abrir {port}: {exc}", "error")
            return False, f"No se pudo abrir el puerto {port}: {exc}"

        with self.lock:
            self.ser = ser
            self.port = port
            self.baudrate = baudrate
            self.mode = "real"
            self.mpu_ok = True
            self.capturing = False
            self._last_diag_line = ""
            self.stop_event.clear()
            self._log(f"Conectado a ESP32 por USB en {port} ({baudrate} baudios).", "ok")

        self.worker_thread = threading.Thread(target=self._serial_loop, daemon=True)
        self.worker_thread.start()

        self._send_cmd("LEDTEST")
        self._send_cmd("PING")
        self._sync_thresholds_to_esp()
        return True, f"Conectado por USB en {port}"

    def connect_wifi(self, host: str, port: int = DEFAULT_WIFI_PORT) -> Tuple[bool, str]:
        self.disconnect()
        host = host.strip()
        if not host:
            return False, "Ingresa la direccion IP del ESP32 (ej. 192.168.1.45 o 192.168.4.1)."

        try:
            sock = socket.create_connection((host, port), timeout=4.0)
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.settimeout(0.25)
        except Exception as exc:
            with self.lock:
                self._log(f"No se pudo conectar por Wi-Fi a {host}:{port}: {exc}", "error")
            return False, f"No se pudo conectar por Wi-Fi a {host}:{port}: {exc}"

        with self.lock:
            self.tcp_sock = sock
            self.port = f"{host}:{port}"
            self.mode = "wifi"
            self.mpu_ok = True
            self.capturing = False
            self._last_diag_line = ""
            self.stop_event.clear()
            self._log(f"Conectado a ESP32 por Wi-Fi en {host}:{port}.", "ok")

        self.worker_thread = threading.Thread(target=self._wifi_loop, daemon=True)
        self.worker_thread.start()

        self._send_cmd("LEDTEST")
        self._send_cmd("PING")
        self._sync_thresholds_to_esp()
        return True, f"Conectado por Wi-Fi en {host}:{port}"

    def start_simulation(self) -> Tuple[bool, str]:
        self.disconnect()
        with self.lock:
            self.mode = "sim"
            self.port = "SIMULADOR"
            self.mpu_ok = True
            self.capturing = False
            self.sim_scenario = "normal"
            self.stop_event.clear()
            self._log("Modo Simulacion activado (motor AC virtual 60 Hz).", "ok")

        self.worker_thread = threading.Thread(target=self._sim_loop, daemon=True)
        self.worker_thread.start()
        return True, "Modo Simulacion activado"

    def disconnect(self) -> None:
        self.stop_event.set()
        with self.lock:
            ser = self.ser
            sock = self.tcp_sock
            self.ser = None
            self.tcp_sock = None
            was_connected = self.mode != "disconnected"
        if ser is not None:
            try:
                ser.write(b"STOP\n")
                ser.close()
            except Exception:
                pass
        if sock is not None:
            try:
                sock.sendall(b"STOP\n")
                sock.close()
            except Exception:
                pass
        if self.worker_thread is not None and self.worker_thread.is_alive():
            self.worker_thread.join(timeout=1.2)
        with self.lock:
            self.mode = "disconnected"
            self.port = ""
            self.capturing = False
            self.profiling = False
            self.profiling_progress = 0
            self.mpu_ok = False
            if was_connected:
                self._log("Desconectado.", "info")

    def _send_cmd(self, cmd: str) -> bool:
        with self.lock:
            ser = self.ser
            sock = self.tcp_sock
            mode = self.mode
        payload = f"{cmd}\n".encode("ascii")
        if mode == "real" and ser is not None:
            try:
                ser.write(payload)
                return True
            except Exception as exc:
                with self.lock:
                    self._log(f"Error USB enviando '{cmd}': {exc}", "error")
                return False
        if mode == "wifi" and sock is not None:
            try:
                sock.sendall(payload)
                return True
            except Exception as exc:
                with self.lock:
                    self._log(f"Error Wi-Fi enviando '{cmd}': {exc}", "error")
                return False
        return False

    def _sync_thresholds_to_esp(self) -> None:
        with self.lock:
            cmd = f"TH,{self.umbral_alerta:.2f},{self.umbral_peligro:.2f},{self.umbral_reposo:.2f}"
        self._send_cmd(cmd)

    def _reset_session_buffers_locked(self) -> None:
        self.session_wall = array.array("d")
        self.session_t = array.array("f")
        self.session_x = array.array("f")
        self.session_y = array.array("f")
        self.session_z = array.array("f")
        self.live_t.clear()
        self.live_x.clear()
        self.live_y.clear()
        self.live_z.clear()

    def start_capture(self) -> Tuple[bool, str]:
        with self.lock:
            if self.mode == "disconnected":
                return False, "Primero conecta el ESP32 (por Wi-Fi o USB) o activa el Modo Simulacion."
            self._reset_session_buffers_locked()
            self.last_data_wall_time = time.monotonic()
            self.capturing = True
            mode = self.mode
            self._log("Captura iniciada (gravedad compensada automaticamente).", "ok")

        if mode in ("real", "wifi"):
            self._sync_thresholds_to_esp()
            self._send_cmd("START")
        return True, "Captura iniciada"

    def stop_capture(self) -> Tuple[bool, str]:
        with self.lock:
            mode = self.mode
            self.capturing = False
            n = len(self.session_t)
            self._log(f"Captura detenida ({n} muestras registradas).", "info")
        if mode in ("real", "wifi"):
            self._send_cmd("STOP")
        return True, "Captura detenida"

    def clear_session(self) -> Tuple[bool, str]:
        with self.lock:
            self._reset_session_buffers_locked()
            self._cached_fft = {
                "freqs": [], "mag_x": [], "mag_y": [], "mag_z": [],
                "dom_x": 0.0, "dom_y": 0.0, "dom_z": 0.0,
            }
            self._log("Buffer de sesion limpiado.", "info")
        return True, "Datos limpiados"

    def trigger_led_test(self) -> Tuple[bool, str]:
        with self.lock:
            mode = self.mode
        if mode == "disconnected":
            return False, "Conecta el ESP32 primero."
        if mode == "sim":
            with self.lock:
                self._log("Prueba LED RGB (simulador): Rojo -> Verde -> Azul.", "info")
            return True, "Prueba LED simulada"
        ok = self._send_cmd("LEDTEST")
        if ok:
            with self.lock:
                self._log("Enviada prueba visual LED RGB (Rojo -> Verde -> Azul).", "info")
            return True, "Prueba LED enviada al ESP32"
        return False, "No se pudo enviar la prueba al ESP32."

    def update_thresholds(self, reposo: float, alerta: float, peligro: float) -> Tuple[bool, str]:
        if reposo < 0 or alerta <= reposo or peligro <= alerta:
            return False, "Los umbrales deben cumplir: 0 <= Reposo < Alerta < Peligro."
        with self.lock:
            self.umbral_reposo = reposo
            self.umbral_alerta = alerta
            self.umbral_peligro = peligro
            self._log(
                f"Umbrales actualizados: Reposo={reposo}, Alerta={alerta}, Peligro={peligro} m/s².",
                "info",
            )
        self._sync_thresholds_to_esp()
        return True, "Umbrales actualizados"

    def run_auto_profile(self, duration_s: float = 5.0, from_current: bool = False) -> Tuple[bool, Dict[str, object]]:
        """
        Perfilado armonico automatico del motor conectado.
        - Si from_current=True: analiza los datos ya capturados en la sesion actual.
        - Si from_current=False: captura durante `duration_s` segundos en segundo plano
          y luego aplica automaticamente los umbrales calculados por armonicos.
        """
        with self.lock:
            if self.profiling:
                return False, {"error": "Ya hay un perfilado armonico en curso."}
            mode = self.mode
            if from_current:
                n = len(self.session_t)
                if n < 128:
                    return False, {"error": "No hay suficientes muestras en la sesion actual (captura al menos 1 s)."}
                # Usar hasta las ultimas 4096 muestras activas
                start_i = max(0, n - 4096)
                ts = list(self.session_t[start_i:])
                xs = list(self.session_x[start_i:])
                ys = list(self.session_y[start_i:])
                zs = list(self.session_z[start_i:])

        if from_current:
            ok, result = profile_motor_harmonics(ts, xs, ys, zs)
            if not ok:
                return False, result
            th = result["umbrales"]
            with self.lock:
                self.motor_profile = result
                self.umbral_reposo = float(th["reposo"])
                self.umbral_alerta = float(th["alerta"])
                self.umbral_peligro = float(th["peligro"])
                self._log(
                    f"Motor caracterizado (f1={result['frecuencia_fundamental_hz']} Hz, THD={result['thd_pct']}%). "
                    f"Umbrales auto-ajustados: Reposo={th['reposo']}, Alerta={th['alerta']}, Peligro={th['peligro']} m/s².",
                    "ok",
                )
            self._sync_thresholds_to_esp()
            return True, {"profile": result, "message": "Motor caracterizado y umbrales actualizados."}

        if mode == "disconnected":
            return False, {"error": "Primero conecta el ESP32 (Wi-Fi o USB) o activa el Modo Simulacion."}

        duration_s = max(2.0, min(15.0, duration_s))

        def _worker() -> None:
            with self.lock:
                was_capturing = self.capturing
                self.profiling = True
                self.profiling_progress = 0
                start_offset = len(self.session_t)
                self._log(f"Auto-perfilando motor por armonicos ({duration_s:.0f} s)... Mantenlo encendido normal.", "info")

            if not was_capturing:
                ok_start, _ = self.start_capture()
                if not ok_start:
                    with self.lock:
                        self.profiling = False
                    return
                start_offset = 0

            t0 = time.monotonic()
            while time.monotonic() - t0 < duration_s:
                if self.stop_event.is_set():
                    with self.lock:
                        self.profiling = False
                        self.profiling_progress = 0
                    return
                pct = int(min(99, ((time.monotonic() - t0) / duration_s) * 100))
                with self.lock:
                    self.profiling_progress = pct
                time.sleep(0.1)

            with self.lock:
                ts = list(self.session_t[start_offset:])
                xs = list(self.session_x[start_offset:])
                ys = list(self.session_y[start_offset:])
                zs = list(self.session_z[start_offset:])

            if not was_capturing:
                self.stop_capture()

            ok, result = profile_motor_harmonics(ts, xs, ys, zs)
            with self.lock:
                self.profiling = False
                self.profiling_progress = 100 if ok else 0
                if ok:
                    th = result["umbrales"]
                    self.motor_profile = result
                    self.umbral_reposo = float(th["reposo"])
                    self.umbral_alerta = float(th["alerta"])
                    self.umbral_peligro = float(th["peligro"])
                    self._log(
                        f"Perfilado completado: f1={result['frecuencia_fundamental_hz']} Hz, "
                        f"THD={result['thd_pct']}%, CF={result['factor_cresta']}. "
                        f"Umbrales nuevos -> Reposo:{th['reposo']} | Alerta:{th['alerta']} | Peligro:{th['peligro']} m/s².",
                        "ok",
                    )
                else:
                    self._log(f"Error en perfilado armonico: {result.get('error', 'sin datos')}", "error")

            if ok:
                self._sync_thresholds_to_esp()

        threading.Thread(target=_worker, daemon=True).start()
        return True, {"message": f"Perfilado armonico iniciado ({duration_s:.0f} s)..."}

    def set_sim_scenario(self, scenario: str) -> Tuple[bool, str]:
        valid = {"normal", "motor_grande", "alerta", "peligro", "apagado", "mpu_error"}
        if scenario not in valid:
            return False, "Escenario invalido."
        with self.lock:
            self.sim_scenario = scenario
            if scenario == "mpu_error":
                self.mpu_ok = False
                self._log("Simulacion: MPU desconectado (fallo I2C).", "error")
            else:
                self.mpu_ok = True
                self._log(f"Simulacion cambiada a escenario: {scenario.upper()}.", "info")
        return True, f"Escenario {scenario}"

    # ===================== HILOS DE LECTURA =====================
    def _append_sample(
        self,
        t_s: float,
        ax: float,
        ay: float,
        az: float,
        wall_ts: Optional[float] = None,
    ) -> None:
        now_wall = time.time() if wall_ts is None else wall_ts
        with self.lock:
            self.last_data_wall_time = time.monotonic()
            self.mpu_ok = True
            if self.capturing:
                self.session_wall.append(now_wall)
                self.session_t.append(t_s)
                self.session_x.append(ax)
                self.session_y.append(ay)
                self.session_z.append(az)
            self.live_t.append(t_s)
            self.live_x.append(ax)
            self.live_y.append(ay)
            self.live_z.append(az)

    def _serial_loop(self) -> None:
        last_ping = time.monotonic()
        while not self.stop_event.is_set():
            with self.lock:
                ser = self.ser
                capturing = self.capturing
            if ser is None:
                break

            try:
                raw_line = ser.readline()
            except Exception as exc:
                with self.lock:
                    self._log(f"Se perdio la conexion USB con el ESP32: {exc}", "error")
                    self.mode = "disconnected"
                    self.capturing = False
                    self.mpu_ok = False
                break

            if raw_line:
                line = raw_line.decode("ascii", errors="ignore").strip()
                if line:
                    self._process_device_line(line)

            now = time.monotonic()
            if not capturing and (now - last_ping) >= 2.0:
                last_ping = now
                self._send_cmd("PING")

    def _wifi_loop(self) -> None:
        last_ping = time.monotonic()
        recv_buf = ""
        while not self.stop_event.is_set():
            with self.lock:
                sock = self.tcp_sock
                capturing = self.capturing
            if sock is None:
                break

            try:
                chunk = sock.recv(4096)
                if not chunk:
                    with self.lock:
                        self._log("El ESP32 cerro la conexion Wi-Fi.", "error")
                        self.mode = "disconnected"
                        self.capturing = False
                        self.mpu_ok = False
                    break
                recv_buf += chunk.decode("ascii", errors="ignore")
                while "\n" in recv_buf:
                    line, recv_buf = recv_buf.split("\n", 1)
                    line = line.strip()
                    if line:
                        self._process_device_line(line)
            except socket.timeout:
                pass
            except Exception as exc:
                if not self.stop_event.is_set():
                    with self.lock:
                        self._log(f"Se perdio la conexion Wi-Fi con el ESP32: {exc}", "error")
                        self.mode = "disconnected"
                        self.capturing = False
                        self.mpu_ok = False
                break

            now = time.monotonic()
            if not capturing and (now - last_ping) >= 2.0:
                last_ping = now
                self._send_cmd("PING")

    def _process_device_line(self, line: str) -> None:
        if line.startswith("D,"):
            parts = line.split(",")
            if len(parts) == 5:
                try:
                    t_s = float(parts[1]) / 1000.0
                    ax = float(parts[2])
                    ay = float(parts[3])
                    az = float(parts[4])
                    self._append_sample(t_s, ax, ay, az)
                except ValueError:
                    pass
            return

        with self.lock:
            if line.startswith("ERR,MPU_DESCONECTADO"):
                if self.mpu_ok:
                    self._log("ERROR CRITICO: MPU desconectado (fallo de comunicacion I2C).", "error")
                self.mpu_ok = False
                self.capturing = False
            elif line.startswith("OK,MPU_CONECTADO"):
                if not self.mpu_ok:
                    self._log("MPU6050 conectado correctamente.", "ok")
                self.mpu_ok = True
            elif line.startswith("INFO,LEDTEST_OK"):
                self._log("Prueba visual de LED RGB completada (Rojo -> Verde -> Azul).", "ok")
            elif line.startswith("INFO,WIFI_IP,"):
                self._log(f"ESP32 conectado a Wi-Fi con IP: {line.split(',', 2)[2]}", "ok")
            elif line.startswith("INFO,WIFI_AP,"):
                self._log(f"ESP32 en modo Punto de Acceso: {line}", "info")
            elif line.startswith("DIAG,"):
                if line != self._last_diag_line:
                    self._last_diag_line = line
                    lvl = "ok" if "MPU_OK" in line else "error"
                    self._log(f"Diagnostico I2C: {line}", lvl)
            elif line.startswith("PONG,"):
                parts = line.split(",")
                if len(parts) >= 3:
                    self.mpu_ok = (parts[1] == "1")
                    if not self.mpu_ok:
                        self._log("ESP32 reporta: MPU desconectado.", "error")

    def _sim_loop(self) -> None:
        fs = 250.0
        dt_step = 1.0 / fs
        t_sim = 0.0
        next_tick = time.monotonic()

        while not self.stop_event.is_set():
            with self.lock:
                capturing = self.capturing
                scenario = self.sim_scenario

            if capturing and scenario != "mpu_error":
                if scenario == "apagado":
                    ax = random.gauss(0.0, 0.04)
                    ay = random.gauss(0.0, 0.04)
                    az = random.gauss(0.0, 0.04)
                elif scenario == "normal":
                    ax = (2.4 * math.sin(2 * math.pi * 60.0 * t_sim)
                          + 0.55 * math.sin(2 * math.pi * 120.0 * t_sim)
                          + random.gauss(0.0, 0.14))
                    ay = (1.8 * math.sin(2 * math.pi * 60.0 * t_sim + 0.7)
                          + 0.4 * math.sin(2 * math.pi * 120.0 * t_sim)
                          + random.gauss(0.0, 0.14))
                    az = (1.2 * math.sin(2 * math.pi * 120.0 * t_sim + 0.3)
                          + 0.3 * math.sin(2 * math.pi * 60.0 * t_sim)
                          + random.gauss(0.0, 0.12))
                elif scenario == "motor_grande":
                    # Motor industrial diferente (50 Hz fundamental + armonicos 100/150 Hz mas fuertes)
                    ax = (7.2 * math.sin(2 * math.pi * 50.0 * t_sim)
                          + 1.9 * math.sin(2 * math.pi * 100.0 * t_sim)
                          + 0.8 * math.sin(2 * math.pi * 150.0 * t_sim)
                          + random.gauss(0.0, 0.25))
                    ay = (5.6 * math.sin(2 * math.pi * 50.0 * t_sim + 0.6)
                          + 1.4 * math.sin(2 * math.pi * 100.0 * t_sim)
                          + random.gauss(0.0, 0.22))
                    az = (4.0 * math.sin(2 * math.pi * 100.0 * t_sim)
                          + random.gauss(0.0, 0.20))
                elif scenario == "alerta":
                    ax = (6.8 * math.sin(2 * math.pi * 60.0 * t_sim)
                          + 2.1 * math.sin(2 * math.pi * 120.0 * t_sim)
                          + random.gauss(0.0, 0.35))
                    ay = (5.4 * math.sin(2 * math.pi * 60.0 * t_sim + 1.1)
                          + 1.5 * math.sin(2 * math.pi * 180.0 * t_sim)
                          + random.gauss(0.0, 0.3))
                    az = (3.8 * math.sin(2 * math.pi * 120.0 * t_sim)
                          + random.gauss(0.0, 0.25))
                else:  # peligro
                    ax = (14.5 * math.sin(2 * math.pi * 60.0 * t_sim)
                          + 5.2 * math.sin(2 * math.pi * 120.0 * t_sim)
                          + 3.0 * math.sin(2 * math.pi * 180.0 * t_sim)
                          + random.gauss(0.0, 0.8))
                    ay = (11.2 * math.sin(2 * math.pi * 120.0 * t_sim + 0.4)
                          + 4.1 * math.sin(2 * math.pi * 60.0 * t_sim)
                          + random.gauss(0.0, 0.7))
                    az = (9.5 * math.sin(2 * math.pi * 180.0 * t_sim)
                          + random.gauss(0.0, 0.6))

                self._append_sample(t_sim, round(ax, 3), round(ay, 3), round(az, 3))
                t_sim += dt_step
            elif not capturing:
                t_sim = 0.0

            next_tick += dt_step
            sleep_time = next_tick - time.monotonic()
            if sleep_time > 0:
                time.sleep(sleep_time)
            else:
                next_tick = time.monotonic()

    # ===================== EXPORTACION CSV CON RANGO HORARIO =====================
    def save_session_csv(
        self,
        session_name: str,
        export_mode: str = "resumen",
        use_time_range: bool = False,
        start_time: str = "",
        end_time: str = "",
    ) -> Tuple[bool, Dict[str, object]]:
        if export_mode not in ("resumen", "completo", "ambos"):
            return False, {"error": "Modo de exportacion invalido (usa resumen, completo o ambos)."}

        with self.lock:
            n_total = len(self.session_wall)
            if n_total < 5:
                return False, {"error": "No hay suficientes datos capturados para guardar un CSV."}

            first_wall = self.session_wall[0]
            last_wall = self.session_wall[-1]

            if use_time_range:
                t_start = parse_hms_to_epoch(start_time, first_wall)
                t_end = parse_hms_to_epoch(end_time, first_wall)
                if t_start is None or t_end is None:
                    return False, {"error": "Formato de hora invalido. Usa HH:MM:SS (ej. 15:30:00)."}
                if t_end < t_start:
                    t_end += 86400.0
                t_end_inclusive = t_end + 0.999

                idx_start = bisect.bisect_left(self.session_wall, t_start)
                idx_end = bisect.bisect_right(self.session_wall, t_end_inclusive)

                if idx_end - idx_start < 5:
                    avail = f"{format_epoch_hms(first_wall)} a {format_epoch_hms(last_wall)}"
                    return False, {
                        "error": (
                            f"No hay suficientes muestras en el rango {start_time} - {end_time}. "
                            f"Rango disponible en esta sesion: {avail}."
                        )
                    }

                range_tag = f"{start_time.replace(':', '')}-{end_time.replace(':', '')}"
            else:
                idx_start = 0
                idx_end = n_total
                range_tag = ""

            wall_slice = self.session_wall[idx_start:idx_end]
            t_slice = self.session_t[idx_start:idx_end]
            x_slice = self.session_x[idx_start:idx_end]
            y_slice = self.session_y[idx_start:idx_end]
            z_slice = self.session_z[idx_start:idx_end]
            umbral_reposo = self.umbral_reposo

        saved_files: List[Dict[str, str]] = []
        rows: List[Dict[str, object]] = []

        if export_mode in ("resumen", "ambos"):
            rows = [
                compute_axis_metrics("X", t_slice, x_slice, umbral_reposo),
                compute_axis_metrics("Y", t_slice, y_slice, umbral_reposo),
                compute_axis_metrics("Z", t_slice, z_slice, umbral_reposo),
            ]
            summary_path = build_unique_csv_path(session_name, range_tag=range_tag, suffix="_resumen")
            with summary_path.open("w", newline="", encoding="utf-8") as f:
                writer = csv.DictWriter(f, fieldnames=CSV_HEADERS)
                writer.writeheader()
                writer.writerows(rows)
            saved_files.append({
                "kind": "resumen",
                "filename": summary_path.name,
                "path": str(summary_path),
            })

        if export_mode in ("completo", "ambos"):
            full_path = build_unique_csv_path(session_name, range_tag=range_tag, suffix="_completo")
            t0_rel = t_slice[0]
            with full_path.open("w", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                w.writerow(["Hora", "Tiempo_s", "Accel_X_ms2", "Accel_Y_ms2", "Accel_Z_ms2"])
                for i in range(len(t_slice)):
                    w.writerow([
                        format_epoch_hms(wall_slice[i], with_ms=True),
                        f"{t_slice[i] - t0_rel:.4f}",
                        f"{x_slice[i]:.4f}",
                        f"{y_slice[i]:.4f}",
                        f"{z_slice[i]:.4f}",
                    ])
            saved_files.append({
                "kind": "completo",
                "filename": full_path.name,
                "path": str(full_path),
            })

        names = [item["filename"] for item in saved_files]
        with self.lock:
            self.last_saved_files = names
            self._log(f"CSV guardado ({export_mode}): {', '.join(names)}", "ok")

        return True, {
            "files": saved_files,
            "filename": names[0],
            "samples": len(t_slice),
            "range_start": format_epoch_hms(wall_slice[0]),
            "range_end": format_epoch_hms(wall_slice[-1]),
            "rows": rows,
        }

    def list_saved_sessions(self) -> List[Dict[str, object]]:
        files = sorted(SESSIONS_DIR.glob("*.csv"), key=lambda p: p.stat().st_mtime, reverse=True)
        out = []
        for f in files[:60]:
            st = f.stat()
            out.append({
                "filename": f.name,
                "size_kb": round(st.st_size / 1024.0, 2),
                "modified": dt.datetime.fromtimestamp(st.st_mtime).strftime("%Y-%m-%d %H:%M:%S"),
            })
        return out

    # ===================== SNAPSHOT EN VIVO PARA DASHBOARD =====================
    def get_state_snapshot(self) -> Dict[str, object]:
        now = time.monotonic()
        with self.lock:
            mode = self.mode
            port = self.port
            mpu_ok = self.mpu_ok
            capturing = self.capturing
            profiling = self.profiling
            profiling_progress = self.profiling_progress
            motor_profile = self.motor_profile
            last_data_wall = self.last_data_wall_time
            umbral_reposo = self.umbral_reposo
            umbral_alerta = self.umbral_alerta
            umbral_peligro = self.umbral_peligro
            sim_scenario = self.sim_scenario

            lt = list(self.live_t)
            lx = list(self.live_x)
            ly = list(self.live_y)
            lz = list(self.live_z)

            n_sess = len(self.session_t)
            preview_limit = 15000
            start_idx = max(0, n_sess - preview_limit)
            pt = self.session_t[start_idx:]
            px = self.session_x[start_idx:]
            py = self.session_y[start_idx:]
            pz = self.session_z[start_idx:]

            sess_start_str = format_epoch_hms(self.session_wall[0]) if n_sess > 0 else ""
            sess_end_str = format_epoch_hms(self.session_wall[-1]) if n_sess > 0 else ""
            session_duration = round(self.session_t[-1] - self.session_t[0], 2) if n_sess >= 2 else 0.0

            events = list(self.events)[-15:]
            last_saved = list(self.last_saved_files)

        data_timeout = False
        if capturing and mode != "disconnected":
            if (now - last_data_wall) > 1.8:
                data_timeout = True
                mpu_ok = False

        fs_hz = 0.0
        if len(lt) >= 20:
            span = lt[-1] - lt[0]
            if span > 0.01:
                fs_hz = round((len(lt) - 1) / span, 1)

        recent_peak_x = 0.0
        recent_peak_y = 0.0
        recent_peak_z = 0.0
        recent_n = 0
        if lt:
            t_cutoff = lt[-1] - 0.8
            for i in range(len(lt) - 1, -1, -1):
                if lt[i] < t_cutoff:
                    break
                recent_n += 1
                ax_abs = abs(lx[i])
                ay_abs = abs(ly[i])
                az_abs = abs(lz[i])
                if ax_abs > recent_peak_x:
                    recent_peak_x = ax_abs
                if ay_abs > recent_peak_y:
                    recent_peak_y = ay_abs
                if az_abs > recent_peak_z:
                    recent_peak_z = az_abs
        recent_max = max(recent_peak_x, recent_peak_y, recent_peak_z)

        alerts: List[Dict[str, str]] = []
        if mode == "disconnected":
            motor_status = "DESCONECTADO"
            peak_status = "SIN_DATOS"
        elif not mpu_ok or data_timeout:
            motor_status = "ERROR_MPU"
            peak_status = "ERROR"
            alerts.append({
                "level": "danger",
                "title": "ERROR CRITICO: MPU desconectado o sin respuesta",
                "detail": "Verifica el cable blindado (VCC, GND, SDA, SCL) y que el MPU6050 este correctamente conectado.",
            })
        elif not capturing:
            motor_status = "ESPERA"
            peak_status = "ESPERA"
        else:
            if recent_n >= 40 and recent_max <= umbral_reposo:
                motor_status = "APAGADO"
                peak_status = "REPOSO"
                if session_duration >= 1.2:
                    alerts.append({
                        "level": "warning",
                        "title": "AVISO: El motor parece apagado o no se detectan vibraciones",
                        "detail": f"La aceleracion maxima reciente ({recent_max:.2f} m/s²) esta por debajo del umbral de reposo ({umbral_reposo:.2f} m/s²).",
                    })
            else:
                motor_status = "ENCENDIDO"
                if recent_max >= umbral_peligro:
                    peak_status = "PELIGRO"
                    alerts.append({
                        "level": "danger",
                        "title": "PELIGRO: Picos de vibracion muy elevados",
                        "detail": f"Se detectaron picos de {recent_max:.2f} m/s² (limite peligro: {umbral_peligro:.2f} m/s²). Revisa desbalanceo o fijacion del motor.",
                    })
                elif recent_max >= umbral_alerta:
                    peak_status = "PRECAUCION"
                    alerts.append({
                        "level": "warning",
                        "title": "PRECAUCION: Picos de vibracion elevados",
                        "detail": f"Pico reciente de {recent_max:.2f} m/s² (umbral alerta: {umbral_alerta:.2f} m/s²).",
                    })
                else:
                    peak_status = "SEGURO"

        if len(lt) >= 64 and (now - self._last_fft_compute) >= 0.25:
            self._last_fft_compute = now
            fx, mx, dx = compute_fft_spectrum(lt, lx, max_n=512)
            _, my, dy = compute_fft_spectrum(lt, ly, max_n=512)
            _, mz, dz = compute_fft_spectrum(lt, lz, max_n=512)
            step = max(1, len(fx) // 128)
            self._cached_fft = {
                "freqs": [round(fx[i], 1) for i in range(0, len(fx), step)],
                "mag_x": [round(mx[i], 3) for i in range(0, len(mx), step)],
                "mag_y": [round(my[i], 3) for i in range(0, len(my), step)],
                "mag_z": [round(mz[i], 3) for i in range(0, len(mz), step)],
                "dom_x": dx if recent_peak_x > umbral_reposo else 0.0,
                "dom_y": dy if recent_peak_y > umbral_reposo else 0.0,
                "dom_z": dz if recent_peak_z > umbral_reposo else 0.0,
            }

        live_table = [
            compute_axis_metrics("X", pt, px, umbral_reposo),
            compute_axis_metrics("Y", pt, py, umbral_reposo),
            compute_axis_metrics("Z", pt, pz, umbral_reposo),
        ]

        plot_n = 300
        return {
            "mode": mode,
            "port": port,
            "mpu_ok": mpu_ok,
            "capturing": capturing,
            "profiling": profiling,
            "profiling_progress": profiling_progress,
            "motor_profile": motor_profile,
            "motor_status": motor_status,
            "peak_status": peak_status,
            "sim_scenario": sim_scenario,
            "alerts": alerts,
            "fs_hz": fs_hz,
            "session_duration_s": session_duration,
            "session_samples": n_sess,
            "session_start_time": sess_start_str,
            "session_end_time": sess_end_str,
            "recent_peaks": {
                "x": round(recent_peak_x, 3),
                "y": round(recent_peak_y, 3),
                "z": round(recent_peak_z, 3),
                "max": round(recent_max, 3),
            },
            "thresholds": {
                "reposo": umbral_reposo,
                "alerta": umbral_alerta,
                "peligro": umbral_peligro,
            },
            "wave": {
                "t": lt[-plot_n:],
                "x": lx[-plot_n:],
                "y": ly[-plot_n:],
                "z": lz[-plot_n:],
            },
            "fft": self._cached_fft,
            "metrics": live_table,
            "events": events,
            "last_saved_files": last_saved,
        }


MONITOR = VibrationMonitor()


# ===================== SERVIDOR HTTP =====================
class DashboardHandler(BaseHTTPRequestHandler):
    def log_message(self, format: str, *args: object) -> None:
        return

    def _send_json(self, data: object, status: int = 200) -> None:
        payload = json.dumps(data, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(payload)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(payload)

    def _read_json_body(self) -> Dict[str, object]:
        length = int(self.headers.get("Content-Length", "0") or 0)
        if length <= 0:
            return {}
        raw = self.rfile.read(length)
        try:
            return json.loads(raw.decode("utf-8"))
        except json.JSONDecodeError:
            return {}

    def do_GET(self) -> None:
        parsed = urllib.parse.urlparse(self.path)
        path = parsed.path

        if path in ("/favicon.svg", "/favicon.ico"):
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "image/svg+xml")
            self.send_header("Content-Length", str(len(FAVICON_SVG)))
            self.send_header("Cache-Control", "public, max-age=86400")
            self.end_headers()
            self.wfile.write(FAVICON_SVG)
            return

        if path == "/" or path == "/index.html":
            index_file = STATIC_DIR / "index.html"
            if not index_file.exists():
                self.send_error(HTTPStatus.NOT_FOUND, "index.html no encontrado")
                return
            content = index_file.read_bytes()
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(content)))
            self.end_headers()
            self.wfile.write(content)
            return

        if path == "/api/ports":
            self._send_json({"ports": MONITOR.list_ports()})
            return

        if path == "/api/discover_wifi":
            devices = MONITOR.discover_wifi_devices(timeout_s=2.5)
            self._send_json({"devices": devices})
            return

        if path == "/api/state":
            self._send_json(MONITOR.get_state_snapshot())
            return

        if path == "/api/sessions":
            self._send_json({"sessions": MONITOR.list_saved_sessions(), "folder": str(SESSIONS_DIR)})
            return

        if path.startswith("/api/download/"):
            fname = urllib.parse.unquote(path[len("/api/download/"):])
            safe_name = os.path.basename(fname)
            target = (SESSIONS_DIR / safe_name).resolve()
            if not safe_name.endswith(".csv") or target.parent != SESSIONS_DIR.resolve() or not target.exists():
                self.send_error(HTTPStatus.NOT_FOUND, "Archivo CSV no encontrado")
                return
            content = target.read_bytes()
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "text/csv; charset=utf-8")
            self.send_header("Content-Disposition", f'attachment; filename="{safe_name}"')
            self.send_header("Content-Length", str(len(content)))
            self.end_headers()
            self.wfile.write(content)
            return

        self.send_error(HTTPStatus.NOT_FOUND, "Ruta no encontrada")

    def do_POST(self) -> None:
        parsed = urllib.parse.urlparse(self.path)
        path = parsed.path
        body = self._read_json_body()

        if path == "/api/connect":
            mode = str(body.get("mode", "real"))
            if mode == "sim":
                ok, msg = MONITOR.start_simulation()
            elif mode == "wifi":
                host = str(body.get("host", "")).strip()
                port = int(body.get("port", DEFAULT_WIFI_PORT))
                ok, msg = MONITOR.connect_wifi(host, port)
            else:
                port = str(body.get("port", "")).strip()
                baud = int(body.get("baudrate", 460800))
                if not port:
                    self._send_json({"ok": False, "message": "Selecciona un puerto COM."}, 400)
                    return
                ok, msg = MONITOR.connect_serial(port, baud)
            self._send_json({"ok": ok, "message": msg}, 200 if ok else 400)
            return

        if path == "/api/disconnect":
            MONITOR.disconnect()
            self._send_json({"ok": True, "message": "Desconectado"})
            return

        if path == "/api/start":
            ok, msg = MONITOR.start_capture()
            self._send_json({"ok": ok, "message": msg}, 200 if ok else 400)
            return

        if path == "/api/stop":
            ok, msg = MONITOR.stop_capture()
            self._send_json({"ok": ok, "message": msg})
            return

        if path == "/api/clear":
            ok, msg = MONITOR.clear_session()
            self._send_json({"ok": ok, "message": msg})
            return

        if path == "/api/led_test":
            ok, msg = MONITOR.trigger_led_test()
            self._send_json({"ok": ok, "message": msg}, 200 if ok else 400)
            return

        if path == "/api/auto_profile":
            duration_s = float(body.get("duration_s", 5.0))
            from_current = bool(body.get("from_current", False))
            ok, payload = MONITOR.run_auto_profile(duration_s=duration_s, from_current=from_current)
            self._send_json({"ok": ok, **payload}, 200 if ok else 400)
            return

        if path == "/api/thresholds":
            try:
                reposo = float(body.get("reposo", 0.35))
                alerta = float(body.get("alerta", 5.0))
                peligro = float(body.get("peligro", 12.0))
            except (TypeError, ValueError):
                self._send_json({"ok": False, "message": "Valores numericos invalidos."}, 400)
                return
            ok, msg = MONITOR.update_thresholds(reposo, alerta, peligro)
            self._send_json({"ok": ok, "message": msg}, 200 if ok else 400)
            return

        if path == "/api/sim_scenario":
            scenario = str(body.get("scenario", "normal"))
            ok, msg = MONITOR.set_sim_scenario(scenario)
            self._send_json({"ok": ok, "message": msg}, 200 if ok else 400)
            return

        if path == "/api/save_csv":
            session_name = str(body.get("session_name", "sesion_motor"))
            export_mode = str(body.get("export_mode", "resumen"))
            use_time_range = bool(body.get("use_time_range", False))
            start_time = str(body.get("start_time", ""))
            end_time = str(body.get("end_time", ""))
            ok, payload = MONITOR.save_session_csv(
                session_name=session_name,
                export_mode=export_mode,
                use_time_range=use_time_range,
                start_time=start_time,
                end_time=end_time,
            )
            self._send_json({"ok": ok, **payload}, 200 if ok else 400)
            return

        self.send_error(HTTPStatus.NOT_FOUND, "Endpoint no encontrado")


def main() -> None:
    host = "127.0.0.1"
    port = int(os.environ.get("PORT", "8000"))
    server = ThreadingHTTPServer((host, port), DashboardHandler)
    url = f"http://{host}:{port}"
    print("============================================================")
    print("  Monitor de Vibraciones de Motor AC (ESP32 Wi-Fi / USB)")
    print(f"  Dashboard activo en: {url}")
    print(f"  Carpeta de CSVs:     {SESSIONS_DIR}")
    print("  Presiona Ctrl+C para detener el servidor.")
    print("============================================================")

    if os.environ.get("NO_BROWSER", "0") != "1":
        threading.Timer(0.8, lambda: webbrowser.open(url)).start()

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nDeteniendo servidor...")
    finally:
        MONITOR.disconnect()
        server.server_close()


if __name__ == "__main__":
    main()
