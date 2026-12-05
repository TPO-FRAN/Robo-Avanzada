# 👁️ Motor Activo de Visión Artificial (`vision_hu`) — `Entrega final/raspberry/vision_hu`

[![Volver a Raspberry](https://img.shields.io/badge/⬅%20Raspberry-README-152238?style=flat-square)](../README.md)
![Motor](https://img.shields.io/badge/Motor-Hu_Moments_%2B_Geometr%C3%ADa-5C3EE8?style=flat-square&logo=opencv&logoColor=white)
![Tests](https://img.shields.io/badge/Tests_Unitarios-14%2F14_OK-20C997?style=flat-square)

Módulo de **visión artificial activo en producción** integrado en `raspberry/main.py`, `hmi_stream.py` y `server.py` (introducido el 2 dic 2026 en los commits `2acef7f` → `3da8cdf`).

Detecta y clasifica marcadores naranja fluorescente desde la cámara móvil montada en el brazo de 2 GdL, centra automáticamente la figura moviendo los servomotores mediante un controlador visual por **Jacobiano 2×2** con detección de signo invertido, y registra cada captura con fotografía + telemetría completa de 25 columnas.

---

## 🔬 Pipeline de Detección, Seguimiento y Captura

```mermaid
flowchart LR
    CAM["Cámara Móvil USB\n(640×480)"] --> HSV["Segmentación Naranja HSV\n[7,85,155]–[18,255,255]\nMorfología k=3 · Área ≥ 1200 px²"]
    HSV --> CNT["Extracción de Contorno\nCentroide · Rectángulo · Área"]
    CNT --> DESC["Comparación vs shape_templates/\n0.45 × Hu Moments + 0.55 × Geometría\nthreshold=1.30 · margin=0.08"]
    DESC --> VOTE["TemporalTracker\nVentana=7 · Min votos=3 · Max pérdida=5"]
    VOTE -->|"Confirmado"| OUT["Overlay /movil.jpg + LED HMI Verde\n+ Resumen en comando ESTADO"]
    VOTE -->|"AJUSTAR"| SERVO["Control Visual Jacobiano 2×2\nA <base> <codo> (±25 px, auto-signo)"]
    VOTE -->|"CAPTURAR"| SAVE["save_capture()\n<Objeto>_<timestamp>.jpg + CSV (25 cols)"]
```

### Clases Soportadas (`shape_templates/`)

| Código Interno | Etiqueta Reportada | Plantilla Base | Índice `PLANTILLA` |
| :--- | :--- | :--- | :---: |
| `square` | **Cuadrado** | [`shape_templates/square.png`](shape_templates/square.png) | `1` |
| `triangle` | **Triangulo** | [`shape_templates/triangle.png`](shape_templates/triangle.png) | `2` |
| `irregular_1` | **Irregular 1** | [`shape_templates/irregular_1.png`](shape_templates/irregular_1.png) | `3` |
| `irregular_2` | **Irregular 2** | [`shape_templates/irregular_2.png`](shape_templates/irregular_2.png) | `4` |

*(Si hay objeto naranja pero no supera umbral/margen de clasificación, se reporta `Objeto naranja sin identificar` en vivo y `Sin identificar` al capturar.)*

---

## 📂 Estructura del Módulo

| Archivo / Carpeta | Líneas | Propósito |
| :--- | :---: | :--- |
| **[`detector.py`](detector.py)** | `515` | `HuShapeDetector` (carga múltiples plantillas por clase, segmenta HSV, calcula distancia combinada Hu + geometría) y `TemporalTracker` (estabilización por votación). |
| **[`manager.py`](manager.py)** | `563` | `HuVisionManager` (máquina de estados `VisionState`: `INACTIVO`, `AJUSTANDO`, `LISTO`, `CAPTURANDO`, `CAPTURA_GUARDADA`, `CANCELADO`, `ERROR`), `calculate_servo_target()` y lazo no bloqueante de `AJUSTAR`/`CAPTURAR`. |
| **[`capture.py`](capture.py)** | `180+` | Guardado atómico de `<Objeto>_<YYYYMMDD_HHMMSS_mmm>.jpg` y filas de **25 columnas** en `resultados.csv`, con manejo seguro de rutas Unicode. |
| **[`config.py`](config.py) & [`config.json`](config.json)** | `101` / `29` | Carga tipada de parámetros HSV, pesos Hu/geometría, votación temporal y parámetros del servocontrol visual (`adjust`). |
| **[`camera.py`](camera.py)** | `94` | Wrapper `CameraDevice` para acceso USB/V4L2 y descarte de frames obsoletos (`discard_until_now()`). |
| **[`vision_detector.py`](vision_detector.py)** | `345` | Utilidad standalone de prueba en escritorio (sin conectar al rover) para depurar máscara HSV, plantillas y votación. |
| **[`tests/test_vision_hu.py`](tests/test_vision_hu.py)** | `800+` | **14 pruebas unitarias y de integración** cubriendo detector, `AJUSTAR` con auto-inversión de signo, captura directa/post-ajuste, 11 campos UART, `/estado`, HMI 2×2 y `sample_sync.py`. |

---

## 🦾 Servocontrol Visual (`AJUSTAR`) — Parámetros Activos (`config.json`)

```json
"adjust": {
  "enabled": true,
  "jacobian_px_per_degree": [[8.0, 0.0], [0.0, 8.0]],
  "servo_limits": [[0, 180], [0, 180]],
  "tolerance_x_px": 25,
  "tolerance_y_px": 25,
  "stable_frames": 7,
  "timeout_s": 15.0,
  "settle_s": 0.25,
  "max_servo_step_deg": 5.0,
  "gain": 0.50
}
```

- **Precisión sin redondeo muerto:** `calculate_servo_target()` anula el eje que ya entró en `±25 px` y garantiza un paso mínimo de `1°` cuando el error aún supera la tolerancia.
- **Asentamiento limpio:** tras enviar `A <base> <codo>` al ESP32, espera `settle_s = 0.25 s` y descarta fotogramas previos (`discard_until_now()`).
- **Auto-inversión por eje:** si un movimiento incrementa el error de un eje en más de `8.0 px` (`abs(err) > abs(prev_err) + 8.0`), invierte automáticamente el signo de ese eje para corregir montajes invertidos de servo sin detener la misión.

---

## 📄 Esquema del CSV de Captura (25 Columnas)

Cada comando `CAPTURAR` (tanto directo `DIRECTO` como tras `AJUSTAR` → `AJUSTADO`) guarda la imagen y una fila con las siguientes 25 columnas (sincronizadas automáticamente hacia `laptop/muestras/muestras.csv`):

`capture_id, timestamp, figura, clase_interna, score, runner_up, centroide_x, centroide_y, area_px2, hu_1, hu_2, hu_3, hu_4, hu_5, hu_6, hu_7, imu_yaw_deg, ultrasonico_1_cm, ultrasonico_2_cm, temperatura_c, ldr_pct, brazo_base_deg, brazo_codo_deg, estado_ajuste, imagen_path`

---

## 🧪 Pruebas y Uso Standalone

```bash
# Ejecutar la suite completa de 14 pruebas (desde la raíz del repositorio)
python -m unittest discover -s "Entrega final/raspberry/vision_hu/tests" -t "Entrega final/raspberry" -v

# Prueba standalone del detector con webcam local (sin ESP32 ni servidor UDP)
python "Entrega final/raspberry/vision_hu/vision_detector.py" --camera 0 --width 640 --height 480
```
