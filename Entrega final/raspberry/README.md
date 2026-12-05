# 🍓 Nodo de Cómputo a Bordo (Raspberry Pi 5) — `Entrega final/raspberry`

[![Volver a Entrega final](https://img.shields.io/badge/⬅%20Entrega_final-README-152238?style=flat-square)](../README.md)
![SBC](https://img.shields.io/badge/SBC-Raspberry_Pi_5-A22846?style=flat-square&logo=raspberrypi&logoColor=white)
![Puertos](https://img.shields.io/badge/Puertos-UDP_2222_%7C_TCP_6000_%7C_HTTP_8080-3776AB?style=flat-square)

Cerebro de alto nivel del rover ejecutado en la **Raspberry Pi 5**. Desacopla por completo la red, la planificación autónoma `A*`, la captura de doble cámara USB, la visión artificial (`vision_hu`) y el parseo de comandos en español del firmware en tiempo real del ESP32.

---

## 🏗️ Arquitectura Multi-Hilo

```mermaid
flowchart TB
    subgraph NET["Interfaces de Red"]
        UDP["UDP :2222\nLaptop HMI / CLI"]
        TCP["TCP :6000\nCamaraBueno.py (ArUco)"]
        HTTP["HTTP :8080\nHMI Snapshots + /capturas"]
    end

    subgraph RASP["raspberry/main.py (RoverApplication)"]
        T1["Thread-1: WiFiListener\nPreempción inmediata de ALTO/STOP"]
        T2["Thread-2: CommandDispatcher\nMANU ↔ AUTO · Brazo · Visión"]
        T3["Thread-3: CameraTCPListener\nRecepción pose JSON ArUco"]
        T4["Thread-4: AutonomousNavigator\nLazo A* a 10 Hz (hasta 3 waypoints)"]
        HUB["ArmVisionCameraHub + HMIImageServer\nUGREEN (180°) + Cámara Móvil USB"]
        VHU["HuVisionManager (vision_hu/)\nAJUSTAR · CAPTURAR · PLANTILLA"]
        CTRL["RoverController (control.py)\nUART 115200 · W, G, A, X, ?"]
    end

    UDP <--> T1
    T1 --> T2
    T2 <--> CTRL
    T2 <--> T4
    T2 <--> VHU
    TCP --> T3
    T3 --> T4
    T4 --> CTRL
    VHU <--> CTRL
    VHU <--> HUB
    HUB <--> HTTP
    CTRL <-->|"Async Push\n(TD, OBS, CLR)"| UDP
```

---

## 📂 Módulos del Subsistema

| Archivo / Carpeta | Líneas | Responsabilidad |
| :--- | :---: | :--- |
| **[`main.py`](main.py)** | `250` | Punto de entrada (`RoverApplication`). Resuelve fuentes USB por defecto, coordina el ciclo de vida de `RoverController`, `UDPRoverServer`, `ArmVisionCameraHub`, `HuVisionManager` y `HMIImageServer`, y ejecuta paro `STOP` seguro ante `Ctrl+C`. |
| **[`server.py`](server.py)** | `482` | Servidor híbrido multi-hilo UDP (`2222`) + TCP (`6000`). Aplica preempción prioritaria a `ALTO`/`STOP`, bloquea comandos manuales de tracción en modo `AUTO`, integra la figura viva de cámara móvil en `ESTADO` y hace push asíncrono de eventos al cliente. |
| **[`control.py`](control.py)** | `770+` | Enlace UART (`115200 baud`, `/dev/ttyUSB0`) hacia el ESP32 usando los 5 opcodes compactos (`W, G, A, X, ?`). Parsea tramas `[STATUS]` de **11 y 9 campos** (con `temperatura_c` y `ldr_pct`), calcula cinemática diferencial para ruedas de `87.5 mm`, gestiona el brazo 2 GdL y provee modo de simulación offline. |
| **[`navigation.py`](navigation.py)** | `659` | Planificador global **`AStarPlanner`** y controlador de seguimiento **`AutonomousNavigator`** a `10 Hz`. |
| **[`hmi_stream.py`](hmi_stream.py)** | `500+` | Captura continua de cámara fija UGREEN (rotada `180°` por montaje invertido) y cámara móvil del brazo con overlay de detección `vision_hu`, además del servidor HTTP (`:8080`) para la HMI y descarga de muestras. |
| **[`vision_hu/`](vision_hu/README.md)** ⭐ | — | **Motor de visión activo en producción** (HSV + 7 momentos de Hu + geometría + votación temporal + servocontrol visual `AJUSTAR`). |
| **[`vision_system/`](vision_system/README.md)** | — | Módulo alternativo independiente basado en perceptrón (`UDP 2223` + dataset sintético). No se ejecuta simultáneamente con `main.py` por exclusividad del puerto UART. |

---

## 🧭 Navegación Autónoma A\* (`navigation.py`)

- **Conversión de marco aéreo:** `camera_rot_to_cart_deg()` transforma la rotación de `CamaraBueno.py` (coordenadas de imagen `+Y` hacia abajo) al marco cartesiano estándar antihorario (`+X` derecha, `+Y` arriba).
- **Planificador `AStarPlanner`:**
  - Cuadrícula métrica configurable: `2.00 × 1.50 m`, celdas de `0.20 m`, matriz de obstáculos configurable.
  - Heurística **Octile** (8 direcciones con prevención estricta de *corner-cutting* diagonal) o Manhattan (4 direcciones).
  - Penalización de cambio de dirección (`turn_penalty = 0.15`) y suavizado de trayectoria por línea de vista (`smooth_cell_path`) para generar trayectorias limpias sin zigzags.
- **Seguimiento `AutonomousNavigator` (`10 Hz`):**
  - Soporta misiones multi-tramo de **hasta 3 waypoints** (`AUTO x1 y1 [x2 y2] [x3 y3]` o `META ...`).
  - Tolerancia de meta: **`0.05 m`** (`5 cm`); desaceleración proporcional dentro de `0.35 m`; tolerancia de waypoint intermedio `0.15 m`.
  - Giro diferencial en sitio cuando `|err_deg| > 25°`: **`60–75%` PWM** (ajustado el 2 dic en `ae40e4d` para vencer la fricción real).
  - **Seguridad:** frena de inmediato (`X`) si el ArUco se pierde `> 0.50 s`, si el operador envía `MANU`/`ALTO`, o si el ESP32 reporta `OBS` (pausa el lazo y replanifica automáticamente al recibir `CLR`).

---

## 🌐 API HTTP para la HMI y Muestras (`hmi_stream.py`, puerto `8080`)

| Endpoint | Método | Descripción |
| :--- | :---: | :--- |
| `/fija.jpg` | `GET` | Fotograma JPEG más reciente de la cámara fija frontal **UGREEN** (con corrección `cv2.ROTATE_180`). |
| `/movil.jpg` *(alias `/brazo.jpg`)* | `GET` | Fotograma JPEG más reciente de la cámara móvil del brazo con overlay de contorno, centroide, clase y estado `vision_hu`. |
| `/estado` | `GET` | JSON en vivo con estado de ambas cámaras, reconexión y bloque `"vision"` (`habilitada`, `detectado`, `confirmado`, `figura_actual`, `score`, `runner_up`, `area_px2`, `centroide`, `ultima_captura`). |
| `/capturas` | `GET` | Manifiesto JSON de las capturas guardadas en `vision_hu/resultados.csv` para sincronización incremental desde `laptop/sample_sync.py`. |
| `/capturas/<archivo.jpg>` | `GET` | Descarga binaria de la fotografía de muestra `<Objeto>_<timestamp>.jpg`. |

### Cámaras USB por Defecto (Linux `/dev/v4l/by-id/`)
- **Cámara fija frontal:** `/dev/v4l/by-id/usb-Image+_UGREEN_Camera_4K_LL-0000000001-video-index0`
- **Cámara móvil del brazo:** `/dev/v4l/by-id/usb-BC-250219-ZW_USB_Camera_01.00.00-video-index0`
- Se rechaza automáticamente asignar el mismo dispositivo a ambas cámaras para prevenir bloqueos V4L2.

---

## ▶️ Ejecución y Argumentos CLI (`main.py`)

```bash
cd "Entrega final/raspberry"

# Arranque estándar en el rover (ambas cámaras USB + visión activa + HTTP 8080)
python3 main.py --serial-port /dev/ttyUSB0

# Opciones avanzadas
python3 main.py \
  --udp-ip 0.0.0.0 --udp-port 2222 \
  --camera-port 6000 \
  --serial-port /dev/ttyUSB0 --baudrate 115200 \
  --hmi-ip 0.0.0.0 --hmi-port 8080 \
  --fixed-usb /dev/v4l/by-id/usb-Image+_UGREEN_Camera_4K_LL-0000000001-video-index0 \
  --mobile-usb /dev/v4l/by-id/usb-BC-250219-ZW_USB_Camera_01.00.00-video-index0
```

| Flag | Default | Descripción |
| :--- | :--- | :--- |
| `--udp-ip` / `--udp-port` | `0.0.0.0` / `2222` | Dirección y puerto del servidor UDP de control. |
| `--camera-port` | `6000` | Puerto TCP para la pose ArUco desde `CamaraBueno.py`. |
| `--serial-port` / `--baudrate` | `/dev/ttyUSB0` / `115200` | Puerto serie hacia el ESP32 DevKit V1. |
| `--hmi-ip` / `--hmi-port` | `0.0.0.0` / `8080` | Servidor HTTP de snapshots y `/capturas`. |
| `--fixed-usb` / `--mobile-usb` | Rutas `by-id` UGREEN y brazo | Dispositivo/índice USB (`none` para desactivar individualmente). |
| `--mobile-csi` | `None` | Índice `Picamera2` opcional para cámara CSI en el brazo. |
| `--no-hmi` / `--no-vision` | `False` | Desactiva servidor HTTP o procesamiento/overlay `vision_hu`. |
