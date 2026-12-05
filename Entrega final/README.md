# 🚀 Entrega Final — Sistema Integrado del Rover Autónomo 4WD

[![Volver al inicio](https://img.shields.io/badge/⬅%20Repositorio-Robo--Avanzada-152238?style=flat-square)](../README.md)
![Estado](https://img.shields.io/badge/Estado-Validado_en_Hardware-20C997?style=flat-square)
![HEAD](https://img.shields.io/badge/Versi%C3%B3n-2_Dic_2026_(ae40e4d)-3776AB?style=flat-square)

Esta carpeta contiene el **sistema definitivo de competencia** del rover 4WD para el *UDEM Rover Challenge*. Integra tracción 4WD sobre **ESP32 DevKit V1** con control **Dual PID** persistido en NVS, navegación autónoma **A\*** guiada por cámara aérea **ArUco**, reconocimiento de figuras naranjas por **Momentos de Hu + geometría** (`vision_hu`), servocontrol visual del brazo de 2 GdL, telemetría ambiental real (**KY-013** y **LDR**) y una **HMI unificada 2×2** con sincronización automática de fotografías y registros CSV hacia la laptop.

---

## 📑 Mapa de Subsistemas

| Carpeta / Archivo | Responsabilidad | Documentación |
| :--- | :--- | :--- |
| **[`esp32/`](esp32/README.md)** | Firmware tiempo real (`rover_firmware.ino`) + herramienta `hardware_calibration.ino` en ESP32 DevKit V1. | [Ver README ESP32 →](esp32/README.md) |
| **[`raspberry/`](raspberry/README.md)** | Orquestador `main.py`, servidor UDP/TCP `server.py`, enlace UART `control.py`, navegador `A*` (`navigation.py`) y hub HTTP `hmi_stream.py`. | [Ver README Raspberry →](raspberry/README.md) |
| **[`raspberry/vision_hu/`](raspberry/vision_hu/README.md)** | **Motor de visión activo en producción:** segmentación HSV, 7 momentos de Hu + geometría, votación temporal y servocontrol `AJUSTAR`. | [Ver README vision_hu →](raspberry/vision_hu/README.md) |
| **[`raspberry/vision_system/`](raspberry/vision_system/README.md)** | Módulo alternativo de visión basado en perceptrón (servidor independiente UDP `2223` + dataset sintético). | [Ver README vision_system →](raspberry/vision_system/README.md) |
| **[`laptop/`](laptop/README.md)** | HMI Tkinter 2×2 (`main.py`), cliente CLI doble terminal (`client.py`), sincronizador (`sample_sync.py`), cámara aérea (`CamaraBueno.py`) y carpeta `muestras/`. | [Ver README Laptop →](laptop/README.md) |
| **[`tools/`](tools/README.md)** | Sintonizador FOPDT+SIMC (`tuner.py`), 74 logs CSV de ensayos físicos y pruebas automatizadas (`test_tuner_metrics.py`, `test_autonomous_nav.py`). | [Ver README Tools →](tools/README.md) |
| **[`AUDITORIA_ARQUITECTURA.md`](AUDITORIA_ARQUITECTURA.md)** | Auditoría base de migración desde `UA62 - Avance 2` (21 nov 2026). | [Ver documento →](AUDITORIA_ARQUITECTURA.md) |

---

## 🔄 Flujo Operativo de una Misión Completa

```mermaid
sequenceDiagram
    actor Op as Operador (HMI 2×2)
    participant Lap as Laptop (main.py / sample_sync)
    participant Cam as CamaraBueno.py (ArUco)
    participant Pi as Raspberry Pi 5 (server + nav + vision_hu)
    participant Esp as ESP32 DevKit V1 (rover_firmware)

    Op->>Lap: AUTO 0.80 0.40 1.20 0.80
    Lap->>Pi: UDP :2222 ("AUTO ...")
    loop 10 Hz mientras haya ruta A*
        Cam-->>Pi: TCP :6000 JSON {x, y, rotacion, detected}
        Pi->>Esp: UART 115200 ("W <l> <r>")
        Esp-->>Pi: [EVENT] OBS / CLR (si HC-SR04 <= 13 cm)
    end
    Pi-->>Lap: [EVENT] Meta alcanzada (r <= 0.05 m)
    Note over Op,Lap: LED "flag" en HMI cambia a VERDE al confirmar figura en /movil.jpg
    Op->>Lap: AJUSTAR
    Lap->>Pi: UDP :2222 ("AJUSTAR")
    loop Centrado visual por Jacobiano
        Pi->>Esp: UART ("A <base> <codo>")
    end
    Pi-->>Lap: [VISION] LISTO (centrada dentro de ±25 px)
    Op->>Lap: CAPTURAR
    Lap->>Pi: UDP :2222 ("CAPTURAR")
    Pi->>Esp: UART ("?")
    Esp-->>Pi: [STATUS] 11 campos (IMU, US1, US2, Temp, LDR, Brazo)
    Pi-->>Lap: [VISION] CAPTURA_GUARDADA
    Lap->>Pi: HTTP :8080 GET /capturas + imagen JPG
    Note over Lap: Guarda muestras/<Objeto>_<timestamp>.jpg + muestras.csv (25 cols)
```

---

## 📅 Bitácora de Ingeniería — Últimos 5 Días (28 Nov – 2 Dic 2026)

Durante la recta final previa a la competencia se ejecutaron **5 ciclos intensivos de ingeniería, identificación en hardware real e integración end-to-end**:

### 1. Identificación de Planta FOPDT + SIMC y Dual PID (`28 nov` · commit `32280bf`)
- Se implementó `TurnPid` en lazo cerrado dentro de `rover_firmware.ino` junto con streaming de telemetría `[CSV]` a `75 Hz` y persistencia independiente en ESP32 NVS (`"turn"`, `"hdg"`, `"rover"`, `"imu"`).
- Se construyó [`tools/tuner.py`](tools/tuner.py) para ejecutar pruebas escalón en lazo abierto (`TEST_OL`) y corridas instrumentadas en lazo cerrado (`TEST_TURN`, `TEST_STRAIGHT`), generando los primeros 28 logs CSV en `tools/logs/` y validando la lógica offline con [`tools/test_tuner_metrics.py`](tools/test_tuner_metrics.py) (**6/6 OK**).

### 2. Navegación Autónoma A\* + Localización Aérea ArUco (`30 nov – 1 dic` · commits `c473932`, `53fe4e8`, `27ace0d`, `ae40e4d`)
- Se desarrolló [`raspberry/navigation.py`](raspberry/navigation.py) con `AStarPlanner` sobre cuadrícula métrica configurable (`2.00 × 1.50 m`, celdas `0.20 m`, heurística Octile sin *corner-cutting*) y `AutonomousNavigator` a `10 Hz`.
- Se integró un servidor TCP (`CameraTCPListener`, puerto `6000`) en [`raspberry/server.py`](raspberry/server.py) para recibir pose JSON de [`laptop/CamaraBueno.py`](laptop/CamaraBueno.py) (`DICT_6X6_50`, ID=42).
- Evolución iterativa en pruebas de pista: soporte para **hasta 3 waypoints** en un solo comando (`AUTO x1 y1 x2 y2 x3 y3`), penalización de giros (`turn_penalty=0.15`), suavizado de ruta por línea de vista (`smooth_cell_path`), bloqueo de conducción manual mientras `AUTO` está activo, paro automático ante pérdida del ArUco (`> 0.5 s`), replanificación tras evasión ultrasónica `OBS→CLR` y ajuste final del giro diferencial en sitio a **`60–75%` PWM** (`ae40e4d`).

### 3. Reasignación de Hardware y Sensores Ambientales Reales (`30 nov – 1 dic` · commits `d562ad1`, `7d99225`, `4480456`, `2acef7f`)
- Se reasignó el servo de **codo del brazo (`PIN_ARM_E`)** a **`GPIO 5`**, liberando **`GPIO 13`** para el sensor de luminosidad **LDR (`ADC2_CH4`)** y **`GPIO 12`** para el termistor **KY-013 (`ADC2_CH5`)**.
- Se amplió la trama UART `[STATUS]` de 9 a **11 campos** (`temp_dC` y `ldr_dpct`) con compatibilidad retroactiva en `raspberry/control.py`, incorporando lecturas físicas reales (~`33.6–34.5 °C` y `70.4–72.6 %`) tanto en `ESTADO` como en el CSV de capturas.

### 4. Re-calibración Física y Re-sintonización Dual PID ante Nueva Masa (`2 dic madrugada`)
- Al incrementar la masa del chasis con cámaras, cableado y estructura final, las pruebas físicas revelaron tres no linealidades: offset magnético obsoleto en NVS, mayor fricción estática (`minDutyPct` insuficiente) y asimetría mecánica L/R (~22%).
- Se extendió la rutina de autocalibración `I C` (`TURN_CAL_SPD=80`, `8.5–12.0 s`), se elevó `minDutyPct` a **`35%`** (eliminando la zona muerta: `u0 = 0.00%`) y se aplicó trim derecho **`maxDutyPct = 78%`** (`FR`/`RR`).
- Nueva validación física en hardware (46 logs adicionales del `2026-12-02` en `tools/logs/`):
  - **`TurnPid`** (`Kp=2.10, Ki=0.55, Kd=0.18, tol=2.25°`): `+90°` → `89.56°` (error `+0.44°`, `0%` overshoot), `-90°` → `88.90°` (error `+1.10°`, `0%` overshoot), `-180°` → `179.11°`.
  - **`HeadingHold`** (NVS validado `Kp=3.80, Ki=0.65, Kd=0.25, tol=0.80°`): recta `+60%` → `RMS 0.86°`, `+70%` → `RMS 1.00°`.

### 5. Migración a `vision_hu`, HMI 2×2 con LED y Sincronización de `muestras/` (`2 dic tarde` · commits `5f79727` → `ae40e4d`)
- **Cámaras USB activas por defecto** en `raspberry/main.py` (`/dev/v4l/by-id/...`), incluyendo rotación **`180°`** (`cv2.ROTATE_180`) de la cámara fija UGREEN montada invertida (`ad21b5f`).
- **Nuevo motor de visión activo [`vision_hu/`](raspberry/vision_hu/README.md):** reemplaza en producción al módulo experimental `vision_system/` usando segmentación naranja HSV + **7 momentos de Hu + descriptores geométricos** contra 4 plantillas (`Cuadrado`, `Triangulo`, `Irregular 1`, `Irregular 2`) con votación temporal.
- **Servocontrol visual activo en `AJUSTAR`:** habilitado Jacobiano `[[8,0],[0,8]] px/°`, `gain=0.50`, paso máximo `5°`, descarte de frames durante asentamiento (`0.25 s`) y **auto-inversión de signo por eje** cuando el error diverge.
- **HMI Unificada 2×2 ([`laptop/main.py`](laptop/main.py)):** panel oscuro de 4 cuadrantes (`UGREEN Fija`, `Cámara Móvil / Visión`, `Terminal de Comandos`, `Terminal de Respuestas`) + **luz LED ("flag")** en encabezado (verde/ámbar/gris/rojo) + figura detectada reportada directamente en `ESTADO`.
- **Sincronización automática ([`laptop/sample_sync.py`](laptop/sample_sync.py)):** cada `CAPTURAR` descarga automáticamente la imagen `<Objeto>_<timestamp>.jpg` y agrega la fila de **25 columnas** a [`laptop/muestras/muestras.csv`](laptop/muestras/muestras.csv) (10 capturas reales registradas el 2 dic).

---

## 🔌 Matriz de Puertos y Protocolos de Red

| Interfaz | Protocolo / Puerto | Dirección | Propósito |
| :--- | :--- | :---: | :--- |
| **Laptop ↔ Raspberry Pi 5** | **UDP `2222`** | Bidireccional | Comandos de control (`MANU`/`AUTO`/Brazo/Visión), respuestas y push asíncrono de eventos (`TD`, `OBS`, `CLR`, `AUTO`, `VISION`). |
| **Cámara Aérea → Raspberry Pi 5** | **TCP `6000`** | Laptop → RPi | Flujo JSON delimitado por línea desde `CamaraBueno.py` con pose métrica ArUco (`x`, `y`, `rotacion`, `detected`). |
| **Laptop HMI ↔ Raspberry Pi 5** | **HTTP `8080`** | RPi → Laptop | Snapshots `/fija.jpg`, `/movil.jpg`, `/brazo.jpg`, telemetría JSON `/estado` y sincronización `/capturas` + `/capturas/<img.jpg>`. |
| **Raspberry Pi 5 ↔ ESP32 DevKit** | **UART `115200` baud** | Bidireccional | Opcodes compactos (`W`, `G`, `A`, `X`, `?`), respuestas `[ACK]`/`[STATUS]` (11 campos) y eventos en tiempo real (`[EVENT]`). |

---

## 🎮 Catálogo Maestro de Comandos (UDP `:2222` / HMI / CLI)

| Categoría | Comando | Descripción |
| :--- | :--- | :--- |
| **Tracción Manual (`MANU`)** | `ADELANTE [vel]` / `ATRAS [vel]` | Avanza o retrocede (`0–100%`, defecto `50%`) con `HeadingHold` activo. |
| | `GIRARD [vel]` / `GIRARI [vel]` | Giro diferencial continuo a derecha o izquierda. |
| | `GIROD <deg>` / `GIROI <deg>` | Giro de precisión en lazo cerrado con IMU GY-511 (`TurnPid`). |
| | `ALTO` / `STOP` | Paro de emergencia inmediato (freno activo `80 ms`, cancela `AUTO` y `AJUSTAR`). |
| **Navegación Autónoma** | `AUTO` / `AUTO <x1> <y1> [x2 y2] [x3 y3]` | Activa modo `AUTO` y planifica ruta `A*` hacia 1–3 waypoints en metros (aliases: `META`). Bloquea tracción manual. |
| | `MANU` | Retorna al modo manual deteniendo el rover de inmediato. |
| **Brazo 2 GdL** | `BRAZO <base> <codo>` | Posiciona los servos del brazo (`0–180°`). |
| | `BRAZOH` / `BRAZOEXT` | Posición reposo (`90°, 25°`) o extendida (`90°, 145°`). |
| **Visión (`vision_hu`)** | `AJUSTAR` | Centra la figura naranja en la cámara móvil moviendo el brazo por Jacobiano (`±25 px`). |
| | `CAPTURAR` | Toma fotografía y guarda fila de 25 columnas en CSV (funciona en modo directo o tras `AJUSTAR`). |
| | `PLANTILLA <1-4\|nombre>` / `RECARGAR_PLANTILLAS` | Guarda el contorno naranja actual como nueva plantilla y recarga la base de referencias. |
| | `VISION_ESTADO` / `CANCELAR` | Consulta estado del gestor de visión o cancela un ajuste en curso. |
| **Diagnóstico** | `ESTADO` / `STATUS` / `PING` | Consulta completa de ruedas, brazo, IMU GY-511, US1/US2, Temp (°C), LDR (%) y figura en cámara móvil. |

---

## 🛠️ Guía Rápida de Puesta en Marcha

1. **Firmware ESP32:** Compilar y subir [`esp32/rover_firmware/rover_firmware.ino`](esp32/README.md) al ESP32 DevKit V1 (conectado a `/dev/ttyUSB0` en la Raspberry Pi 5).
2. **Servidor en Raspberry Pi 5:**
   ```bash
   cd "Entrega final/raspberry"
   python3 main.py --serial-port /dev/ttyUSB0 --hmi-port 8080
   ```
3. **HMI 2×2 en Laptop:**
   ```bash
   cd "Entrega final/laptop"
   python -m pip install pillow
   python main.py --ip 172.32.227.240
   ```
4. **Cámara Aérea ArUco (opcional para modo `AUTO`):**
   ```bash
   cd "Entrega final/laptop"
   python CamaraBueno.py
   ```
5. **Verificación previa (offline):**
   ```bash
   python -m unittest discover -s "Entrega final/raspberry/vision_hu/tests" -t "Entrega final/raspberry" -v
   python -m unittest "Entrega final/tools/test_tuner_metrics.py" -v
   python -m unittest "Entrega final/tools/test_autonomous_nav.py" -v
   ```
