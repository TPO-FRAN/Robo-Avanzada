# 🤖 Robo-Avanzada — Rover Autónomo 4WD con Visión Artificial, Dual PID y HMI 2×2

![ESP32](https://img.shields.io/badge/MCU-ESP32_DevKit_V1-E7352C?style=for-the-badge&logo=espressif&logoColor=white)
![Raspberry Pi 5](https://img.shields.io/badge/SBC-Raspberry_Pi_5-A22846?style=for-the-badge&logo=raspberrypi&logoColor=white)
![Python](https://img.shields.io/badge/Python-3.10%2B-3776AB?style=for-the-badge&logo=python&logoColor=white)
![OpenCV](https://img.shields.io/badge/Vision-OpenCV_%2B_Hu_Moments-5C3EE8?style=for-the-badge&logo=opencv&logoColor=white)
![PlatformIO](https://img.shields.io/badge/Firmware-PlatformIO_%2F_Arduino-FF7F00?style=for-the-badge&logo=platformio&logoColor=white)
![UDEM](https://img.shields.io/badge/UDEM-Rob%C3%B3tica_Avanzada-F2C94C?style=for-the-badge)

Sistema robótico móvil **4WD distribuido en 3 niveles** (*Laptop Estación de Control* ⇄ *Raspberry Pi 5* ⇄ *ESP32 DevKit V1*) desarrollado para la asignatura de **Robótica Avanzada** (*UDEM Rover Challenge*, Universidad de Monterrey).

El repositorio documenta la evolución ingenieril completa del proyecto —desde el control básico de un motor DC con encoder (`UA23b`) y percepción multisensorial (`UA34`), pasando por el prototipo 4WD en Arduino Uno (`UA62 - Avance 2`)— hasta la **[Entrega final](Entrega%20final/README.md)** completamente integrada con control **Dual PID sintonizado por FOPDT+SIMC**, navegación autónoma **A\* con localización aérea ArUco**, clasificación de figuras por **Momentos de Hu + geometría** con servocontrol visual del brazo de 2 GdL, telemetría ambiental/inercial en vivo y una **HMI 2×2** con sincronización automática de evidencias.

---

## 🏗️ Arquitectura del Sistema (`Entrega final`)

```mermaid
flowchart LR
    subgraph LAPTOP["💻 Estación Laptop (Operador + Visión Aérea)"]
        HMI["HMI 2×2 Tkinter\n(laptop/main.py)\nUGREEN + Brazo + LED + 2 Terminales"]
        CLI["Cliente CLI Doble Terminal\n(laptop/client.py)"]
        SYNC["Sincronizador de Muestras\n(sample_sync.py → muestras/)"]
        ARUCO["Cámara Aérea ArUco\n(CamaraBueno.py · DICT_6X6_50 ID=42)"]
    end

    subgraph RASP["🍓 Raspberry Pi 5 (Cómputo a Bordo)"]
        SRV["Servidor Multi-Hilo\n(server.py)\nUDP :2222 · TCP :6000"]
        NAV["Navegador Autónomo A*\n(navigation.py · 10 Hz)\nHasta 3 waypoints"]
        VIS["Motor de Visión Activo\n(vision_hu/)\nHSV + Hu + Geometría + Jacobiano"]
        HTTP["Hub Cámaras + HTTP\n(hmi_stream.py · :8080)\n/fija.jpg /movil.jpg /estado /capturas"]
        CTRL["Controlador UART\n(control.py · 115200 baud)"]
    end

    subgraph ESP["⚡ ESP32 DevKit V1 (Tiempo Real)"]
        FW["rover_firmware.ino\nDual PID (TurnPid + HeadingHold)\nNVS · Freno Activo 80 ms"]
        MOT["4× Motores DC\n2× L298N Mini (8 LEDC 2 kHz)"]
        ARM["Brazo 2 GdL\n2× MG996R (GPIO 23 / 5)"]
        SENS["Sensores\nGY-511 (I2C) · 2× HC-SR04\nLDR (GPIO 13) · KY-013 (GPIO 12)"]
    end

    HMI <-->|"UDP :2222"| SRV
    CLI <-->|"UDP :2222"| SRV
    HMI <-->|"HTTP :8080"| HTTP
    SYNC <-->|"HTTP :8080 (/capturas)"| HTTP
    ARUCO -->|"TCP :6000 (JSON Pose)"| SRV

    SRV <--> NAV
    SRV <--> VIS
    SRV <--> CTRL
    NAV --> CTRL
    VIS <--> CTRL
    VIS --> HTTP

    CTRL <-->|"UART 115200\nW, G, A, X, ? + [STATUS] 11 campos"| FW
    FW --> MOT
    FW --> ARM
    SENS --> FW
```

---

## ✨ Resultados Destacados Validados en Hardware Real

| Subsistema | Logro Técnico / Métrica Validada | Referencia |
| :--- | :--- | :--- |
| **Control de Giro (`TurnPid`)** | Identificación FOPDT + SIMC sobre hardware real: giro `+90°` con error **`+0.44°` (`0.49%`)**, `-90°` con **`+1.10°`**, **`0.00%` sobreimpulso** y `0` oscilaciones. | [`Entrega final/tools/`](Entrega%20final/tools/README.md) |
| **Rumbo Recto (`HeadingHold`)** | Compensación de asimetría mecánica (`minDuty=35%`, trim derecho `maxDuty=78%`) + PID sobre GY-511 a `75 Hz`: error **`RMS 0.86°`** a `+60%` y **`1.00°`** a `+70%`. | [`Entrega final/esp32/`](Entrega%20final/esp32/README.md) |
| **Navegación Autónoma `A*`** | Cuadrícula métrica (`2.00 × 1.50 m`), heurística Octile, `turn_penalty=0.15`, suavizado por línea de vista, soporte hasta **3 waypoints**, paro ante pérdida ArUco (`>0.5 s`) y replanificación por ultrasónicos (`OBS→CLR`). | [`Entrega final/raspberry/`](Entrega%20final/raspberry/README.md) |
| **Visión Artificial (`vision_hu`)** | Segmentación HSV naranja + **7 momentos de Hu (`0.45`) + descriptores geométricos (`0.55`)** + votación temporal (`7` frames) + servocontrol visual de 2 ejes con **auto-inversión de signo**. | [`Entrega final/raspberry/vision_hu/`](Entrega%20final/raspberry/vision_hu/README.md) |
| **Telemetría + HMI 2×2** | Trama UART `[STATUS]` de **11 campos** con lecturas reales de `IMU`, `2× HC-SR04`, `KY-013 (°C)` y `LDR (%)`; HMI Tkinter 2×2 con LED indicador ("flag") y sincronización automática a `muestras.csv` (**25 columnas**, 10 muestras reales). | [`Entrega final/laptop/`](Entrega%20final/laptop/README.md) |

---

## 🗺️ Evolución del Proyecto y Mapa de Carpetas

El repositorio conserva cada etapa académica como un hito autocontenido y navegable:

| Carpeta / Entrega | Arquitectura Hardware | Capacidades Principales | Documentación |
| :--- | :--- | :--- | :--- |
| **[`Entrega final/`](Entrega%20final/README.md)** ⭐ | **ESP32 DevKit V1** + 2× L298N Mini + Raspberry Pi 5 + 2× Cámaras USB + Cámara Aérea ArUco | Sistema completo de competencia: Dual PID con NVS, navegación autónoma `A*` (hasta 3 waypoints), visión `vision_hu`, brazo 2 GdL servoizado, HMI 2×2 y sincronización de `muestras/`. | **[Ver README Maestro →](Entrega%20final/README.md)** |
| **[`UA62 - Avance 2/`](UA62%20-%20Avance%202/README.md)** | Arduino Uno + PCA9685 + 6× MG996R + GY-511 + 2× HC-SR04 + Raspberry Pi 5 | Integración 4WD + brazo 2 GdL con protocolo UART compacto (`W, G, A, X, ?`), evasión ultrasónica con histéresis y cliente UDP de doble terminal. | [Ver README →](UA62%20-%20Avance%202/README.md) |
| **[`UA34 - Robot Perception/`](UA34%20-%20Robot%20Perception/README.md)** | Arduino Uno + LDR + KY-013 + 2× HC-SR04 + Webcam USB + Raspberry Pi 5 | Nodo de percepción con cola FIFO tamaño 5 + filtro de mediana en C sin `delay()`, transmisión de imágenes por fragmentos UDP de 32 KB y registro de dataset en `Datos/`. | [Ver README →](UA34%20-%20Robot%20Perception/README.md) |
| **[`UA23b - Programming Embedded Systems for Robotics/`](UA23b%20-%20Programming%20Embedded%20Systems%20for%20Robotics/README.md)** | Arduino Uno + Motor DC JGB37-520 (encoder 330 PPR) + Puente H + Raspberry Pi | Fundamentos de control embebido distribuido: firmware de actuador con interrupciones Hall, puente multi-hilo UDP↔UART y colección `Programas_base/`. | [Ver README →](UA23b%20-%20Programming%20Embedded%20Systems%20for%20Robotics/README.md) |

### Desglose de Subsistemas en `Entrega final/`

| Subsistema | Contenido | Documentación |
| :--- | :--- | :--- |
| **`Entrega final/esp32/`** | Firmware principal `rover_firmware.ino` (Dual PID, NVS, GY-511, HC-SR04, LDR/KY-013) y sketch `hardware_calibration.ino`. | [README ESP32 →](Entrega%20final/esp32/README.md) |
| **`Entrega final/raspberry/`** | Orquestador `main.py`, servidor UDP/TCP `server.py`, enlace UART `control.py`, planificador `navigation.py` y hub HTTP `hmi_stream.py`. | [README Raspberry →](Entrega%20final/raspberry/README.md) |
| **`Entrega final/raspberry/vision_hu/`** | Motor activo de visión artificial: detector híbrido (Hu + geometría), plantillas, servocontrol visual `AJUSTAR` y 14 pruebas unitarias. | [README vision_hu →](Entrega%20final/raspberry/vision_hu/README.md) |
| **`Entrega final/raspberry/vision_system/`** | Módulo alternativo de visión basado en perceptrón (servidor independiente UDP `2223` + generador de dataset sintético). | [README vision_system →](Entrega%20final/raspberry/vision_system/README.md) |
| **`Entrega final/laptop/`** | HMI 2×2 Tkinter (`main.py`), cliente CLI (`client.py`), sincronizador (`sample_sync.py`), cámara aérea ArUco (`CamaraBueno.py`) y `muestras/`. | [README Laptop →](Entrega%20final/laptop/README.md) |
| **`Entrega final/tools/`** | CLI de identificación FOPDT+SIMC y sintonización Dual PID (`tuner.py`), 74 logs experimentales CSV y suites de pruebas automatizadas. | [README Tools →](Entrega%20final/tools/README.md) |
| **`Entrega final/AUDITORIA_ARQUITECTURA.md`** | Auditoría técnica base de la migración `Avance 2 → Entrega final` (21 nov 2026). | [Ver Auditoría →](Entrega%20final/AUDITORIA_ARQUITECTURA.md) |

---

## 🚀 Inicio Rápido (`Entrega final`)

### 1. En la Raspberry Pi 5 (a bordo del rover)
```bash
cd "Entrega final/raspberry"
python3 main.py --serial-port /dev/ttyUSB0 --udp-port 2222 --camera-port 6000 --hmi-port 8080
```

### 2. En la Laptop (HMI Unificada 2×2)
```bash
cd "Entrega final/laptop"
python -m pip install pillow
python main.py --ip 172.32.227.240
```
*(Alternativamente, para control solo por consola de doble terminal: `python client.py --ip 172.32.227.240`.)*

### 3. Cámara Aérea ArUco *(solo para modo `AUTO`)*
```bash
cd "Entrega final/laptop"
# Ajustar CLIENT_LAPTOP_IP a la IP de la Raspberry Pi 5 dentro de CamaraBueno.py
python CamaraBueno.py
```

---

## 🧪 Verificación y Pruebas Automatizadas

Desde la raíz del repositorio:

```bash
# 1. Integración de visión vision_hu, HMI 2x2, servos AJUSTAR y sincronización de muestras (14/14 OK)
python -m unittest discover -s "Entrega final/raspberry/vision_hu/tests" -t "Entrega final/raspberry" -v

# 2. Métricas de sintonización Dual PID e identificación FOPDT+SIMC (6/6 OK)
python -m unittest "Entrega final/tools/test_tuner_metrics.py" -v

# 3. Planificador A*, conversión ArUco e integración loopback UDP+TCP (9 pruebas)
python -m unittest "Entrega final/tools/test_autonomous_nav.py" -v
```

> [!NOTE]
> En `HEAD` (`ae40e4d`), `vision_hu` pasa **14/14** y `test_tuner_metrics` pasa **6/6**. En `test_autonomous_nav` pasan **8/9** pruebas: la aserción de velocidad máxima de giro en sitio (`<= 55%`) quedó del rango previo al ajuste físico final del 2 dic (`60–75%` PWM en `navigation.py`).

---

## 👥 Equipo y Créditos

- **Institución:** Universidad de Monterrey (UDEM) — Curso de Robótica Avanzada (*UDEM Rover Challenge*).
- **Autores / Contribuidores:**
  - **Diego Franco (`TPO-FRAN`)** — Arquitectura embebida ESP32, Dual PID + FOPDT/SIMC, navegación autónoma `A*`, integración `vision_hu`, HMI 2×2 y protocolo distribuido.
  - **María Julia (`Mariajulia17`)** — Módulo de visión `vision_system` (perceptrón + dataset sintético), primeras iteraciones HMI dual-cámara y pruebas de visión.
