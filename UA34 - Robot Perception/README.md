# 📡 UA34 — Robot Perception: Nodo Multisensorial y Captura de Imágenes

[![Volver al inicio](https://img.shields.io/badge/⬅%20Repositorio-Robo--Avanzada-152238?style=flat-square)](../README.md)
![MCU](https://img.shields.io/badge/MCU-Arduino_Uno-00979D?style=flat-square&logo=arduino&logoColor=white)
![Filtro](https://img.shields.io/badge/DSP-FIFO_5_%2B_Mediana_C-3776AB?style=flat-square)
![Visión](https://img.shields.io/badge/C%C3%A1mara-Webcam_USB_(OpenCV_%2F_V4L2)-5C3EE8?style=flat-square)

Entrega de la unidad **Robot Perception (IN4821)**. Implementa un sistema distribuido de adquisición sincronizada de sensores ambientales, ultrasonido y fotografía cruda sin filtros: el **Arduino Uno** ejecuta filtrado digital no bloqueante en tiempo real, la **Raspberry Pi 5** fusiona telemetría UART con fotogramas de webcam USB y los fragmenta por UDP, y la **laptop** almacena cada muestra en `Datos/`.

---

## 🏗️ Arquitectura de Percepción

```mermaid
flowchart LR
    subgraph ARD["🔌 Arduino Uno (sensor_firmware.ino · 9600 baud)"]
        S1["LDR (A0) · KY-013 (A1)"]
        S2["2× HC-SR04 (D2/D3 y D4/D5)"]
        DSP["Multitasking 25 ms (sin delay)\nCola FIFO (N=5) + Filtro Mediana"]
        S1 --> DSP
        S2 --> DSP
    end

    subgraph RASP["🍓 Raspberry Pi 5"]
        SRV["UDPPerceptionServer\n(server.py · UDP :2222)"]
        CAM["USBWebCamera\n(camera.py · OpenCV / V4L2)"]
        CAM --> SRV
    end

    subgraph LAP["💻 Laptop"]
        CLI["PerceptionClient (client.py)\nTeclas: 'p' (captura), 's' (estado), 'q'"]
        DS["DatasetStorage\nDatos/ (CSV + JPEG)"]
        CLI --> DS
    end

    DSP -->|"UART [DATA]"| SRV
    SRV <-->|"UDP :2222\nChunks 32 KB"| CLI
```

---

## 🔌 Pinout Arduino Uno (`sensor_firmware.ino`)

| Sensor | Magnitud | Pines Arduino Uno | Procesamiento |
| :--- | :--- | :---: | :--- |
| **LDR** | Nivel de luminosidad (`%`) | `A0` | Cola FIFO (`N=5`) + filtro de mediana |
| **KY-013** | Temperatura ambiente (`°C`) | `A1` | Cola FIFO (`N=5`) + filtro de mediana |
| **HC-SR04 #1** | Distancia frontal 1 (`cm`) | `TRIG = D2`, `ECHO = D3` | `d = 0.0343 * t_us / 2.0` + FIFO mediana-5 |
| **HC-SR04 #2** | Distancia frontal 2 (`cm`) | `TRIG = D4`, `ECHO = D5` | `d = 0.0343 * t_us / 2.0` + FIFO mediana-5 |

- Implementación alineada con la metodología de la materia (`applyFIFO()` y `sortArray()` en C encapsulados dentro de clases OOP, ciclo de fases de `25 ms` sin `delay()` y timeout de pulso de `25,000 µs`).

---

## 📂 Estructura de Carpetas

| Ruta | Descripción |
| :--- | :--- |
| **`arduino/sensor_firmware/`** | `sensor_firmware.ino` (`313` líneas) y `platformio.ini`. Nodo de sensores con filtrado digital y trama `[DATA]` a `9600` baud. |
| **`raspberry/camera.py`** | `USBWebCamera` y `CameraSnapshot` (`382` líneas): captura fotogramas JPEG crudos (100% sin filtros) vía OpenCV o respaldo nativo V4L2 en Linux. Ejecutable de forma independiente para diagnóstico. |
| **`raspberry/server.py`** | `UDPPerceptionServer` (`283` líneas): puente de dos hilos UDP↔UART con transmisión segura de imágenes en bloques `CHUNK_SIZE = 32768 B`. |
| **`laptop/client.py`** | `PerceptionClient`, `DatasetStorage` y `KeyboardReader` (`313` líneas): cliente interactivo multiplataforma para capturar muestras sincronizadas (`p`), consultar sensores (`s`) o salir (`q`). |
| **`Datos/`** | Directorio destino donde `DatasetStorage` guarda el archivo CSV de telemetría y las imágenes JPEG capturadas. |

---

## ▶️ Ejecución

```bash
# 1. En Raspberry Pi 5
cd "UA34 - Robot Perception/raspberry"
python3 server.py --serial-port /dev/ttyACM0 --baudrate 9600 --udp-port 2222 --camera 0

# 2. En Laptop (modo interactivo o captura única --once)
cd "UA34 - Robot Perception/laptop"
python client.py --ip <IP_RASPBERRY> --port 2222
```
