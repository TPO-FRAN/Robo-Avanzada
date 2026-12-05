# 🛞 UA62 — Avance 2: Prototipo Integrado Rover 4WD (Arduino Uno + PCA9685)

[![Volver al inicio](https://img.shields.io/badge/⬅%20Repositorio-Robo--Avanzada-152238?style=flat-square)](../README.md)
![MCU](https://img.shields.io/badge/MCU-Arduino_Uno_(ATmega328P)-00979D?style=flat-square&logo=arduino&logoColor=white)
![Driver](https://img.shields.io/badge/Actuadores-PCA9685_I2C_%2B_6×_MG996R-FF7F00?style=flat-square)
![Hito](https://img.shields.io/badge/Entrega-Avance_2_(Nov_2026)-3776AB?style=flat-square)

Segunda entrega mayor del proyecto de **Robótica Avanzada**. Consolida por primera vez el chasis **4WD completo** con ruedas de `87.5 mm`, brazo robótico de **2 GdL**, magnetómetro **GY-511** para giros cerrados, doble sensor ultrasónico **HC-SR04** para evasión automática en reversa y la arquitectura distribuida de **3 niveles** (*Laptop doble terminal* ⇄ *Raspberry Pi 5 UDP:2222* ⇄ *Arduino Uno UART 115200*) que sirvió como base directa para la **[Entrega final](../Entrega%20final/README.md)**.

---

## 🏗️ Arquitectura del Prototipo

```mermaid
flowchart LR
    LAP["💻 Laptop\nlaptop/client.py\nDoble Terminal UDP"] <-->|"UDP :2222"| RASP["🍓 Raspberry Pi 5\nmain.py · server.py · control.py\nPreempción STOP + Push Asíncrono"]
    RASP <-->|"UART 115200\nW, G, A, X, ?"| ARD["🔌 Arduino Uno\nrover_firmware.ino\nEEPROM + PCINT2_vect"]
    ARD -->|"I2C 0x40"| PCA["PCA9685 16-ch PWM\n4× MG996R Ruedas (CH 0..3)\n2× MG996R Brazo (CH 4..5)"]
    IMU["GY-511 (0x1E)\nI2C Compartido"] --> ARD
    US["2× HC-SR04\nInterrupción PCINT2 + FIFO-5"] --> ARD
```

---

## 📂 Estructura de Carpetas

| Ruta | Contenido | Descripción |
| :--- | :--- | :--- |
| **`arduino/rover_firmware/`** | `rover_firmware.ino` (`52 KB`), `platformio.ini` | Firmware del rover sobre Arduino Uno: driver PCA9685, control diferencial de 4 servos continuos + brazo 2 GdL, calibración de centros en EEPROM, IMU GY-511 y 2× HC-SR04 con evasión en reversa. |
| **`arduino/servo_calibration/`** | `servo_calibration.ino` (`6.6 KB`), `platformio.ini` | Herramienta interactiva por Monitor Serie para calibrar el pulso neutro (`centerUs`), frecuencia del oscilador del PCA9685 (`O [hz]`), modo parada (`D <0\|1>`) y guardado en EEPROM (`E`). |
| **`raspberry/`** | `main.py`, `server.py`, `control.py` | Orquestador `RoverApplication`, servidor UDP de 2 hilos (`WiFiListener` + `CommandDispatcher`) con preempción de `STOP`, y puente UART `control.py` con opcodes compactos (`W, G, A, X, ?`). |
| **`laptop/`** | `client.py` (`376` líneas) | Cliente UDP orientado a objetos que abre automáticamente una segunda consola monitor (`--monitor`) vía puerto local efímero y handshake `__MONITOR_READY__`. |

---

## ▶️ Ejecución

```bash
# 1. En Raspberry Pi 5
cd "UA62 - Avance 2/raspberry"
python3 main.py --serial-port /dev/ttyACM0 --baudrate 115200 --udp-port 2222

# 2. En Laptop
cd "UA62 - Avance 2/laptop"
python client.py --ip <IP_RASPBERRY> --port 2222
```

---

## 🔀 Evolución hacia `Entrega final`

Las auditorías de este avance (detalladas en [`Entrega final/AUDITORIA_ARQUITECTURA.md`](../Entrega%20final/AUDITORIA_ARQUITECTURA.md)) motivaron las mejoras clave de la versión definitiva:

| Aspecto | `UA62 - Avance 2` | `Entrega final` |
| :--- | :--- | :--- |
| **MCU y Persistencia** | Arduino Uno (ATmega328P) + `EEPROM.h` | **ESP32 DevKit V1** (240 MHz, FPU) + **NVS (`Preferences`)** |
| **Tracción 4WD** | 4× servos continuos MG996R vía PCA9685 | **4× motores DC vía 2× L298N Mini** (8 LEDC `2 kHz`, freno activo `80 ms`) |
| **Control de Movimiento** | Lazo abierto en recta + filtro en cascada (~150 ms) | **Dual PID (`TurnPid` + `HeadingHold`)** sintonizado por FOPDT+SIMC + `median3` + `DRDY` |
| **Autonomía y Visión** | Control manual + evasión ultrasónica básica | **Navegación `A*` con ArUco (hasta 3 waypoints)** + **`vision_hu`** + **HMI 2×2** |
