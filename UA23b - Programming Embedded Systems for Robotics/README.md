# ⚙️ UA23b — Programming Embedded Systems for Robotics: Control Distribuido de Actuador

[![Volver al inicio](https://img.shields.io/badge/⬅%20Repositorio-Robo--Avanzada-152238?style=flat-square)](../README.md)
![MCU](https://img.shields.io/badge/MCU-Arduino_Uno-00979D?style=flat-square&logo=arduino&logoColor=white)
![Motor](https://img.shields.io/badge/Actuador-JGB37--520_12V_333_RPM_(330_PPR)-FF7F00?style=flat-square)
![Arquitectura](https://img.shields.io/badge/Puente-UDP_2222_↔_UART_9600-3776AB?style=flat-square)

Primera entrega fundacional del repositorio. Establece el patrón arquitectónico de **3 capas (*Laptop* ↔ *Raspberry Pi* ↔ *Microcontrolador*)** mediante el control remoto de un motor DC con caja reductora y encoder en cuadratura, usando colas *thread-safe*, paro de emergencia con enclavamiento y validación de comandos.

---

## 🏗️ Arquitectura de Control

```mermaid
flowchart LR
    LAP["💻 Laptop\nlaptop/client.py\nActuatorClient (Regex CLI)"] <-->|"Wi-Fi UDP :2222"| RASP["🍓 Raspberry Pi\nraspberry/server.py\nThread-1 WiFi → Queue → Thread-2 UART"]
    RASP <-->|"UART 9600 baud"| ARD["🔌 Arduino Uno\nactuator_firmware.ino\nMotorDriver + Encoder INT0"]
    ARD --> MOT["Motor JGB37-520 (12V, 333 RPM)\nPuente H (ENA=9, IN1=7, IN2=8)\nEncoder Hall AB (CHA=2, CHB=3)"]
```

---

## 🔌 Hardware y Pinout (`actuator_firmware.ino`)

| Componente | Especificación / Señal | Pines Arduino Uno |
| :--- | :--- | :---: |
| **Motor DC con reductora** | JGB37-520 · `12V`, `333 RPM` (relación `30:1`) | Puente H (`ENA = D9` PWM, `IN1 = D7`, `IN2 = D8`) |
| **Encoder Hall AB** | `11 PPR` eje motor → **`330 PPR`** eje de salida | `CHA = D2` (`INT0`), `CHB = D3` |
| **Indicador de paro** | LED de estado `STOP` enclavado | Pin `LED` integrado (`D13`) |

### Comandos Soportados (UDP `:2222` y Serial `9600` baud)
- `speed <0-255>` — Ajusta ciclo PWM del motor.
- `direction <CW|CCW>` — Cambia sentido de giro horario o antihorario.
- `speed <v>, direction <d>` *(o viceversa)* — Comando combinado atómico.
- `stop ON|OFF` / `resume` — Activa paro de seguridad bloqueando nuevas órdenes hasta reanudar.
- `status` — Consulta estado actual de velocidad, sentido, paro y lecturas de encoder.

---

## 📂 Estructura de Carpetas

| Ruta | Archivos | Descripción |
| :--- | :--- | :--- |
| **`arduino/actuator_firmware/`** | `actuator_firmware.ino`, `src/main.cpp`, `platformio.ini` | Firmware orientado a objetos (`MotorDriver`) con paro de seguridad y acuse `[ACK]` a `9600` baud. |
| **`raspberry/`** | `server.py` (`143` líneas) | Puente `UDPSerialBridge` de 2 hilos (`WiFi Listener` → `queue.Queue` → `UART Commander`) con autodetección de puerto serie. |
| **`laptop/`** | `client.py` (`103` líneas) | Cliente `ActuatorClient` con validación de sintaxis mediante expresiones regulares y timeout UDP (`3.0 s`). |
| **`Programas_base/`** | `arduinoUARTCom.ino`, `uart2Arduino.py`, `threadUART2Arduino.py`, `WiFi-UDP_server.py`, `WiFi-UDP_client.py` | Scripts semilla de referencia de la cátedra para comunicación UART básica, UART multi-hilo y sockets UDP. |

---

## ▶️ Ejecución

```bash
# 1. En Raspberry Pi
cd "UA23b - Programming Embedded Systems for Robotics/raspberry"
python3 server.py --serial-port /dev/ttyACM0 --baudrate 9600 --udp-port 2222

# 2. En Laptop
cd "UA23b - Programming Embedded Systems for Robotics/laptop"
python client.py --ip <IP_RASPBERRY> --port 2222
```
