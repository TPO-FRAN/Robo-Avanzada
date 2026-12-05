# ⚡ Firmware Embebido ESP32 DevKit V1 — `Entrega final/esp32`

[![Volver a Entrega final](https://img.shields.io/badge/⬅%20Entrega_final-README-152238?style=flat-square)](../README.md)
![MCU](https://img.shields.io/badge/MCU-ESP32_DevKit_V1_(240MHz)-E7352C?style=flat-square&logo=espressif&logoColor=white)
![UART](https://img.shields.io/badge/UART-115200_baud-3776AB?style=flat-square)
![NVS](https://img.shields.io/badge/Persistencia-ESP32_NVS_(Preferences)-20C997?style=flat-square)

Subsistema de control en tiempo real del rover ejecutado sobre **ESP32 DevKit V1** (compatible con ESP32 Arduino Core **2.x y 3.x** vía wrappers `pwmAttach`/`pwmWrite` y PlatformIO).

Contiene dos proyectos PlatformIO/Arduino independientes:
- **[`rover_firmware/`](rover_firmware/rover_firmware.ino)** — Firmware de operación completa (`2,237` líneas): tracción diferencial 4WD con freno activo, brazo 2 GdL directo por LEDC, IMU **GY-511** a `75 Hz`, **Dual PID (`TurnPid` + `HeadingHold`)**, evasión ultrasónica con interrupciones hardware, sensores ambientales **LDR + KY-013**, telemetría `[CSV]` para sintonización y persistencia en **NVS**.
- **[`hardware_calibration/`](hardware_calibration/hardware_calibration.ino)** — Utilidad interactiva de banco (`370` líneas) para probar motores DC individuales, freno activo, pulsos/ángulos de los 2 servos del brazo y escaneo I2C del GY-511.

---

## 🔌 Pinout Oficial Vigente (`HEAD · ae40e4d`)

| Subsistema | Señal | GPIO ESP32 | Periférico / Configuración | Notas Eléctricas |
| :--- | :--- | :---: | :--- | :--- |
| **L298N Mini Izq — Motor FL (`0`)** | `IN1` / `IN2` | **25** / **26** | LEDC ch `0` / `1` (`2 kHz`, `10-bit`) | `inv=0`, `min=35%`, `max=100%` |
| **L298N Mini Izq — Motor RL (`1`)** | `IN3` / `IN4` | **27** / **14** | LEDC ch `2` / `3` (`2 kHz`, `10-bit`) | `inv=0`, `min=35%`, `max=100%` |
| **L298N Mini Der — Motor FR (`2`)** | `IN1` / `IN2` | **32** / **33** | LEDC ch `4` / `5` (`2 kHz`, `10-bit`) | `inv=1`, `min=35%`, `max=78%` |
| **L298N Mini Der — Motor RR (`3`)** | `IN3` / `IN4` | **19** / **18** | LEDC ch `6` / `7` (`2 kHz`, `10-bit`) | `inv=1`, `min=35%`, `max=78%` |
| **Brazo 2 GdL — Servo Base** | PWM | **23** | LEDC ch `8` (`50 Hz`, `14-bit`, LS timer) | `HOME=90°`, `EXT=90°`, `544–2400 µs` |
| **Brazo 2 GdL — Servo Codo** | PWM | **5** | LEDC ch `9` (`50 Hz`, `14-bit`, LS timer) | `HOME=25°`, `EXT=145°` *(reasignado el 1 dic)* |
| **IMU GY-511 (LSM303DLHC `0x1E`)** | `SDA` / `SCL` | **21** / **22** | I2C Hardware `400 kHz` (timeout `50 ms`) | **Alimentar `VCC` a `3.3V`** |
| **HC-SR04 #1 (Frontal 1)** | `TRIG1` / `ECHO1` | **4** / **34** | Interrupción `IRAM_ATTR` + FIFO mediana-5 | `GPIO 34` solo entrada + **divisor `5V→3.3V`** |
| **HC-SR04 #2 (Frontal 2)** | `TRIG2` / `ECHO2` | **2** / **35** | Interrupción `IRAM_ATTR` + FIFO mediana-5 | `GPIO 35` solo entrada + **divisor `5V→3.3V`** |
| **Luminosidad (LDR)** | Analógica | **13** | `ADC2_CH4` (`12-bit`, reporte `0–100%`) | Seguro mientras Wi-Fi/BT no estén activos |
| **Temperatura (KY-013 NTC)** | Analógica | **12** | `ADC2_CH5` (`12-bit`, reporte en `0.1 °C`) | **Pin strapping `MTDI`** (debe estar en `LOW` al arrancar) |

> [!WARNING]
> **Seguridad eléctrica crítica:**
> 1. Los GPIOs del ESP32 **no toleran `5V`**. Tanto `ECHO1` (`GPIO 34`) como `ECHO2` (`GPIO 35`) requieren divisor resistivo (`1 kΩ` serie + `2 kΩ` a GND ≈ `3.33V`).
> 2. Alimentar los **2× L298N Mini** y los **2× MG996R** (`5–6V`) desde batería/regulador externo con **GND común**; nunca desde los pines `3V3`/`VIN` del ESP32.
> 3. El pin `GPIO 12` (`MTDI`) define el voltaje de la flash al encender; si la red divisora del KY-013 lo lleva a `HIGH` durante el boot, el ESP32 puede fallar al iniciar.
> 4. En `hardware_calibration.ino` (versión de banco inicial), `RR` y `Arm Elbow` aún referencian pines de prototipo previos; para el robot final ensamblado usar siempre el pinout de **`rover_firmware.ino`**.

---

## 🧠 Arquitectura de Control en Tiempo Real (`rover_firmware.ino`)

### 1. Pipeline IMU GY-511 (`ImuSensor`)
- Lectura de magnetómetro 2D (`0x1E`) sincronizada por bandera **`DRDY`** (`SR_REG_M` bit 0) a `75 Hz` (~`13.3 ms`) con validación de overflow (`-4096`) y vector nulo.
- Filtro único **`median3`** sobre `(x, y)` (solo `13.3 ms` de latencia), compensación **hard-iron `(offX, offY)` + soft-iron `(scaleX, scaleY)`**, signo determinista `_cwSign` (`+1`/`-1`) y aritmética FPU (`atan2f`).
- Autocalibración de 360° no bloqueante (`I C`, estado `M_CAL_IMU`, cancelable con `ALTO`/`X`), extendida el 2 dic a `TURN_CAL_SPD = 80%` (`8.5–12.0 s`) para cubrir los 4 cuadrantes con la masa final del rover.

### 2. Sistema Dual PID + Persistencia NVS (`Preferences`)
Cada controlador posee su propio namespace en NVS (`"rover"`, `"imu"`, `"hdg"`, `"turn"`), permitiendo recalibrar en vivo sin reflashear:

| Controlador | Objetivo | Defaults en `rover_firmware.ino` (`HEAD`) | Perfil NVS Validado en Pista (2 dic) | Características Clave |
| :--- | :--- | :--- | :--- | :--- |
| **`TurnPid`** | Giros en sitio `GIROD` / `GIROI` / `G` | `Kp=2.10`, `Ki=0.55`, `Kd=0.18`, `tol=2.25°` | `Kp=2.10`, `Ki=0.55`, `Kd=0.18`, `tol=2.25°` | Derivada filtrada sobre medición (`α=0.20`), anti-windup `±25%`, salida `±85%`, ventana de asentamiento `250 ms`, freno activo `80 ms`. |
| **`HeadingHold`** | Estabilidad en línea recta (`ADELANTE`/`ATRAS`/`W` simétrico) | `Kp=10.747`, `Ki=49.898`, `Kd=7.381`, `tol=0.30°`, `u_max=60%` | `Kp=3.80`, `Ki=0.65`, `Kd=0.25`, `tol=0.80°` | Espera inicial `100 ms` tras arrancar, mezclador diferencial que preserva margen en saturación, desarmado automático en giros/evasión. |
| **Trim Motor (`"rover"`)** | Compensación de fricción y asimetría L/R | `min=35%` (4 ruedas), `max=100%` (L), `max=78%` (R) | `min=35%`, `FL/RL=100%`, `FR/RR=78%` | Zona muerta `|pct| < 5%`, freno activo L298N (`IN1=IN2=HIGH` por `80 ms`) antes de coast. |

### 3. Evasión Ultrasónica (`2× HC-SR04`)
- Captura de eco por interrupciones `IRAM_ATTR` + `gpio_get_level` + `portMUX_TYPE` y cola FIFO de mediana tamaño 5.
- Histéresis de obstáculo: dispara retroceso automático (`[EVENT] OBS`) cuando cualquier sensor baja de **`13.0 cm`** (`OBS_TRIG_MM = 130`) y libera (`[EVENT] CLR`) al superar **`17.0 cm`** (`OBS_CLEAR_MM = 170`).

---

## 📡 Protocolo UART (`115200 baud`, terminador `\n`)

### Opcodes de Producción (Raspberry Pi 5 ↔ ESP32)

| Opcode / Comando | Respuesta / Evento | Descripción |
| :--- | :--- | :--- |
| `W <l> <r>` | `[ACK] W <l> <r>` | Velocidades diferenciales izquierda/derecha (`-100..100 %`). Activa `HeadingHold` si `l == r`. |
| `G <ddeg>` | `[ACK] G` → `[EVENT] TD <ddeg>` | Giro en lazo cerrado con `TurnPid` en décimas de grado (`+` derecha, `-` izquierda). |
| `A <base> <codo>` | `[ACK] A <b> <e>` | Posiciona los servos del brazo (`0..180°`). |
| `X` *(o `ALTO`)* | `[ACK] X` | Paro de emergencia inmediato: freno activo `80 ms`, cancela giros/calibración y congela brazo. |
| `?` *(o `ESTADO`)* | `[STATUS] ...` (**11 campos**) | `l,r,base,elbow,imu_ok,yaw_ddeg,us1_mm,us2_mm,obs_state,temp_dC,ldr_dpct` |

### Comandos de Calibración e Instrumentación (`Serial Monitor` / `tools/tuner.py`)

| Comando | Función |
| :--- | :--- |
| `K` / `I` / `H` | Consulta calibración de motores/NVS, estado crudo/calibrado del GY-511 y estado de `HeadingHold`. |
| `I C` / `I <ox> <oy>` / `I P <+1\|-1>` | Ejecuta autocalibración 360° no bloqueante, fija offsets manuales o polaridad CW. |
| `P <0-3> <-100..100>` / `V <0-3> <0\|1>` | Prueba PWM crudo por rueda (`0=FL,1=RL,2=FR,3=RR`) o invierte polaridad. |
| `M <fl> <rl> <fr> <rr>` / `M <0-3> <min> <max>` | Ajusta `maxDutyPct` (trim L/R) o `minDutyPct`/`maxDutyPct` por rueda. `E` guarda en NVS (`E 0` restaura defaults). |
| `B <0\|1>` | Habilita/deshabilita freno activo L298N de `80 ms`. |
| `GET_PID` / `SAVE_PID` / `RESET_PID` | Consulta, persiste o restaura ambos lazos PID (`"turn"` y `"hdg"`) en NVS. |
| `SET_TURN <kp> <ki> <kd> [tol]` | Actualiza ganancias de `TurnPid` en RAM. |
| `SET_STRAIGHT <kp> <ki> <kd> [tol]` | Actualiza ganancias de `HeadingHold` en RAM. |
| `TEST_OL <l> <r> <ms>` | Ensayo en lazo abierto (`<= 4000 ms`) emitiendo `[CSV] ms,sp,yaw,err,out,l,r` a `75 Hz`. |
| `TEST_TURN <deg> <timeout_ms>` | Ensayo instrumentado de `TurnPid` (`<= 10000 ms`) con telemetría `[CSV]`. |
| `TEST_STRAIGHT <spd> <ms>` | Ensayo instrumentado de `HeadingHold` (`<= 12000 ms`) con telemetría `[CSV]`. |

---

## 🛠️ Compilación y Flasheo

### Con PlatformIO
```bash
cd "Entrega final/esp32/rover_firmware"
pio run --target upload
pio device monitor -b 115200
```

### Con `arduino-cli` (usado directamente desde la Raspberry Pi 5)
```bash
arduino-cli compile --fqbn esp32:esp32:esp32 "Entrega final/esp32/rover_firmware"
arduino-cli upload -p /dev/ttyUSB0 --fqbn esp32:esp32:esp32:UploadSpeed=115200 "Entrega final/esp32/rover_firmware"
```

Para pruebas de banco antes del ensamblaje final, compilar y subir [`hardware_calibration/hardware_calibration.ino`](hardware_calibration/hardware_calibration.ino) con el mismo comando cambiando la carpeta.
