# 🧪 Herramientas de Identificación, Sintonización PID y Pruebas — `Entrega final/tools`

[![Volver a Entrega final](https://img.shields.io/badge/⬅%20Entrega_final-README-152238?style=flat-square)](../README.md)
![FOPDT + SIMC](https://img.shields.io/badge/Identificaci%C3%B3n-FOPDT_%2B_SIMC-3776AB?style=flat-square)
![Logs](https://img.shields.io/badge/Logs_Reales-74_CSV_Experimentales-20C997?style=flat-square)

Suite de ingeniería de control y verificación automatizada del rover. Permite identificar la dinámica real del chasis sobre el terreno, calcular ganancias **Dual PID** mediante reglas analíticas **SIMC**, persistirlas en la memoria **NVS** del ESP32, archivar trazas experimentales y validar offline la navegación autónoma `A*` y las métricas de control.

---

## 📂 Contenido de la Carpeta

| Elemento | Descripción |
| :--- | :--- |
| **[`tuner.py`](tuner.py)** (`860` líneas) | CLI multiplataforma (Linux `/dev/ttyUSB0` / Windows `COMx`) para identificación de planta FOPDT, cálculo SIMC, ensayos cerrados `TurnPid` y `HeadingHold`, veredictos PASS/FAIL y guardado en NVS. |
| **[`test_tuner_metrics.py`](test_tuner_metrics.py)** (`121` líneas) | **6 pruebas unitarias offline** que validan la recuperación de parámetros `(K_ω, u_0, τ, L)` sobre trazas simuladas y los criterios de aprobación de giro y línea recta. |
| **[`test_autonomous_nav.py`](test_autonomous_nav.py)** (`442` líneas) | **9 pruebas unitarias y de integración loopback** (UDP + TCP + `AStarPlanner` + `AutonomousNavigator` + `UDPRoverServer` + `RoverControlClient`). |
| **`logs/`** (`74` archivos `.csv`) | Registro histórico completo de corridas experimentales sobre el rover físico: **28 trazas** de la primera sintonización (`28 nov 2026`) y **46 trazas** de la re-calibración y re-sintonización ante nueva masa (`2 dic 2026`). |

---

## ⚙️ Sintonizador Dual PID (`tuner.py`)

### Subcomandos Disponibles

```bash
cd "Entrega final/tools"

# Lectura segura sin mover motores (estado PID, calibración, trim, IMU)
python tuner.py --port /dev/ttyUSB0 info
python tuner.py --port /dev/ttyUSB0 get-pid

# 1. Identificación en lazo abierto (FOPDT + recomendación SIMC)
python tuner.py --port /dev/ttyUSB0 identify-turn --pwms 45,65,85 --dir R --duration 1400
python tuner.py --port /dev/ttyUSB0 identify-straight --speed 60 --diff 15 --duration 2000

# 2. Pruebas en lazo cerrado con registro automático en logs/
python tuner.py --port /dev/ttyUSB0 tune-turn --deg 90 --kp 2.10 --ki 0.55 --kd 0.18 --tol 2.25
python tuner.py --port /dev/ttyUSB0 tune-straight --speed 70 --duration 4000 --kp 3.80 --ki 0.65 --kd 0.25 --tol 0.80

# 3. Aplicar y persistir ganancias en NVS (o restaurar / paro de emergencia)
python tuner.py --port /dev/ttyUSB0 set-turn --kp 2.10 --ki 0.55 --kd 0.18 --tol 2.25 --save
python tuner.py --port /dev/ttyUSB0 set-straight --kp 3.80 --ki 0.65 --kd 0.25 --tol 0.80 --save
python tuner.py --port /dev/ttyUSB0 save-pid
python tuner.py --port /dev/ttyUSB0 reset-pid
python tuner.py --port /dev/ttyUSB0 stop
```

### Criterios de Aceptación Configurados

| Lazo | Criterios de Veredicto `PASS` |
| :--- | :--- |
| **`TurnPid` (Giro)** | Error estacionario `≤ max(2.0°, 3.0% del setpoint)`, sobreimpulso `M_p ≤ 15.0%`, tiempo de asentamiento objetivo `3.0–7.0 s` (o convergencia limpia sin oscilaciones). |
| **`HeadingHold` (Recta)** | Error estacionario `|e_ss| ≤ 3.0°`, pico máximo `≤ 6.0°`, sin eventos de obstáculo durante la corrida. |

---

## 📊 Resultados Experimentales Validados en Hardware Real (2 Dic 2026)

Tras incrementar la masa final del rover (cámaras, soporte y cableado), se identificó nuevamente la planta y se corrigieron tres no linealidades: recalibración 360° del GY-511 (`off=(254, 41)`), incremento de `minDutyPct` de `28% → 35%` (`u_0 = 0.00%`) y trim derecho `FR/RR maxDutyPct = 78%`.

### Modelos de Planta Identificados
- **Giro derecha (`45, 65, 85%`):** `u_0 = 0.00%`, `K_ω = 0.336 °/s/%`, `τ = 0.080 s`, `L = 0.020 s`
- **Giro izquierda (`45, 65, 85%`):** `u_0 = 0.00%`, `K_ω = 0.473 °/s/%`, `τ = 0.080 s`, `L = 0.020 s`
- **Línea recta (`60%`, con trim `maxR=78%`):** `ω_bias = +2.60 °/s`, ruido `σ = 0.28°`, `K_diff = 0.167 °/s/%`, `τ = 0.080 s`, `L = 0.020 s`

### Validación de Giro (`TurnPid`: `Kp=2.10, Ki=0.55, Kd=0.18, tol=2.25°`)

| Ensayo | Veredicto | Ángulo Final | Error (`e_ss`) | Sobreimpulso (`M_p`) | Tiempo (`t_s`) | Oscilaciones | Archivo Log |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| `+45°` | **PASS** | `44.14°` | `+0.86°` (`1.91%`) | `0.00%` | `1.51 s` | `0` | [`20261202_042716_tune_turn__45.csv`](logs/20261202_042716_tune_turn__45.csv) |
| `-180°` | **PASS** | `179.11°` | `+0.89°` (`0.49%`) | `0.00%` | `4.24 s` | `0` | [`20261202_042728_tune_turn_-180.csv`](logs/20261202_042728_tune_turn_-180.csv) |
| **`+90°` (trim 78)** | **PASS** | `89.56°` | **`+0.44°` (`0.49%`)** | `0.00%` | `2.62 s` | `0` | [`20261202_044119_tune_turn__90.csv`](logs/20261202_044119_tune_turn__90.csv) |
| **`-90°` (trim 78)** | **PASS** | `88.90°` | **`+1.10°` (`1.22%`)** | `0.00%` | `2.65 s` | `0` | [`20261202_044129_tune_turn_-90.csv`](logs/20261202_044129_tune_turn_-90.csv) |

### Validación de Línea Recta (`HeadingHold`: `Kp=3.80, Ki=0.65, Kd=0.25, tol=0.80°`, trim `78%`)

| Velocidad (3.5 s) | Veredicto | Error Final (`e_ss`) | RMS / Medio | Pico Máximo | Oscilaciones | Archivo Log |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| `-60%` | **PASS** | `-1.87°` | `1.47°` / `-1.16°` | `2.78°` | `0` | [`20261202_044022_tune_straight_-60.csv`](logs/20261202_044022_tune_straight_-60.csv) |
| `+60%` | **PASS** | `+1.12°` | **`0.86°`** / `+0.27°` | `2.38°` | `1` | [`20261202_044033_tune_straight__60.csv`](logs/20261202_044033_tune_straight__60.csv) |
| `-70%` | **PASS** | `-2.15°` | `1.77°` / `-1.54°` | `2.98°` | `0` | [`20261202_044058_tune_straight_-70.csv`](logs/20261202_044058_tune_straight_-70.csv) |
| `+70%` | **PASS** | `+1.74°` | **`1.00°`** / `+0.72°` | `2.58°` | `3` | [`20261202_044109_tune_straight__70.csv`](logs/20261202_044109_tune_straight__70.csv) |

---

## ✅ Ejecución de Suites de Pruebas

Desde la raíz del repositorio:

```bash
# Pruebas offline de identificación FOPDT y métricas Dual PID (6/6 OK)
python -m unittest "Entrega final/tools/test_tuner_metrics.py" -v

# Pruebas de planificador A*, geometría ArUco e integración loopback UDP+TCP (9 pruebas)
python -m unittest "Entrega final/tools/test_autonomous_nav.py" -v
```

> [!NOTE]
> En `HEAD` (`ae40e4d`), `test_tuner_metrics.py` pasa **6/6 OK** (`0.004 s`). En `test_autonomous_nav.py` pasan **8/9 pruebas**: únicamente `test_camera_rotation_conversion_and_turn_direction` espera el límite previo `<= 55%` PWM, dado que en el commit final `ae40e4d` se ajustó el giro en sitio de `navigation.py` a `60–75%` PWM para vencer la fricción real de pista.
