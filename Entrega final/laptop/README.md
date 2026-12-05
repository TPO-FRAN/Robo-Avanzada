# 💻 Estación de Control, HMI 2×2 y Cámara Aérea ArUco — `Entrega final/laptop`

[![Volver a Entrega final](https://img.shields.io/badge/⬅%20Entrega_final-README-152238?style=flat-square)](../README.md)
![HMI](https://img.shields.io/badge/Interfaz-Tkinter_2×2_Dark_UI-3776AB?style=flat-square)
![ArUco](https://img.shields.io/badge/Localizaci%C3%B3n-ArUco_DICT__6X6__50_ID_42-5C3EE8?style=flat-square&logo=opencv&logoColor=white)
![Muestras](https://img.shields.io/badge/Muestras_Reales-10_Capturas_%2B_CSV_25_Cols-20C997?style=flat-square)

Estación de operación del rover ejecutada en la laptop. Reúne la **HMI gráfica 2×2** con doble cámara en vivo y luz indicadora de detección, el **cliente CLI de doble terminal**, la **sincronización automática de evidencias** hacia `muestras/` y el **nodo de cámara aérea ArUco** para navegación autónoma `A*`.

---

## 📂 Componentes de la Estación

| Archivo / Carpeta | Líneas | Rol en el Sistema |
| :--- | :---: | :--- |
| **[`main.py`](main.py)** | `756` | **HMI Unificada 2×2** en Tkinter (tema oscuro `#0B1220`). Muestra ambos feeds HTTP sin abrir cámaras en la laptop, LED indicador ("flag") de detección en el encabezado y las dos terminales UDP integradas de forma *thread-safe*. |
| **[`client.py`](client.py)** | `506` | **Cliente UDP CLI** de doble terminal (`--monitor` en puerto efímero local con handshake `__MONITOR_READY__`). Gestiona modos `MANU` y `AUTO` (hasta 3 waypoints), comandos del brazo, visión y sincronización automática. |
| **[`sample_sync.py`](sample_sync.py)** | `204` | **Sincronizador incremental HTTP** que consulta `/capturas` en la Raspberry Pi (`:8080`), descarga cada fotografía `<Objeto>_<timestamp>.jpg` y registra las 25 columnas en `muestras/muestras.csv` sin duplicados. |
| **[`CamaraBueno.py`](CamaraBueno.py)** | `259` | **Cliente 2 — Cámara Aérea ArUco (`DICT_6X6_50`, ID=42)**. Calibra posición `(x, y)` en metros y orientación `rotacion`, dibuja el encuadre de margen (`0.10 m`) y transmite pose JSON continua por **TCP `6000`**. |
| **[`muestras/`](muestras/muestras.csv)** | `10` imgs + CSV | Carpeta local donde se consolidan las evidencias sincronizadas desde el rover (`muestras.csv` + 10 fotografías reales capturadas el 2 dic 2026). |

---

## 🖥️ Diseño de la HMI Unificada 2×2 (`main.py`)

```text
┌──────────────────────────────────────────────────────────────────────────────┐
│  ROBO-AVANZADA HMI   │  ● FIGURA: Cuadrado [CENTRADA]   │  IP 172.32.227.240 │
├──────────────────────────────────────┬───────────────────────────────────────┤
│  CÁMARA FIJA · UGREEN                │  CÁMARA MÓVIL · BRAZO / VISIÓN        │
│  GET /fija.jpg (orientación 180°)    │  GET /movil.jpg + overlay vision_hu   │
│                                      │  Telemetría en vivo (clase, score)    │
├──────────────────────────────────────┼───────────────────────────────────────┤
│  TERMINAL DE COMANDOS · CLIENTE      │  TERMINAL DE RESPUESTAS · RASPBERRY   │
│  ROVER > ADELANTE 50    [ENVIAR ↵]   │  [14:42:35] ➔ Estado Rover -> ...     │
│  Historial + ayuda rápida            │  Push asíncrono (TD, OBS, AUTO, VIS)  │
└──────────────────────────────────────┴───────────────────────────────────────┘
```

### Estados del Indicador LED ("Flag") en Encabezado *(actualizado cada `0.5 s` desde `/estado`)*

| Color LED | Condición | Mensaje en HMI |
| :---: | :--- | :--- |
| 🟢 **Verde** (`#20C997`) | Figura confirmada por `TemporalTracker` | `FIGURA: <Cuadrado \| Triangulo \| Irregular 1 \| Irregular 2> [CENTRADA]` |
| 🟡 **Ámbar** (`#F1C57B`) | Contorno naranja presente aún en votación/clasificación | `OBJETO NARANJA (CLASIFICANDO...)` |
| ⚪ **Gris** (`#A7BAD1`) | Conexión HTTP activa sin marcador naranja en cuadro | `SIN FIGURA DETECTADA` |
| 🔴 **Rojo** (`#E04F5F`) | Pérdida de enlace con `http://<ip>:8080/estado` | `DETECCIÓN: SIN CONEXIÓN` |

---

## 📸 Muestras Reales Sincronizadas (`muestras/muestras.csv`)

El 2 de diciembre de 2026 se capturaron y sincronizaron **10 muestras reales** directamente desde el rover (incluyendo `Triangulo`, `Irregular 1`, `Cuadrado` y `Sin identificar`), registrando **25 columnas** por captura con telemetría real de todos los sensores:

- **Identificación y visión:** `capture_id`, `timestamp`, `figura`, `clase_interna`, `score`, `runner_up`, `centroide_x`, `centroide_y`, `area_px2`, `hu_1..hu_7`, `estado_ajuste`, `imagen_path`.
- **Telemetría física del rover:** `imu_yaw_deg`, `ultrasonico_1_cm`, `ultrasonico_2_cm`, `temperatura_c` (`33.6–34.5 °C`), `ldr_pct` (`70.4–72.6 %`), `brazo_base_deg`, `brazo_codo_deg`.

---

## ▶️ Instalación y Ejecución

### Dependencias en Laptop
```bash
python -m pip install pillow opencv-contrib-python numpy
```

### 1. Lanzar la HMI 2×2 *(Recomendado)*
```bash
cd "Entrega final/laptop"
python main.py --ip 172.32.227.240 --port 2222 --http-port 8080
```
*(Usa `--camera-host <ip>` si el servidor HTTP corre en una IP distinta al servidor UDP.)*

### 2. Lanzar el Cliente CLI de Doble Terminal *(Alternativa ligera)*
```bash
cd "Entrega final/laptop"
python client.py --ip 172.32.227.240 --port 2222 --http-port 8080
# Para ejecutar en una sola consola sin abrir ventana monitor:
python client.py --ip 172.32.227.240 --no-spawn
```

### 3. Lanzar la Cámara Aérea ArUco (`CamaraBueno.py`) *(para modo `AUTO`)*
1. Editar `CLIENT_LAPTOP_IP` en [`CamaraBueno.py`](CamaraBueno.py) con la IP de la Raspberry Pi 5 (puerto `6000`).
2. Ejecutar:
```bash
cd "Entrega final/laptop"
python CamaraBueno.py
```
- **Calibración métrica integrada:** `ESCALA_X_M_PX = 0.002047619`, `ESCALA_Y_M_PX = 0.002` normalizados a `640×480` (compatible también con `800×600`), margen de encuadre `0.10 m`.
