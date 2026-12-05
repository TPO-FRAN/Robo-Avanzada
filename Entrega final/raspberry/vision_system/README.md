# Sistema de visión manual del Rover — UDEM Rover Challenge

> [!NOTE]
> **Estado en la integración final (2 dic 2026):** Este módulo conserva la implementación alternativa basada en perceptrón y servidor independiente (`UDP :2223`) con generador de dataset sintético. El motor de visión **activo por defecto** en `raspberry/main.py` y la HMI 2×2 es **[`vision_hu/`](../vision_hu/README.md)** (momentos de Hu + geometría + plantillas + telemetría `[STATUS]` de 11 campos con temperatura y LDR reales).

Este módulo **no es el programa de navegación autónoma**. El rover se conduce manualmente desde la laptop hasta el marcador. Solo la **cámara móvil del brazo** detecta, clasifica y permite centrar un marcador naranja fluorescente para la fotografía y el CSV.

## Arquitectura y límites

- **Conducción del rover:** manual.
- **Cámara fija y navegación autónoma:** completamente intactas.
- **Cámara móvil:** segmentación HSV, contorno, centroide y área.
- **Clasificador:** perceptrón con exactamente **8 entradas: 7 momentos de Hu + área (px²)**.
- **Brazo:** dos servos controlados por Jacobiano visual 2×2. **Deshabilitado hasta su calibración física**, por seguridad.
- **MLP de pose:** estructura disponible para desarrollo posterior, no activada automáticamente.
- **Sensores durante CAPTURAR:** IMU GY-511 y dos ultrasonidos, obtenidos por la UART actual del ESP32.
- **Temperatura (KY-013) y luminosidad LDR:** columnas creadas, **sin lecturas reales en el firmware final actual**; se guardan vacías en lugar de inventar números.
- **Transporte:** UDP 2223 para este servidor independiente, UART 115200 existente; **no ejecutar a la vez con `raspberry/main.py`** (compartirían el mismo puerto serial).

## Estructura relevante

```text
Entrega final/
├── laptop/client.py                      (existente, sin cambios)
├── esp32/rover_firmware/                 (intacto)
└── raspberry/
    ├── main.py, server.py, control.py    (intactos)
    └── vision_system/
        ├── config.json
        ├── run_vision.py
        ├── camera_mobile.py, segmentation.py, features.py, tracking.py
        ├── classifier.py, servo_adjust.py, manager.py, hardware_adapter.py
        ├── capture.py, csv_logger.py, pose_mlp.py
        ├── training/
        │   ├── augment_dataset.py
        │   ├── collect_dataset.py
        │   ├── train_perceptron.py
        │   ├── registro_calibracion.py, calibrate_jacobian.py, train_pose_mlp.py
        ├── dataset/fuentes/             (4 imágenes originales)
        ├── dataset/originales/          (se genera; excluido de Git)
        ├── dataset/etiquetas.csv        (se genera; excluido de Git)
        ├── models/perceptron.joblib     (se genera; excluido de Git)
        ├── capturas/                    (se genera; excluido de Git)
        └── resultados.csv              (se genera; excluido de Git)
```

## 1. Preparar entorno y entrenar el perceptrón

Desde **`Entrega final/raspberry/`** (en PC o Raspberry con Python y dependencias instaladas):

```bash
python -m pip install -r vision_system/requirements_pycharm.txt
python -m unittest discover -s vision_system/tests -v
python -m vision_system.training.augment_dataset --n 120 --seed 2026
python -m vision_system.training.collect_dataset
python -m vision_system.training.train_perceptron --allow-synthetic
```

Las clases son **`jengibre`, `semicirculo`, `cuadrado`, `triangulo`**. El generador usa exactamente una referencia por clase y crea **480 fotografías sintéticas** a 640×480, con variaciones de rotación, escala, perspectiva, posición, fondo e iluminación. Genera además un manifiesto `dataset/origen_sintetico.json`.

La opción `--allow-synthetic` permite entrenar a pesar de no haber dos sesiones reales independientes. La métrica mostrada corresponde a **los mismos datos usados para entrenar**, **no es una validación de precisión en el terreno**. En condiciones reales puede haber errores por reflectancia, distancia, perspectiva y variaciones de exposición. Si se reúnen sesiones reales independientes, ejecutar el entrenador sin `--allow-synthetic` para validación por sesiones.

**No se incluye un `.joblib` entrenado en GitHub** porque puede ser incompatible entre versiones de Python/scikit-learn. Se debe generar en el equipo de ejecución y conservarlo en `vision_system/models/`.

## 2. Verificar visión sin mover el brazo

```bash
python -m vision_system.test_vision --image vision_system/dataset/originales/triangulo/synt_0000.jpg --save-preview
python -m vision_system.test_camera --list
```

La primera prueba no abre cámaras ni motores. Para las siguientes pruebas, identificar físicamente la **cámara móvil**, nunca seleccionar automáticamente un dispositivo que pudiera ser la cámara fija. Configurar el tipo y dispositivo en `vision_system/config.json`, cuyo valor inicial `camera.type="unset"` bloquea aperturas accidentales.

Ajustar HSV con la imagen real y los parámetros disponibles de `hsv_tuner.py`. Para capturar datos desde la cámara móvil se dispone de `dataset_capture.py`.

## 3. Calibrar el brazo antes de AJUSTAR

`config.json` mantiene `adjust.enabled=false` y `jacobian_px_per_degree=null` de fábrica. Antes de habilitar el movimiento visual:

1. Verificar montaje, límites físicos seguros y sentido de giro de ambos servos.
2. Usar `python -m vision_system.training.registro_calibracion` **sin otros procesos usando UART** para medir movimientos manuales de servo frente a cambios del centroide.
3. Calcular Jacobiano con `python -m vision_system.training.calibrate_jacobian vision_system/dataset/calibracion_brazo.csv`.
4. Revisar el Jacobiano y los límites por observación real. Solo entonces establecer `adjust.enabled=true` y registrar la matriz medida.
5. Probar primero con pasos de servo pequeños, posibilidad de parada `ALTO` y ruedas detenidas.

**Ningún archivo de firmware ESP32, navegación autónoma o cámara fija fue modificado.**

## 4. Ejecutar visión MANUAL en el rover

Detener el programa original de navegación (también el servidor autónomo) porque la Raspberry solo puede compartir la UART con **un controlador a la vez**. Desde `Entrega final/raspberry/`:

```bash
python -m vision_system.run_vision --port 2223
```

Conectar la terminal existente de la laptop a la IP de Raspberry, **puerto 2223**, siguiendo los argumentos que muestre `python "Entrega final/laptop/client.py" --help`.

Secuencia operativa (si cámara configurada, modelo disponible, sensores conectados y brazo calibrado):

```text
Operador mueve manualmente el rover y lo detiene frente a la figura
AJUSTAR
[VISION] LISTO
CAPTURAR
[VISION] CAPTURA_GUARDADA
```

Comandos del módulo: `AJUSTAR`, `CAPTURAR`, `CANCELAR`, `VISION_ESTADO`. La orden `CANCELAR` solicita el paro `ALTO` existente, que también detiene la tracción. `CAPTURAR` requiere `LISTO`, modelo entrenado y telemetría válida (IMU + ambos ultrasonidos). El sistema nunca debe mover las ruedas de manera autónoma para buscar un marcador.

## 5. Formato del CSV de captura (21 columnas)

`capture_id,timestamp,figura,clasificacion_score,centroide_x,centroide_y,area_px2,hu_1,hu_2,hu_3,hu_4,hu_5,hu_6,hu_7,imu_yaw_deg,ultrasonico_1_cm,ultrasonico_2_cm,temperatura_c,ldr_pct,estado_ajuste,imagen_path`

- `temperatura_c` y `ldr_pct` **siempre vacíos con el firmware actual**, porque el comando `[STATUS]` transmite solo 9 campos y no incluye esos sensores.
- Se conservan las 19 columnas previamente acordadas y se agregan las 2 anteriores.
- `imagen_path` es relativa, por ejemplo `capturas/CAP_...jpg`.
- **Si ya tienes un `resultados.csv` antiguo de 19 columnas, respáldalo y renómbralo**; el código bloquea añadir filas de 21 columnas a un archivo antiguo para evitar datos corruptos.
- Para obtener temperatura y LDR reales será necesario un cambio **posterior y explícitamente autorizado** al firmware; este cambio no forma parte de esta entrega.

## 6. Validación realizada y pendiente

Se ejecutan pruebas unitarias offline de visión, servo numérico, seguridad UART, CSV y datasets. Aun con tests exitosos, todavía quedan pendientes **validación en la cámara móvil real, precisión en exterior, calibración Jacobiana en el brazo, conexión real de sensores y prueba integrada en el rover**. No presentar el modelo sintético como garantizado.
