Se documenta la integracion del sistema de vision independiente desarrollado para Robo-Avanzada, destinado al reconocimiento de marcadores geometricos de color naranja fluorescente mediante la camara movil del brazo.

**Funcionalidades implementadas:**
- Segmentacion HSV para identificar marcadores naranjas.
- Deteccion de contornos y calculo de centroide y area.
- Extraccion de los siete momentos de Hu.
- Clasificacion mediante un perceptron de ocho entradas (7 Hu + area).
- Ajuste visual de dos servomotores para centrar el marcador.
- Captura de fotografias y registro CSV con clasificacion, caracteristicas geometricas, orientacion del GY-511 y lecturas de dos ultrasonicos.
- Herramientas de recoleccion de dataset, entrenamiento, calibracion y pruebas.
- Preparacion de una MLP para una etapa futura.

**Requisitos para utilizar el sistema:**

1. Contar con Raspberry Pi, ESP32, camara movil, brazo de dos servos y sensores conectados.
2. Instalar las dependencias indicadas en vision_system/requirements_vision.txt.
3. Identificar la camara movil con `python -m vision_system.test_camera --list`.
4. Configurar esa camara en vision_system/config.json, sin modificar la camara fija de navegacion.
5. Ajustar los parametros HSV a las condiciones reales de iluminacion.
6. Recolectar fotografias etiquetadas de cada figura en diferentes sesiones.
7. Generar el dataset y entrenar el perceptron mediante los scripts de training/.
8. Calibrar la relacion entre movimiento de los servos y desplazamiento del centroide antes de habilitar AJUSTAR automatico.
9. Detener el programa de navegacion autonoma antes de iniciar el modo vision.
10. Iniciar el servidor desde Entrega final/raspberry con `python -m vision_system.run_vision --port 2223`.
11. Conectar el cliente original desde la laptop utilizando la IP de la Raspberry y el puerto 2223.
12. Utilizar AJUSTAR para centrar el marcador, esperar LISTO y ejecutar CAPTURAR para guardar la imagen y sus datos.

**Compatibilidad y seguridad:**

El sistema de vision funciona independientemente mediante UDP 2223. No se modifican main.py, server.py, control.py, laptop/client.py ni el firmware del ESP32. La camara fija de navegacion autonoma permanece intacta.

Se validaron siete pruebas automaticas offline y se corrigio el formato de las rutas del CSV para Windows y Linux.

**Pendiente de validacion:** entrenamiento con fotografias reales, calibracion fisica de servos y pruebas completas sobre el terreno. El ajuste automatico permanece deshabilitado hasta completar la calibracion.
