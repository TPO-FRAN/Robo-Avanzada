import base64
import json
import socket
from queue import Empty, Queue
from threading import Event, Thread

import cv2
import cv2.aruco as aruco
import numpy as np


CLIENT_LAPTOP_IP = "127.0.0.1"  # IP de la laptop cliente
PORT = 6000
RESOLUCION_CALIBRADA = (640, 480)
RESOLUCION_PREFERIDA = (800, 600)
# Escalas en metros por píxel, normalizadas a 640 x 480.
# Medidas con desplazamientos de 20 cm en X y en Y.
ESCALA_X_M_PX = 0.002047619
ESCALA_Y_M_PX = 0.002
ORIGEN_X_M = 0.100
ORIGEN_Y_M = 0.100
MARGEN_ENCUADRE_M = 0.100
VENTANA = "Camara ArUco"


def transmitir_video(pendientes, detener):
    direccion = (CLIENT_LAPTOP_IP, PORT)
    sock = None
    print(f"Conectando a la laptop cliente en {CLIENT_LAPTOP_IP}:{PORT}...")
    try:
        while not detener.is_set():
            if sock is None:
                try:
                    sock = socket.create_connection(direccion, timeout=1.0)
                except OSError:
                    detener.wait(2)
                    continue
                print("Conectado a la laptop cliente.")

            try:
                frame, pose_data = pendientes.get(timeout=0.1)
            except Empty:
                continue

            mensaje = preparar_mensaje(frame, pose_data)
            if mensaje is None or detener.is_set():
                continue
            try:
                sock.sendall(mensaje)
            except OSError as error:
                print(f"[TCP] Se perdió la conexión con el cliente: {error}")
                sock.close()
                sock = None
    finally:
        if sock is not None:
            sock.close()


def detectar_pose(frame, detector):
    h, w = frame.shape[:2]
    resolucion_con_escala = (w, h) in (RESOLUCION_CALIBRADA, RESOLUCION_PREFERIDA)
    factor_resolucion = RESOLUCION_CALIBRADA[0] / w
    escala_x = ESCALA_X_M_PX * factor_resolucion
    escala_y = ESCALA_Y_M_PX * factor_resolucion
    corners, ids, _ = detector.detectMarkers(frame)

    pose_data = {
        "x": 0.0, "y": 0.0, "rotacion": 0.0,
        "detected": False, "dentro_zona": False,
        "aruco_visible": False,
    }
    if resolucion_con_escala:
        # Cada eje convierte el mismo margen físico a su propio número de píxeles.
        izquierda = round(MARGEN_ENCUADRE_M / escala_x)
        derecha = round(w - MARGEN_ENCUADRE_M / escala_x)
        arriba = round(MARGEN_ENCUADRE_M / escala_y)
        abajo = round(h - MARGEN_ENCUADRE_M / escala_y)
        cv2.rectangle(frame, (izquierda, arriba), (derecha, abajo), (0, 215, 255), 2)
        x_min = round(izquierda * escala_x - ORIGEN_X_M, 3) + 0.0
        x_max = round(derecha * escala_x - ORIGEN_X_M, 3) + 0.0
        y_min = round((h - abajo) * escala_y - ORIGEN_Y_M, 3) + 0.0
        y_max = round((h - arriba) * escala_y - ORIGEN_Y_M, 3) + 0.0
        pose_data["zona_m"] = [x_min, y_min, x_max, y_max]

    if ids is not None and ids.size > 0 and len(corners) > 0:
        aruco.drawDetectedMarkers(frame, corners, ids)
        pts = corners[0][0]
        cx, cy = map(float, pts.mean(axis=0))
        cv2.circle(frame, (round(cx), round(cy)), 5, (0, 0, 255), -1)

        if resolucion_con_escala:
            x_m = cx * escala_x - ORIGEN_X_M
            y_m = (h - cy) * escala_y - ORIGEN_Y_M
            dx, dy = pts[1] - pts[0]
            angulo_deg = float(np.degrees(np.arctan2(dy, dx)))
            x_r = round(x_m, 3) + 0.0
            y_r = round(y_m, 3) + 0.0
            dentro = x_min <= x_r <= x_max and y_min <= y_r <= y_max

            pose_data = {
                "x": x_r,
                "y": y_r,
                "rotacion": round(angulo_deg, 1),
                "detected": True,
                "aruco_visible": True,
                "dentro_zona": dentro,
                "zona_m": [x_min, y_min, x_max, y_max],
            }

    if resolucion_con_escala:
        origen_x = round(ORIGEN_X_M / escala_x)
        origen_y = round(h - ORIGEN_Y_M / escala_y)
        cv2.line(frame, (origen_x, origen_y), (origen_x + 80, origen_y), (0, 255, 0), 3)
        cv2.line(frame, (origen_x, origen_y), (origen_x, origen_y - 80), (0, 0, 255), 3)
    return pose_data


def preparar_mensaje(frame, pose_data):
    ok, buffer_img = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 60])
    if not ok:
        return None

    pose_control = {
        "x": float(pose_data.get("x", 0.0)),
        "y": float(pose_data.get("y", 0.0)),
        "rotacion": float(pose_data.get("rotacion", 0.0)),
        "detected": False,
    }
    if "zona_m" in pose_data:
        aruco_visible = bool(pose_data.get("aruco_visible", pose_data.get("detected", False)))
        dentro_zona = bool(pose_data.get("dentro_zona", False))
        pose_control["detected"] = aruco_visible and dentro_zona
        pose_control["aruco_visible"] = aruco_visible
        pose_control["dentro_zona"] = dentro_zona
        pose_control["zona_m"] = list(pose_data["zona_m"])
    payload = {
        "image": base64.b64encode(buffer_img).decode("ascii"),
        "pose": pose_control,
    }
    return (json.dumps(payload) + "\n").encode("utf-8")


def abrir_camara():
    preferida = cv2.VideoCapture()
    try:
        if preferida.open(1, cv2.CAP_DSHOW):
            ancho, alto = RESOLUCION_PREFERIDA
            preferida.set(cv2.CAP_PROP_FRAME_WIDTH, ancho)
            preferida.set(cv2.CAP_PROP_FRAME_HEIGHT, alto)
            for _ in range(3):
                ok, frame = preferida.read()
                if ok and frame is not None and frame.shape[:2] == (alto, ancho):
                    print("Cámara abierta en el índice 1 con DirectShow.")
                    return preferida
    except cv2.error:
        pass
    preferida.release()

    print("[CÁMARA] 800 x 600 no disponible con DirectShow. Probando la captura predeterminada.")
    for indice in (1, 0):
        cap = cv2.VideoCapture(indice)
        if cap.isOpened():
            print(f"Cámara abierta en el índice {indice}.")
            return cap
        cap.release()
    return None


def ajustar_vista(frame, ancho, alto):
    """Ajusta la vista al área de la ventana, con el cuadro completo y sin ampliarlo."""
    if ancho <= 0 or alto <= 0:
        return frame

    alto_captura, ancho_captura = frame.shape[:2]
    escala = min(1.0, ancho / ancho_captura, alto / alto_captura)
    if escala < 1.0:
        tamano = (
            max(1, round(ancho_captura * escala)),
            max(1, round(alto_captura * escala)),
        )
        frame = cv2.resize(frame, tamano, interpolation=cv2.INTER_AREA)

    margen_x = ancho - frame.shape[1]
    margen_y = alto - frame.shape[0]
    if margen_x == 0 and margen_y == 0:
        return frame

    return cv2.copyMakeBorder(
        frame, margen_y // 2, (margen_y + 1) // 2,
        margen_x // 2, (margen_x + 1) // 2,
        cv2.BORDER_CONSTANT, value=(0, 0, 0),
    )


def main():
    cap = abrir_camara()
    if cap is None:
        print("[ERROR] No se pudo abrir la cámara en los índices 1 y 0.")
        return

    pendientes = Queue(maxsize=1)
    detener = Event()
    transmisor = Thread(target=transmitir_video, args=(pendientes, detener))
    error_lectura = False
    resolucion_captura = None

    try:
        diccionario = aruco.getPredefinedDictionary(aruco.DICT_6X6_50)
        detector = aruco.ArucoDetector(diccionario, aruco.DetectorParameters())
        cv2.namedWindow(VENTANA, cv2.WINDOW_NORMAL)
        transmisor.start()

        while True:
            ret, frame = cap.read()
            cuadro_valido = ret and frame is not None and frame.size > 0
            if cuadro_valido:
                error_lectura = False
                alto_captura, ancho_captura = frame.shape[:2]
                if resolucion_captura is None:
                    escala = min(1.0, 960 / ancho_captura, 720 / alto_captura)
                    cv2.resizeWindow(
                        VENTANA, max(1, round(ancho_captura * escala)),
                        max(1, round(alto_captura * escala)),
                    )
                if resolucion_captura != (ancho_captura, alto_captura):
                    resolucion_captura = (ancho_captura, alto_captura)
                    print(f"[CÁMARA] Resolución de captura: {ancho_captura} x {alto_captura} px")
                    if resolucion_captura not in (RESOLUCION_CALIBRADA, RESOLUCION_PREFERIDA):
                        print("[CÁMARA] Resolución sin escala configurada. Solo se muestra el video.")

                pose_data = detectar_pose(frame, detector)
                vista = frame.copy()
                # Conservar solo el cuadro más reciente para la transmisión.
                try:
                    pendientes.get_nowait()
                except Empty:
                    pass
                pendientes.put_nowait((frame, pose_data))

                if resolucion_captura not in (RESOLUCION_CALIBRADA, RESOLUCION_PREFERIDA):
                    estado = "Resolucion sin escala para navegacion"
                    color = (0, 0, 220)
                elif pose_data["detected"]:
                    en_zona = pose_data["dentro_zona"]
                    estado = "ArUco detectado" if en_zona else "Fuera del recuadro"
                    estado = (
                        f"{estado}  X: {pose_data['x']:.3f} m  "
                        f"Y: {pose_data['y']:.3f} m"
                    )
                    color = (0, 160, 0) if en_zona else (0, 0, 220)
                else:
                    estado = "Buscando ArUco..."
                    color = (0, 0, 220)
                cv2.putText(vista, estado, (15, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.75, color, 2)
                _, _, ancho_vista, alto_vista = cv2.getWindowImageRect(VENTANA)
                cv2.imshow(VENTANA, ajustar_vista(vista, ancho_vista, alto_vista))
            elif not error_lectura:
                print("[CÁMARA] Falló la lectura de un cuadro. Reintentando...")
                error_lectura = True

            tecla = cv2.waitKey(1 if cuadro_valido else 50) & 0xFF
            if tecla in (27, ord("q"), ord("Q")):
                break
            if cv2.getWindowProperty(VENTANA, cv2.WND_PROP_VISIBLE) < 1:
                break
    finally:
        cap.release()
        detener.set()
        if transmisor.ident is not None:
            transmisor.join()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("Transmisión detenida.")
