"""Sincronizador de muestras (imagen <Objeto>_<timestamp>.jpg + muestras.csv) hacia laptop/muestras/."""
from __future__ import annotations

import csv
import json
import os
from pathlib import Path
import threading
from urllib.parse import quote
from urllib.request import ProxyHandler, Request, build_opener

MUESTRAS_DIR = Path(__file__).resolve().parent / "muestras"
DEFAULT_CSV_NAME = "muestras.csv"

COLUMNS = [
    "capture_id",
    "timestamp",
    "figura",
    "clase_interna",
    "score",
    "runner_up",
    "centroide_x",
    "centroide_y",
    "area_px2",
    "hu_1",
    "hu_2",
    "hu_3",
    "hu_4",
    "hu_5",
    "hu_6",
    "hu_7",
    "imu_yaw_deg",
    "ultrasonico_1_cm",
    "ultrasonico_2_cm",
    "temperatura_c",
    "ldr_pct",
    "brazo_base_deg",
    "brazo_codo_deg",
    "estado_ajuste",
    "imagen_path",
]


class LaptopSampleSync:
    """Descarga capturas nuevas desde GET /capturas del servidor HTTP de la Raspberry Pi."""

    def __init__(
        self,
        http_host: str,
        http_port: int = 8080,
        *,
        muestras_dir: Path | str = MUESTRAS_DIR,
        csv_name: str = DEFAULT_CSV_NAME,
        on_saved=None,
        poll_interval_s: float = 3.0,
    ):
        self.http_host = str(http_host)
        self.http_port = int(http_port)
        self.muestras_dir = Path(muestras_dir)
        self.muestras_dir.mkdir(parents=True, exist_ok=True)
        self.csv_path = self.muestras_dir / csv_name
        self.on_saved = on_saved
        self.poll_interval_s = max(0.2, float(poll_interval_s))

        self._sync_lock = threading.Lock()
        self._stop = threading.Event()
        self._wakeup = threading.Event()
        self._thread: threading.Thread | None = None
        self._synced_ids: set[str] = self._load_existing_ids()

    def _load_existing_ids(self) -> set[str]:
        ids: set[str] = set()
        if not self.csv_path.is_file():
            return ids
        try:
            with self.csv_path.open("r", newline="", encoding="utf-8") as handle:
                reader = csv.DictReader(handle)
                for row in reader:
                    cid = (row.get("capture_id") or "").strip()
                    if cid:
                        ids.add(cid)
        except Exception:
            pass
        return ids

    def _append_csv_row(self, row: dict) -> None:
        self.csv_path.parent.mkdir(parents=True, exist_ok=True)
        if self.csv_path.exists() and self.csv_path.stat().st_size > 0:
            with self.csv_path.open("r", newline="", encoding="utf-8") as existing:
                header = next(csv.reader(existing), [])
            if header != COLUMNS:
                raise ValueError(
                    f"Encabezados de {self.csv_path.name} incompatibles (se esperaban {len(COLUMNS)} columnas)."
                )
        with self.csv_path.open("a+", newline="", encoding="utf-8") as handle:
            handle.seek(0, 2)
            needs_header = handle.tell() == 0
            writer = csv.DictWriter(handle, fieldnames=COLUMNS)
            if needs_header:
                writer.writeheader()
            writer.writerow(row)
            handle.flush()
            os.fsync(handle.fileno())

    def sync_once(self, timeout: float = 2.5) -> list[tuple[Path, dict]]:
        if self._stop.is_set() or not self.http_host or self.http_port <= 0:
            return []

        base_url = f"http://{self.http_host}:{self.http_port}"
        opener = build_opener(ProxyHandler({}))

        try:
            req = Request(f"{base_url}/capturas", headers={"Cache-Control": "no-cache"})
            with opener.open(req, timeout=timeout) as resp:
                payload = json.loads(resp.read(2_000_000).decode("utf-8"))
        except Exception:
            return []

        items = payload.get("capturas") if isinstance(payload, dict) else None
        if not isinstance(items, list):
            return []

        saved: list[tuple[Path, dict]] = []
        with self._sync_lock:
            for entry in items:
                if self._stop.is_set():
                    break
                if not isinstance(entry, dict):
                    continue
                cid = str(entry.get("capture_id") or "").strip()
                raw_name = str(entry.get("filename") or "").strip()
                safe_name = Path(raw_name).name
                if (
                    not cid
                    or cid in self._synced_ids
                    or not safe_name
                    or safe_name != raw_name
                    or "/" in raw_name
                    or "\\" in raw_name
                ):
                    continue

                img_url = f"{base_url}/capturas/{quote(safe_name)}"
                try:
                    img_req = Request(img_url, headers={"Cache-Control": "no-cache"})
                    with opener.open(img_req, timeout=timeout) as img_resp:
                        img_bytes = img_resp.read(10_000_000)
                except Exception:
                    continue
                if not img_bytes:
                    continue

                dest_path = self.muestras_dir / safe_name
                tmp_path = self.muestras_dir / f".{safe_name}.tmp"
                try:
                    tmp_path.write_bytes(img_bytes)
                    tmp_path.replace(dest_path)
                except OSError:
                    tmp_path.unlink(missing_ok=True)
                    continue

                row_src = entry.get("row") if isinstance(entry.get("row"), dict) else {}
                local_row = {col: row_src.get(col, "") for col in COLUMNS}
                local_row["capture_id"] = cid
                local_row["imagen_path"] = safe_name

                try:
                    self._append_csv_row(local_row)
                except Exception:
                    dest_path.unlink(missing_ok=True)
                    continue

                self._synced_ids.add(cid)
                saved.append((dest_path, local_row))
                if self.on_saved is not None:
                    try:
                        self.on_saved(dest_path, local_row)
                    except Exception:
                        pass

        return saved

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._wakeup.clear()
        self._thread = threading.Thread(target=self._run, name="LaptopSampleSync", daemon=True)
        self._thread.start()

    def trigger_sync(self) -> None:
        self._wakeup.set()

    def stop(self) -> None:
        self._stop.set()
        self._wakeup.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.5)

    def _run(self) -> None:
        while not self._stop.is_set():
            self.sync_once()
            self._wakeup.wait(timeout=self.poll_interval_s)
            self._wakeup.clear()
