import bisect
import json
import math
import os
import threading
import time
import webbrowser
from datetime import datetime, timezone, timedelta
from email.utils import parsedate_to_datetime
from pathlib import Path

import requests
import serial
import serial.tools.list_ports
from flask import Flask, jsonify, request, Response
from google.transit import gtfs_realtime_pb2

from voos_rio import FlightTracker

# =============================================================================
# CONFIGURACAO PADRAO - AV. DOM HELDER CAMARA, DEL CASTILHO, RIO DE JANEIRO
# Personalize suas coordenadas exatas em config_radar.json (ignorado pelo Git)
# =============================================================================
BASE_DIR = Path(__file__).resolve().parent
CONFIG_FILE = BASE_DIR / "config_radar.json"
STATE_FILE = BASE_DIR / "estado_radar.json"
ROUTES_FILE = BASE_DIR / "rotas_371.json"

FUSO_RIO = timezone(timedelta(hours=-3))

DEFAULT_HOME_LAT = -22.881
DEFAULT_HOME_LON = -43.272
DEFAULT_HOME_LABEL = "Del Castilho, RJ (ponto aproximado)"

DEFAULT_CONFIG = {
    "modal": "onibus",
    "filtro_linha": "371",
    "filtro_sentido": "AMBOS",  # AMBOS | VINDO_NS (dir=0) | INDO_NS (dir=1)
    "home_lat": DEFAULT_HOME_LAT,
    "home_lon": DEFAULT_HOME_LON,
    "home_label": DEFAULT_HOME_LABEL,
    "alerta_metros": 600,
    "urgente_metros": 250,
    "passagem_metros": 250,
    "compensacao_lag": 95,      # % de compensacao do atraso real do GPS (0..130, calibrado em 95%)
    "intervalo_poll_s": 3,      # Checa ETag a cada 3s para capturar virada do feed em ~1-2s
    "limite_sem_filtro": 120,
    "porta_serial": "AUTO",
    "baud_rate": 115200,
    "silenciar_buzzer": False,
    "buzzer_passivo": True,
    "porta_web": 5000,
    # Configuracoes do Radar de Avioes (ADS-B)
    "modo_oled": "MISTO",        # MISTO (371 + Avioes) | SO_ONIBUS | SO_AVIOES
    "alerta_aviao_m": 10000,     # Raio horizontal de alerta para sobrevoo (10.0 km, ajustavel ate 50 km)
    "alt_max_alerta_m": 12000,   # Altitude maxima para disparar alerta visual/sonoro (12.0 km)
    "apitar_aviao": True,        # Toque sonar duplo quando aviao passar dentro do raio
}


# Chaves que nunca devem sair nas respostas da API local (ex.: senha do OpenSky)
_CHAVES_SECRETAS = ("pass", "password", "secret", "token", "api_key", "apikey")


def _config_publica(cfg: dict) -> dict:
    return {k: v for k, v in cfg.items()
            if not any(trecho in k.lower() for trecho in _CHAVES_SECRETAS)}

DIR_META = {
    0: {
        "code": "VINDO_NS",
        "nome": "Vindo do NorteShopping (-> Centro)",
        "curto": "Vindo NS",
        "oled": ">CTR",
        "cor": "#f59e0b",
    },
    1: {
        "code": "INDO_NS",
        "nome": "Indo p/ NorteShopping (-> Praca Seca)",
        "curto": "Indo NS",
        "oled": ">NS",
        "cor": "#38bdf8",
    },
}


# =============================================================================
# FUNCOES GEOGRAFICAS
# =============================================================================
def dist_metros(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    r = 6371000.0
    p1 = math.radians(lat1)
    p2 = math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2.0) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2.0) ** 2
    return 2.0 * r * math.atan2(math.sqrt(a), math.sqrt(max(0.0, 1.0 - a)))


def calc_bearing(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    p1 = math.radians(lat1)
    p2 = math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return (math.degrees(math.atan2(y, x)) + 360.0) % 360.0


def angulo_dif(a: float, b: float) -> float:
    diff = (a - b + 180.0) % 360.0 - 180.0
    return abs(diff)


def avancar_coordenada(lat: float, lon: float, bearing_deg: float, metros: float) -> tuple[float, float]:
    rad = math.radians(bearing_deg)
    d_lat = (metros * math.cos(rad)) / 111320.0
    d_lon = (metros * math.sin(rad)) / (111320.0 * max(0.2, math.cos(math.radians(lat))))
    return lat + d_lat, lon + d_lon


def distancia_segmento_ponto(
    lat_a: float, lon_a: float,
    lat_b: float, lon_b: float,
    lat_p: float, lon_p: float,
) -> tuple[float, float]:
    cos_lat = math.cos(math.radians(lat_p))
    m_lat = 111320.0
    m_lon = 111320.0 * cos_lat

    ax, ay = (lon_a - lon_p) * m_lon, (lat_a - lat_p) * m_lat
    bx, by = (lon_b - lon_p) * m_lon, (lat_b - lat_p) * m_lat

    dx, dy = bx - ax, by - ay
    seg_len_sq = dx * dx + dy * dy
    if seg_len_sq < 1e-6:
        return math.hypot(ax, ay), 0.0

    t = -(ax * dx + ay * dy) / seg_len_sq
    t_clamped = max(0.0, min(1.0, t))
    cx = ax + t_clamped * dx
    cy = ay + t_clamped * dy
    return math.hypot(cx, cy), t


# =============================================================================
# MAP-MATCHING NAS DUAS PISTAS REAIS DA AV. DOM HELDER CAMARA (rotas_371.json)
# =============================================================================
class CorridorMap:
    """
    Encaixa cada onibus da linha 371 exatamente sobre a pista correta da Av. Dom Helder Camara:
      - dir_0: Pista sentido Centro (Vindo do NorteShopping -> Del Castilho -> Maria da Graca)
      - dir_1: Pista sentido Praca Seca (Maria da Graca -> Del Castilho -> Indo p/ NorteShopping)
    Fornece distancia real com sinal ao longo da via:
      - s < 0: antes do ponto de referencia (aproximando)
      - s = 0: exatamente na frente do ponto de referencia naquela pista
      - s > 0: ja passou pelo ponto de referencia (afastando)
    """

    def __init__(self, routes_path: Path):
        self.tracks: dict[int, list[tuple[float, float, float]]] = {}
        self.cum_lists: dict[int, list[float]] = {}
        self.home_s: dict[int, float] = {}
        self.home_pt: dict[int, tuple[float, float]] = {}
        self.loaded = False
        self._load(routes_path)

    def _load(self, routes_path: Path):
        if not routes_path.exists():
            return
        try:
            raw = json.loads(routes_path.read_text(encoding="utf-8"))
            for did, key in ((0, "dir_0"), (1, "dir_1")):
                pts_raw = raw.get(key, {}).get("pts", [])
                if len(pts_raw) >= 2:
                    pts = [(float(p[0]), float(p[1]), float(p[2])) for p in pts_raw]
                    self.tracks[did] = pts
                    self.cum_lists[did] = [p[2] for p in pts]
            self.loaded = (0 in self.tracks and 1 in self.tracks)
        except Exception as exc:
            print(f"[ROTAS] Erro ao carregar {routes_path}: {exc}")

    def set_home(self, home_lat: float, home_lon: float):
        self.home_s.clear()
        self.home_pt.clear()
        if not self.loaded:
            return
        for did in (0, 1):
            s, perp, plat, plon, _ = self.project(did, home_lat, home_lon)
            if perp <= 300.0:
                self.home_s[did] = s
                self.home_pt[did] = (plat, plon)

    def has_home_on_corridor(self, did: int) -> bool:
        return self.loaded and did in self.tracks and did in self.home_s

    def project(self, did: int, lat: float, lon: float) -> tuple[float, float, float, float, float]:
        pts = self.tracks[did]
        cos_lat = math.cos(math.radians(lat))
        m_lat = 111320.0
        m_lon = 111320.0 * cos_lat

        best_d = 1e18
        best_res = (0.0, 1e9, lat, lon, 0.0)

        for i in range(len(pts) - 1):
            la, loa, sa = pts[i]
            lb, lob, sb = pts[i + 1]
            ax, ay = (loa - lon) * m_lon, (la - lat) * m_lat
            bx, by = (lob - lon) * m_lon, (lb - lat) * m_lat
            dx, dy = bx - ax, by - ay
            l2 = dx * dx + dy * dy
            if l2 < 1e-6:
                t = 0.0
            else:
                t = max(0.0, min(1.0, -(ax * dx + ay * dy) / l2))
            cx, cy = ax + t * dx, ay + t * dy
            d = math.hypot(cx, cy)
            if d < best_d:
                best_d = d
                s = sa + t * (sb - sa)
                plat = la + t * (lb - la)
                plon = loa + t * (lob - loa)
                brg = (math.degrees(math.atan2(dx, dy)) + 360.0) % 360.0
                best_res = (s, d, plat, plon, brg)

        return best_res

    def point_at(self, did: int, target_s: float) -> tuple[float, float, float]:
        pts = self.tracks[did]
        cums = self.cum_lists[did]
        if target_s <= cums[0]:
            brg = calc_bearing(pts[0][0], pts[0][1], pts[1][0], pts[1][1])
            return pts[0][0], pts[0][1], brg
        if target_s >= cums[-1]:
            brg = calc_bearing(pts[-2][0], pts[-2][1], pts[-1][0], pts[-1][1])
            return pts[-1][0], pts[-1][1], brg

        idx = bisect.bisect_right(cums, target_s) - 1
        idx = max(0, min(len(pts) - 2, idx))
        la, loa, sa = pts[idx]
        lb, lob, sb = pts[idx + 1]
        span = max(1e-6, sb - sa)
        t = max(0.0, min(1.0, (target_s - sa) / span))
        lat = la + t * (lb - la)
        lon = loa + t * (lob - loa)
        brg = calc_bearing(la, loa, lb, lob)
        return lat, lon, brg

    def total_length(self, did: int) -> float:
        return self.cum_lists[did][-1] if did in self.cum_lists else 0.0

    def export_for_map(self) -> dict:
        if not self.loaded:
            return {}
        milestones = {"dir_0": [], "dir_1": []}
        for did, key in ((0, "dir_0"), (1, "dir_1")):
            if did in self.home_s:
                hs = self.home_s[did]
                total = self.total_length(did)
                for dist_before in (300, 600, 1000):
                    s_pos = hs - dist_before
                    if 0 <= s_pos <= total:
                        la, lo, _ = self.point_at(did, s_pos)
                        milestones[key].append({"m": dist_before, "lat": round(la, 6), "lon": round(lo, 6)})
        return {
            "dir_0": [[p[0], p[1]] for p in self.tracks[0][::2]],
            "dir_1": [[p[0], p[1]] for p in self.tracks[1][::2]],
            "home_pts": {
                "dir_0": list(self.home_pt[0]) if 0 in self.home_pt else None,
                "dir_1": list(self.home_pt[1]) if 1 in self.home_pt else None,
            },
            "milestones": milestones,
        }


# =============================================================================
# PONTE SERIAL PARA O ARDUINO UNO (AUTO-DETECCAO DE PORTA COM)
# =============================================================================
class ArduinoBridge:
    def __init__(self, get_config_fn):
        self.get_config = get_config_fn
        self.lock = threading.Lock()
        self.ser = None
        self.port_name = None
        self.connected = False
        self.last_error = "Conectando..."
        self.last_ack_time = 0.0
        self.last_sent_line = ""
        self.last_buzzer_mode_sent = None
        self._stop = threading.Event()
        self._pending_line = None
        self._pending_dirty = False
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self._thread.start()

    def stop(self):
        self._stop.set()
        with self.lock:
            if self.ser and self.ser.is_open:
                try:
                    self.ser.write(b"D|WAIT|-1|0|0|0|0|---|-1|0|\n")
                    self.ser.flush()
                    self.ser.close()
                except Exception:
                    pass

    def send_data_line(self, line: str):
        with self.lock:
            if line != self._pending_line:
                self._pending_line = line
                self._pending_dirty = True

    def status_dict(self) -> dict:
        with self.lock:
            return {
                "conectado": self.connected,
                "porta": self.port_name,
                "erro": self.last_error,
                "ultimo_pacote": self.last_sent_line,
            }

    def _candidate_ports(self) -> list[str]:
        cfg = self.get_config()
        pref = (cfg.get("porta_serial") or "AUTO").strip().upper()
        ports = list(serial.tools.list_ports.comports())

        if pref != "AUTO":
            return [pref]

        def score(p):
            desc = f"{p.description or ''} {p.manufacturer or ''} {p.hwid or ''}".upper()
            if "CH340" in desc or "ARDUINO" in desc or "1A86" in desc or "2341" in desc:
                return 0
            if "USB" in desc or "SERIAL" in desc:
                return 1
            return 2

        ports.sort(key=score)
        return [p.device for p in ports]

    def _try_connect(self):
        cfg = self.get_config()
        baud = int(cfg.get("baud_rate", 115200))
        candidates = self._candidate_ports()

        if not candidates:
            with self.lock:
                self.connected = False
                self.port_name = None
                self.last_error = "Nenhuma porta COM encontrada (verifique o cabo USB)."
            return

        for port in candidates:
            if self._stop.is_set():
                return
            ser = None
            try:
                ser = serial.Serial(port, baud, timeout=0.6, write_timeout=1.0)
                time.sleep(2.1)
                ser.reset_input_buffer()

                ok = False
                for _ in range(3):
                    ser.write(b"P\n")
                    ser.flush()
                    deadline = time.time() + 0.9
                    while time.time() < deadline:
                        raw = ser.readline().decode("ascii", errors="ignore").strip()
                        if "RADAR371" in raw or raw == "ACK":
                            ok = True
                            break
                    if ok:
                        break

                if not ok and (cfg.get("porta_serial") or "AUTO").upper() == "AUTO":
                    ser.close()
                    continue

                with self.lock:
                    self.ser = ser
                    self.port_name = port
                    self.connected = True
                    self.last_error = ""
                    self.last_buzzer_mode_sent = None
                    self._pending_dirty = True
                print(f"[ARDUINO] Conectado na porta {port} ({baud} baud)")
                return
            except Exception as exc:
                if ser:
                    try:
                        ser.close()
                    except Exception:
                        pass
                with self.lock:
                    self.last_error = f"{port}: {exc}"

        with self.lock:
            self.connected = False
            self.port_name = None
            if not self.last_error:
                self.last_error = "Arduino com sketch RADAR371 nao respondeu nas portas COM."

    def _run(self):
        last_tx = 0.0
        while not self._stop.is_set():
            if not self.connected or not self.ser or not self.ser.is_open:
                self._try_connect()
                if not self.connected:
                    self._stop.wait(2.5)
                    continue

            try:
                cfg = self.get_config()
                desired_passivo = bool(cfg.get("buzzer_passivo", True))

                if self.last_buzzer_mode_sent is not desired_passivo:
                    cmd = b"M|1\n" if desired_passivo else b"M|0\n"
                    self.ser.write(cmd)
                    self.ser.flush()
                    self.last_buzzer_mode_sent = desired_passivo
                    time.sleep(0.05)

                now = time.time()
                line_to_send = None
                with self.lock:
                    if self._pending_line and (self._pending_dirty or (now - last_tx >= 2.0)):
                        line_to_send = self._pending_line
                        self._pending_dirty = False

                if line_to_send:
                    self.ser.write((line_to_send + "\n").encode("ascii", errors="ignore"))
                    self.ser.flush()
                    last_tx = now
                    with self.lock:
                        self.last_sent_line = line_to_send

                while self.ser.in_waiting > 0:
                    resp = self.ser.readline().decode("ascii", errors="ignore").strip()
                    if resp:
                        with self.lock:
                            self.last_ack_time = time.time()

            except Exception as exc:
                print(f"[ARDUINO] Desconectado: {exc}")
                with self.lock:
                    try:
                        if self.ser:
                            self.ser.close()
                    except Exception:
                        pass
                    self.ser = None
                    self.connected = False
                    self.last_error = f"Reconectando ({exc})"

            self._stop.wait(0.12)


# =============================================================================
# MOTOR DE ALTA PRECISAO: ETAG + RELOGIO SERVIDOR + MAP-MATCHING + PREVISAO 1HZ
# =============================================================================
class RadarEngine:
    def __init__(self):
        self.lock = threading.Lock()
        self.config = self._load_config()
        self.state = self._load_state()
        self.corridor = CorridorMap(ROUTES_FILE)
        self.corridor.set_home(self.config["home_lat"], self.config["home_lon"])

        self.vehicles_mem: dict[str, dict] = {}
        self.last_vehicles: list[dict] = []
        self.dir_summary: dict = {"dir_0": None, "dir_1": None}

        # Sincronizacao com relogio real do servidor HTTP da Prefeitura
        self.clock_offset_s: float | None = None
        self.last_etag: str | None = None
        self.last_feed_hdr_ts: int = 0
        self.feed_refresh_count: int = 0

        self.last_summary: dict = {
            "ok": False,
            "erro": "Iniciando...",
            "atualizado_em": "--:--:--",
            "feed_hora": "--:--:--",
            "feed_lag_s": 0,
            "clock_offset_s": 0,
            "total": 0,
            "exibidos": 0,
        }
        self.oled_preview: dict = {
            "modo": "ONIBUS",
            "estado": "WAIT",
            "dist_m": -1,
            "vel_kmh": 0,
            "eta_min": 0,
            "passaram": self.state["passaram_hoje"],
            "alerta": 0,
            "prefixo": "---",
            "prox_m": -1,
            "ativos": 0,
            "sentido": "",
        }
        self.test_alert_until = 0.0
        self.test_flight_until = 0.0
        self.last_pass_focus_vid = None
        self.last_pass_focus_ts = 0.0
        self._stop = threading.Event()
        self._force_poll = threading.Event()
        self._session = requests.Session()
        self._session.headers.update({"User-Agent": "RadarArduinoRio/4.0-Precision"})

        self.flights = FlightTracker(self.get_config)
        self.arduino = ArduinoBridge(self.get_config)
        self._poll_thread = threading.Thread(target=self._poll_loop, daemon=True)
        self._tick_thread = threading.Thread(target=self._tick_loop, daemon=True)

    def _load_config(self) -> dict:
        cfg = dict(DEFAULT_CONFIG)
        if CONFIG_FILE.exists():
            try:
                saved = json.loads(CONFIG_FILE.read_text(encoding="utf-8"))
                cfg.update(saved)
            except Exception:
                pass
        return cfg

    def _save_config(self):
        try:
            CONFIG_FILE.write_text(
                json.dumps(self.config, indent=2, ensure_ascii=False),
                encoding="utf-8",
            )
        except Exception as exc:
            print(f"[CONFIG] Erro ao salvar: {exc}")

    def _server_now(self) -> float:
        local_now = time.time()
        if self.clock_offset_s is None:
            return local_now
        return local_now - self.clock_offset_s

    def _today_str(self) -> str:
        return datetime.fromtimestamp(self._server_now(), tz=FUSO_RIO).strftime("%Y-%m-%d")

    def _load_state(self) -> dict:
        hoje = datetime.now(FUSO_RIO).strftime("%Y-%m-%d")
        base = {"data": hoje, "passaram_hoje": 0, "historico": []}
        if STATE_FILE.exists():
            try:
                saved = json.loads(STATE_FILE.read_text(encoding="utf-8"))
                if saved.get("data") == hoje:
                    base["passaram_hoje"] = int(saved.get("passaram_hoje", 0))
                    base["historico"] = list(saved.get("historico", []))[:100]
            except Exception:
                pass
        return base

    def _save_state(self):
        try:
            STATE_FILE.write_text(
                json.dumps(self.state, indent=2, ensure_ascii=False),
                encoding="utf-8",
            )
        except Exception as exc:
            print(f"[ESTADO] Erro ao salvar: {exc}")

    def _check_day_rollover(self):
        hoje = self._today_str()
        if self.state.get("data") != hoje:
            self.state = {"data": hoje, "passaram_hoje": 0, "historico": []}
            self._save_state()

    def get_config(self) -> dict:
        with self.lock:
            return dict(self.config)

    def update_config(self, updates: dict) -> dict:
        reset_mem = False
        with self.lock:
            if "home_lat" in updates and "home_lon" in updates:
                new_lat = float(updates["home_lat"])
                new_lon = float(updates["home_lon"])
                if abs(new_lat - self.config["home_lat"]) > 1e-6 or abs(new_lon - self.config["home_lon"]) > 1e-6:
                    reset_mem = True
                self.config["home_lat"] = new_lat
                self.config["home_lon"] = new_lon
                self.corridor.set_home(new_lat, new_lon)
            if "home_label" in updates:
                self.config["home_label"] = str(updates["home_label"])[:120]
            if "modal" in updates and updates["modal"] in ("onibus", "brt"):
                if updates["modal"] != self.config["modal"]:
                    reset_mem = True
                self.config["modal"] = updates["modal"]
            if "filtro_linha" in updates:
                nf = str(updates["filtro_linha"]).strip().upper()
                if nf != self.config["filtro_linha"]:
                    reset_mem = True
                self.config["filtro_linha"] = nf
            if "filtro_sentido" in updates and updates["filtro_sentido"] in ("AMBOS", "VINDO_NS", "INDO_NS"):
                self.config["filtro_sentido"] = updates["filtro_sentido"]
            if "alerta_metros" in updates:
                am = max(100, min(2000, int(updates["alerta_metros"])))
                self.config["alerta_metros"] = am
                self.config["urgente_metros"] = max(60, min(int(am * 0.42), 300))
                self.config["passagem_metros"] = max(100, min(am, 280))
            if "compensacao_lag" in updates:
                self.config["compensacao_lag"] = max(0, min(130, int(updates["compensacao_lag"])))
            if "silenciar_buzzer" in updates:
                self.config["silenciar_buzzer"] = bool(updates["silenciar_buzzer"])
            if "buzzer_passivo" in updates:
                self.config["buzzer_passivo"] = bool(updates["buzzer_passivo"])
            if "porta_serial" in updates:
                self.config["porta_serial"] = str(updates["porta_serial"]).strip().upper() or "AUTO"
            if "modo_oled" in updates and updates["modo_oled"] in ("MISTO", "SO_ONIBUS", "SO_AVIOES"):
                self.config["modo_oled"] = updates["modo_oled"]
            if "alerta_aviao_m" in updates:
                self.config["alerta_aviao_m"] = max(1000, min(50000, int(updates["alerta_aviao_m"])))
            if "alt_max_alerta_m" in updates:
                self.config["alt_max_alerta_m"] = max(500, min(15000, int(updates["alt_max_alerta_m"])))
            if "apitar_aviao" in updates:
                self.config["apitar_aviao"] = bool(updates["apitar_aviao"])

            if reset_mem:
                self.vehicles_mem.clear()
                self.last_pass_focus_vid = None
                self.last_etag = None

            self._save_config()
            cfg_copy = _config_publica(self.config)

        self._recompute_1hz()
        if reset_mem:
            self._force_poll.set()
        return cfg_copy

    def trigger_test_alert(self, seconds: float = 5.0):
        with self.lock:
            self.test_flight_until = 0.0
            self.test_alert_until = time.time() + max(1.0, min(15.0, seconds))
        self._recompute_1hz()

    def trigger_test_flight(self, seconds: float = 5.0):
        with self.lock:
            self.test_alert_until = 0.0
            self.test_flight_until = time.time() + max(1.0, min(15.0, seconds))
        self._recompute_1hz()

    def reset_counter(self):
        with self.lock:
            self.state = {"data": self._today_str(), "passaram_hoje": 0, "historico": []}
            self.last_pass_focus_vid = None
            for mem in self.vehicles_mem.values():
                mem["last_counted_ts"] = 0.0
                mem["passed_recently_ts"] = 0.0
            self._save_state()
        self._recompute_1hz()

    def reset_flight_counter(self):
        self.flights.reset_counter()
        self._recompute_1hz()

    def start(self):
        self.arduino.start()
        self.flights.start()
        self._poll_thread.start()
        self._tick_thread.start()

    def stop(self):
        self._stop.set()
        self._force_poll.set()
        self.flights.stop()
        self.arduino.stop()

    def _register_pass_locked(self, vid: str, mem: dict, min_d: float, now_local: float):
        self._check_day_rollover()
        self.state["passaram_hoje"] += 1
        hora_str = datetime.fromtimestamp(self._server_now(), tz=FUSO_RIO).strftime("%H:%M:%S")
        did = mem.get("direction_id")
        sent_curto = DIR_META[did]["curto"] if did in DIR_META else "N/A"
        evento = {
            "numero": self.state["passaram_hoje"],
            "hora": hora_str,
            "prefixo": mem["prefixo"],
            "linha": mem["linha"],
            "sentido": sent_curto,
            "direction_id": did,
            "min_dist_m": int(round(min_d)),
            "vel_kmh": int(round(mem["v_gps_ms"] * 3.6)),
        }
        self.state["historico"].insert(0, evento)
        self.state["historico"] = self.state["historico"][:100]
        self._save_state()
        self.last_pass_focus_vid = vid
        self.last_pass_focus_ts = now_local
        print(
            f"[PASSOU #{evento['numero']}] {hora_str} | {sent_curto} | "
            f"Prefixo {evento['prefixo']} | Vel {evento['vel_kmh']}km/h"
        )

    def _infer_direction_id(self, raw_did: int | None, lat: float, lon: float, bearing: float | None) -> int | None:
        """Usa direction_id oficial do GTFS-RT e valida/complementa via bearing da Av. Dom Helder Camara."""
        if raw_did in (0, 1):
            return raw_did
        if not self.corridor.loaded or bearing is None:
            return None
        # Compara alinhamento de rumo com as duas pistas
        _, p0, _, _, b0 = self.corridor.project(0, lat, lon)
        _, p1, _, _, b1 = self.corridor.project(1, lat, lon)
        if min(p0, p1) <= 120.0:
            a0 = angulo_dif(bearing, b0)
            a1 = angulo_dif(bearing, b1)
            return 0 if a0 <= a1 else 1
        return None

    def fetch_once(self, force: bool = False):
        cfg = self.get_config()
        modal = cfg["modal"]
        filtro = (cfg["filtro_linha"] or "").strip().upper()
        home_lat = float(cfg["home_lat"])
        home_lon = float(cfg["home_lon"])
        passagem_m = float(cfg["passagem_metros"])
        usa_corredor_371 = (modal == "onibus" and ("371" in filtro) and self.corridor.loaded)

        url = f"https://dados.mobilidade.rio/gtfs/realtime/{modal}/vehicle-positions"
        headers = {"Cache-Control": "no-cache"}
        if self.last_etag and not force:
            headers["If-None-Match"] = self.last_etag

        try:
            t_req_start = time.time()
            resp = self._session.get(url, headers=headers, timeout=10)
            t_req_mid = 0.5 * (t_req_start + time.time())

            # Calibra relogio do servidor via cabecalho HTTP Date
            if resp.headers.get("Date"):
                try:
                    srv_ts = parsedate_to_datetime(resp.headers["Date"]).timestamp()
                    obs_offset = t_req_mid - srv_ts
                    with self.lock:
                        if self.clock_offset_s is None:
                            self.clock_offset_s = obs_offset
                        else:
                            # Suavizacao leve para evitar jitter de rede
                            self.clock_offset_s = 0.8 * self.clock_offset_s + 0.2 * obs_offset
                except Exception:
                    pass

            if resp.status_code == 304:
                return

            resp.raise_for_status()
            new_etag = resp.headers.get("ETag")

            feed = gtfs_realtime_pb2.FeedMessage()
            feed.ParseFromString(resp.content)

            hdr_ts = int(feed.header.timestamp) if feed.header.HasField("timestamp") else 0
            if not force and hdr_ts and hdr_ts == self.last_feed_hdr_ts and new_etag == self.last_etag:
                return

            self.last_etag = new_etag
            if hdr_ts:
                self.last_feed_hdr_ts = hdr_ts
            self.feed_refresh_count += 1

            now_local = time.time()
            srv_now = self._server_now()

            with self.lock:
                self._check_day_rollover()
                seen_ids = set()

                for entity in feed.entity:
                    if not entity.HasField("vehicle"):
                        continue
                    v = entity.vehicle
                    pos = v.position
                    lat, lon = float(pos.latitude), float(pos.longitude)
                    if not (-23.2 <= lat <= -22.7 and -43.9 <= lon <= -43.0):
                        continue
                    linha = (v.trip.route_id or "").strip() or "Sem linha"
                    if filtro and filtro not in linha.upper():
                        continue

                    vid = str(v.vehicle.id or v.vehicle.label or entity.id)
                    prefixo = str(v.vehicle.label or v.vehicle.id or "Sem ID").strip()
                    v_gps_ms = float(pos.speed) if pos.speed and pos.speed > 0 else 0.0
                    bearing = float(pos.bearing) if pos.HasField("bearing") and pos.bearing > 0 else None
                    v_ts = int(v.timestamp) if v.timestamp else int(srv_now)
                    raw_did = int(v.trip.direction_id) if v.trip.HasField("direction_id") else None
                    did = self._infer_direction_id(raw_did, lat, lon, bearing)

                    seen_ids.add(vid)
                    hav_raw = dist_metros(home_lat, home_lon, lat, lon)

                    # Map-matching na pista exata (dir=0 ou dir=1) da Av. Dom Helder Camara
                    on_corridor = False
                    raw_s = None
                    raw_signed_m = None
                    snap_lat, snap_lon = lat, lon
                    road_brg = bearing
                    perp_m = 9999.0

                    if usa_corredor_371 and did in (0, 1) and self.corridor.has_home_on_corridor(did):
                        s_proj, p_m, s_lat, s_lon, s_brg = self.corridor.project(did, lat, lon)
                        # Confirma que esta realmente sobre a pista (ate 90m) e alinhado ou parado
                        brg_ok = (bearing is None or v_gps_ms < 1.5 or angulo_dif(bearing, s_brg) <= 85.0)
                        if p_m <= 90.0 and brg_ok:
                            on_corridor = True
                            raw_s = s_proj
                            raw_signed_m = s_proj - self.corridor.home_s[did]
                            snap_lat, snap_lon = s_lat, s_lon
                            road_brg = s_brg
                            perp_m = p_m

                    mem = self.vehicles_mem.get(vid)
                    if mem is None:
                        # Primeira observacao
                        mem = {
                            "id": vid,
                            "linha": linha,
                            "prefixo": prefixo,
                            "direction_id": did,
                            "raw_lat": lat,
                            "raw_lon": lon,
                            "snap_lat": snap_lat,
                            "snap_lon": snap_lon,
                            "bearing": road_brg,
                            "raw_bearing": bearing,
                            "v_gps_ms": v_gps_ms,
                            "prev_v_gps_ms": v_gps_ms,
                            "v_real_ms": None,
                            "v_ts": v_ts,
                            "on_corridor": on_corridor,
                            "raw_s": raw_s,
                            "raw_signed_m": raw_signed_m,
                            "prev_raw_signed_m": raw_signed_m,
                            "perp_m": perp_m,
                            "raw_hav_m": hav_raw,
                            "min_hav_m": hav_raw,
                            "entered_zone": (
                                (raw_signed_m is not None and -passagem_m <= raw_signed_m <= 30.0)
                                or (raw_signed_m is None and hav_raw <= passagem_m)
                            ),
                            "fallback_trend": "PARADO" if v_gps_ms < 0.8 else "ESTAVEL",
                            "last_counted_ts": 0.0,
                            "passed_recently_ts": 0.0,
                            "last_seen_local": now_local,
                        }
                        if not on_corridor and bearing is not None and v_gps_ms >= 1.5:
                            brg_home = calc_bearing(lat, lon, home_lat, home_lon)
                            ang = angulo_dif(bearing, brg_home)
                            if ang <= 65.0:
                                mem["fallback_trend"] = "APROX"
                            elif ang >= 115.0:
                                mem["fallback_trend"] = "AFAST"
                        self.vehicles_mem[vid] = mem
                    else:
                        same_dir = (mem["direction_id"] == did)
                        dt_gps = v_ts - mem["v_ts"]

                        # Atualiza velocidade media real entre dois timestamps GPS distintos
                        if dt_gps >= 5 and dt_gps <= 120:
                            if on_corridor and mem["on_corridor"] and same_dir and mem["raw_s"] is not None:
                                ds = raw_s - mem["raw_s"]
                                if -20.0 <= ds <= 2500.0:
                                    v_obs = max(0.0, min(22.0, ds / dt_gps))
                                    if mem["v_real_ms"] is None:
                                        mem["v_real_ms"] = v_obs
                                    else:
                                        mem["v_real_ms"] = 0.45 * mem["v_real_ms"] + 0.55 * v_obs
                            else:
                                moved = dist_metros(mem["raw_lat"], mem["raw_lon"], lat, lon)
                                if moved <= 2500.0:
                                    v_obs = max(0.0, min(22.0, moved / dt_gps))
                                    mem["v_real_ms"] = v_obs if mem["v_real_ms"] is None else (0.45 * mem["v_real_ms"] + 0.55 * v_obs)

                        # Verifica cruzamento fisico confirmado pelo GPS real
                        pode_contar = (now_local - mem["last_counted_ts"]) > 600.0
                        if pode_contar:
                            if on_corridor and mem["on_corridor"] and same_dir and mem["raw_signed_m"] is not None:
                                # Cruzou 0m (ponto de referencia) no sentido da sua pista!
                                if mem["raw_signed_m"] < 40.0 and raw_signed_m >= 10.0:
                                    mem["v_gps_ms"] = v_gps_ms
                                    self._register_pass_locked(vid, mem, 0.0, now_local)
                                    mem["last_counted_ts"] = now_local
                                    mem["passed_recently_ts"] = now_local
                                    mem["entered_zone"] = False
                            elif not on_corridor:
                                # Fallback para fora do corredor (ou outras linhas)
                                moved = dist_metros(mem["raw_lat"], mem["raw_lon"], lat, lon)
                                crossed = False
                                if moved > 8.0:
                                    seg_d, t_proj = distancia_segmento_ponto(
                                        mem["raw_lat"], mem["raw_lon"], lat, lon, home_lat, home_lon
                                    )
                                    mem["min_hav_m"] = min(mem["min_hav_m"], seg_d)
                                    if 0.05 < t_proj < 0.98 and seg_d <= min(passagem_m, 160.0) and hav_raw > seg_d + 15.0:
                                        crossed = True
                                    diff_d = hav_raw - mem["raw_hav_m"]
                                    if diff_d < -10.0:
                                        mem["fallback_trend"] = "APROX"
                                    elif diff_d > 10.0:
                                        mem["fallback_trend"] = "AFAST"
                                if hav_raw <= passagem_m:
                                    mem["entered_zone"] = True
                                if crossed or (mem["entered_zone"] and hav_raw >= mem["min_hav_m"] + 35.0):
                                    mem["v_gps_ms"] = v_gps_ms
                                    self._register_pass_locked(vid, mem, mem["min_hav_m"], now_local)
                                    mem["last_counted_ts"] = now_local
                                    mem["passed_recently_ts"] = now_local
                                    mem["entered_zone"] = False

                        # Atualiza campos da memoria
                        mem["linha"] = linha
                        mem["prefixo"] = prefixo
                        mem["direction_id"] = did
                        mem["prev_v_gps_ms"] = mem["v_gps_ms"]
                        mem["v_gps_ms"] = v_gps_ms
                        mem["prev_raw_signed_m"] = mem["raw_signed_m"]
                        mem["raw_lat"] = lat
                        mem["raw_lon"] = lon
                        mem["snap_lat"] = snap_lat
                        mem["snap_lon"] = snap_lon
                        mem["bearing"] = road_brg if road_brg is not None else mem["bearing"]
                        mem["raw_bearing"] = bearing
                        mem["v_ts"] = v_ts
                        mem["on_corridor"] = on_corridor
                        mem["raw_s"] = raw_s
                        mem["raw_signed_m"] = raw_signed_m
                        mem["perp_m"] = perp_m
                        mem["raw_hav_m"] = hav_raw
                        mem["min_hav_m"] = min(mem["min_hav_m"], hav_raw) if hav_raw < 900.0 else hav_raw
                        mem["last_seen_local"] = now_local

                        if on_corridor and raw_signed_m is not None and -passagem_m <= raw_signed_m <= 30.0:
                            mem["entered_zone"] = True
                        if not same_dir:
                            mem["v_real_ms"] = None
                            mem["entered_zone"] = False

                # Remove veiculos sumidos ha mais de 4 minutos
                expirados = [
                    k for k, m in self.vehicles_mem.items()
                    if (now_local - m["last_seen_local"]) > 240.0
                ]
                for k in expirados:
                    del self.vehicles_mem[k]

                feed_lag = max(0, int(round(srv_now - hdr_ts))) if hdr_ts else 0
                feed_hora = datetime.fromtimestamp(hdr_ts, tz=FUSO_RIO).strftime("%H:%M:%S") if hdr_ts else "--:--:--"
                self.last_summary = {
                    "ok": True,
                    "erro": "",
                    "atualizado_em": datetime.fromtimestamp(srv_now, tz=FUSO_RIO).strftime("%H:%M:%S"),
                    "feed_hora": feed_hora,
                    "feed_lag_s": feed_lag,
                    "clock_offset_s": int(round(self.clock_offset_s or 0)),
                    "total": len(seen_ids),
                    "exibidos": len(seen_ids),
                }

        except Exception as exc:
            with self.lock:
                self.last_summary["ok"] = False
                self.last_summary["erro"] = str(exc)
            print(f"[GTFS] Erro ao consultar API: {exc}")

        self._recompute_1hz()

    def _compute_effective_speed_ms(self, mem: dict) -> float:
        """
        Combina velocidade instantanea do GPS com a velocidade media real percorrida na avenida.
        Na descida rapida do Viaduto Emilio Baungart (dir=0, vindo do NorteShopping), reage
        mais rapido a aceleracoes para nao atrasar o alerta. Se parado (< 3 km/h), retorna 0.
        """
        v_gps = mem["v_gps_ms"]
        if v_gps < 0.8:
            return 0.0
        v_real = mem["v_real_ms"]
        did = mem.get("direction_id")
        raw_signed = mem.get("raw_signed_m")
        em_descida_viaduto = (
            did == 0
            and mem.get("on_corridor")
            and raw_signed is not None
            and -1600.0 <= raw_signed <= 20.0
        )
        if v_real is not None and v_real >= 0.5:
            if em_descida_viaduto:
                return min(20.0, 0.70 * v_gps + 0.30 * max(v_real, v_gps * 0.85))
            return min(19.0, 0.55 * v_gps + 0.45 * v_real)
        return min(20.0, v_gps)

    def _recompute_1hz(self):
        """
        Executa a cada 1 segundo: projeta todos os onibus e avioes ao vivo a 1 Hz
        e arbitra o display OLED + LED + buzzer do Arduino!
        """
        flights_now = self.flights.recompute_1hz()
        flight_snap = self.flights.snapshot()
        now_local = time.time()
        srv_now = self._server_now()

        with self.lock:
            cfg = dict(self.config)
            alerta_m = float(cfg["alerta_metros"])
            urgente_m = float(cfg["urgente_metros"])
            comp_fator = float(cfg.get("compensacao_lag", 95)) / 100.0
            filtro_sent = cfg.get("filtro_sentido", "AMBOS")
            limite = int(cfg.get("limite_sem_filtro", 120))
            filtro_linha = (cfg.get("filtro_linha") or "").strip()
            home_lat = float(cfg["home_lat"])
            home_lon = float(cfg["home_lon"])
            silenciar = bool(cfg["silenciar_buzzer"])
            passaram = int(self.state["passaram_hoje"])

            if self.last_feed_hdr_ts:
                self.last_summary["feed_lag_s"] = max(0, int(round(srv_now - self.last_feed_hdr_ts)))

            veiculos = []

            for vid, mem in self.vehicles_mem.items():
                age_s = max(0.0, min(95.0, srv_now - mem["v_ts"]))
                v_eff_ms = self._compute_effective_speed_ms(mem)
                v_gps_kmh = int(round(mem["v_gps_ms"] * 3.6))
                v_real_kmh = int(round(mem["v_real_ms"] * 3.6)) if mem["v_real_ms"] is not None else v_gps_kmh

                # Horizonte amortecido: linear ate 32s, amortecimento suave acima de 32s
                if age_s <= 32.0:
                    eff_dt = age_s * comp_fator
                else:
                    eff_dt = (32.0 + (age_s - 32.0) * 0.65) * comp_fator

                advance_m = min(v_eff_ms * eff_dt, 680.0) if v_eff_ms > 0 else 0.0

                did = mem["direction_id"]
                dmeta = DIR_META.get(did, {"code": "DESCONHECIDO", "nome": "Indefinido", "curto": "Indef.", "oled": "", "cor": "#94a3b8"})

                if mem["on_corridor"] and did in (0, 1) and mem["raw_s"] is not None and self.corridor.has_home_on_corridor(did):
                    max_s = self.corridor.total_length(did)
                    est_s = max(0.0, min(max_s, mem["raw_s"] + advance_m))
                    est_signed_m = est_s - self.corridor.home_s[did]
                    raw_signed_m = mem["raw_signed_m"]
                    est_lat, est_lon, est_brg = self.corridor.point_at(did, est_s)
                    dist_m = abs(est_signed_m)

                    # Deteccao de passagem em tempo real (1 Hz) quando o onibus em movimento cruza 0m!
                    pode_contar = (now_local - mem["last_counted_ts"]) > 600.0
                    if (
                        pode_contar
                        and raw_signed_m is not None
                        and -420.0 <= raw_signed_m <= 15.0
                        and mem["v_gps_ms"] >= 3.5
                        and est_signed_m >= 25.0
                    ):
                        self._register_pass_locked(vid, mem, 0.0, now_local)
                        mem["last_counted_ts"] = now_local
                        mem["passed_recently_ts"] = now_local
                        mem["entered_zone"] = False

                    if est_signed_m < 0.0:
                        tend_code = "APROX"
                        if v_gps_kmh <= 2:
                            tend_txt, tend_cor = "No sinal/ponto (aprox.)", "#fbbf24"
                        else:
                            tend_txt, tend_cor = "Aproximando", "#4ade80"
                    else:
                        tend_code = "AFAST"
                        tend_txt, tend_cor = "Passou / Afastando", "#f87171"

                    # ETA preciso ao longo da via (usando velocidade real suavizada, min 18 km/h)
                    vel_eta_kmh = max(v_eff_ms * 3.6, 18.0) if v_eff_ms > 0 else 18.0
                    eta_min = max(1, int(round((dist_m / 1000.0) / vel_eta_kmh * 60.0))) if est_signed_m < 0 else 0
                else:
                    # Fora do corredor de 10 km da Av. Dom Helder Camara
                    est_brg = mem["bearing"]
                    if est_brg is not None and advance_m > 0:
                        est_lat, est_lon = avancar_coordenada(mem["raw_lat"], mem["raw_lon"], est_brg, min(advance_m, 300.0))
                    else:
                        est_lat, est_lon = mem["raw_lat"], mem["raw_lon"]
                    dist_m = dist_metros(home_lat, home_lon, est_lat, est_lon)
                    raw_signed_m = None
                    est_signed_m = None
                    # Para linha 371 (eixo Oeste<->Leste: Praca Seca <-> Centro), classifica sem ambiguidade fora do corredor
                    if "371" in filtro_linha.upper() and did in (0, 1):
                        if did == 0:  # Vindo do NorteShopping/Praca Seca (Oeste -> Leste)
                            tend_code = "APROX" if est_lon < home_lon else "AFAST"
                        else:         # Indo p/ NorteShopping/Praca Seca (Leste -> Oeste)
                            tend_code = "APROX" if est_lon > home_lon else "AFAST"
                    else:
                        tend_code = mem["fallback_trend"]
                    tmap = {
                        "APROX": ("Aproximando", "#4ade80"),
                        "AFAST": ("Afastando", "#f87171"),
                        "PARADO": ("Parado", "#fbbf24"),
                        "ESTAVEL": ("Rastreando", "#94a3b8"),
                    }
                    tend_txt, tend_cor = tmap.get(tend_code, ("Rastreando", "#94a3b8"))
                    vel_eta_kmh = max(v_gps_kmh, 18)
                    eta_min = max(1, int(round((dist_m * 1.25 / 1000.0) / vel_eta_kmh * 60.0))) if tend_code == "APROX" else 0

                recem_passou = (now_local - mem["passed_recently_ts"]) < 150.0
                sentido_permitido = (
                    filtro_sent == "AMBOS"
                    or (filtro_sent == "VINDO_NS" and did == 0)
                    or (filtro_sent == "INDO_NS" and did == 1)
                )

                # Condicao de alerta de proximidade
                if mem["on_corridor"] and est_signed_m is not None:
                    em_alerta = (
                        sentido_permitido
                        and not recem_passou
                        and (-alerta_m <= est_signed_m <= 25.0)
                    )
                else:
                    em_alerta = (
                        sentido_permitido
                        and not recem_passou
                        and dist_m <= alerta_m
                        and (tend_code != "AFAST" or dist_m <= 80.0)
                    )

                hora_gps = datetime.fromtimestamp(mem["v_ts"], tz=FUSO_RIO).strftime("%H:%M:%S")

                veiculos.append({
                    "id": vid,
                    "linha": mem["linha"],
                    "prefixo": mem["prefixo"],
                    "direction_id": did,
                    "sentido_code": dmeta["code"],
                    "sentido_nome": dmeta["nome"],
                    "sentido_curto": dmeta["curto"],
                    "sentido_oled": dmeta["oled"],
                    "sentido_cor": dmeta["cor"],
                    "sentido_permitido": sentido_permitido,
                    "on_corridor": mem["on_corridor"],
                    "lat": round(est_lat, 6),
                    "lon": round(est_lon, 6),
                    "raw_lat": round(mem["raw_lat"], 6),
                    "raw_lon": round(mem["raw_lon"], 6),
                    "vel": v_gps_kmh,
                    "vel_media": v_real_kmh,
                    "bearing": round(est_brg, 1) if est_brg is not None else None,
                    "idade_s": int(round(age_s)),
                    "avanco_m": int(round(advance_m)),
                    "hora": hora_gps,
                    "dist_m": round(dist_m, 1),
                    "raw_dist_m": round(abs(raw_signed_m), 1) if raw_signed_m is not None else round(mem["raw_hav_m"], 1),
                    "signed_m": round(est_signed_m, 1) if est_signed_m is not None else None,
                    "eta_min": eta_min,
                    "tendencia_code": tend_code,
                    "tendencia": tend_txt,
                    "cor_tend": tend_cor,
                    "em_alerta": em_alerta,
                    "recem_passou": recem_passou,
                })

            veiculos.sort(key=lambda x: x["dist_m"])
            total = len(veiculos)
            if not filtro_linha and len(veiculos) > limite:
                veiculos = veiculos[:limite]
            self.last_vehicles = veiculos
            self.last_summary["total"] = total
            self.last_summary["exibidos"] = len(veiculos)

            # Resumo separado por sentido (mais proximo aproximando de cada lado!)
            def best_approaching(target_did: int):
                cands = [
                    v for v in veiculos
                    if v["direction_id"] == target_did
                    and not v["recem_passou"]
                    and (v["tendencia_code"] == "APROX" or v["em_alerta"])
                ]
                return cands[0] if cands else None

            self.dir_summary = {
                "dir_0": best_approaching(0),
                "dir_1": best_approaching(1),
            }

            # ============== ARBITRAGEM ONIBUS 371 + AVIOES PARA O OLED ==============
            filtrados = [v for v in veiculos if v["sentido_permitido"]]
            modo_oled = cfg.get("modo_oled", "MISTO")
            apitar_aviao = bool(cfg.get("apitar_aviao", True))
            av_passaram = int(flight_snap["passaram_hoje"])

            bus_alertando = [v for v in filtrados if v["em_alerta"]]
            bus_aprox = [v for v in filtrados if not v["recem_passou"] and v["tendencia_code"] == "APROX"]
            av_alertando = [f for f in flights_now if f["em_alerta"]]
            av_proximo = flights_now[0] if flights_now else None

            passou_foco = None
            if self.last_pass_focus_vid and (now_local - self.last_pass_focus_ts) <= 75.0:
                for v in filtrados:
                    if v["id"] == self.last_pass_focus_vid and v["dist_m"] <= 850.0:
                        passou_foco = v
                        break

            def montar_pacote_aviao(voo: dict | None, forcar_alerta: int | None = None) -> tuple[dict, str]:
                if voo is None:
                    prev = {
                        "modo": "AVIAO",
                        "callsign": "WAIT",
                        "dist_m": -1,
                        "alt_m": 0,
                        "vel_kmh": 0,
                        "passaram": av_passaram,
                        "alerta": 0,
                        "modelo": "---",
                        "rota": "---",
                        "dir": "--",
                        "elev_deg": 0,
                    }
                else:
                    if forcar_alerta is not None:
                        al = forcar_alerta
                    elif voo["em_alerta"]:
                        al = 5 if (silenciar or not apitar_aviao) else 4
                    else:
                        al = 0
                    prev = {
                        "modo": "AVIAO",
                        "callsign": str(voo["callsign"])[:9],
                        "dist_m": int(round(voo["dist_m"])),
                        "alt_m": int(voo["alt_m"]),
                        "vel_kmh": int(voo["vel_kmh"]),
                        "passaram": av_passaram,
                        "alerta": al,
                        "modelo": str(voo["icao_type"] or "AVIAO")[:7],
                        "rota": str(voo["rota_curta"] or "---")[:8],
                        "dir": str(voo["dir_sigla"] or "--")[:3],
                        "elev_deg": int(voo["elev_deg"]),
                    }
                line = (
                    f"A|{prev['callsign']}|{prev['dist_m']}|{prev['alt_m']}|{prev['vel_kmh']}|"
                    f"{prev['passaram']}|{prev['alerta']}|{prev['modelo']}|{prev['rota']}|"
                    f"{prev['dir']}|{prev['elev_deg']}"
                )
                return prev, line

            # 1) Testes manuais (Onibus ou Aviao)
            if now_local < self.test_flight_until:
                al_test = 5 if silenciar else 4
                preview, serial_line = montar_pacote_aviao({
                    "callsign": "TESTE",
                    "dist_m": 1850,
                    "alt_m": 820,
                    "vel_kmh": 340,
                    "icao_type": "A320",
                    "rota_curta": "GRU>GIG",
                    "dir_sigla": "NE",
                    "elev_deg": 24,
                    "em_alerta": True,
                }, forcar_alerta=al_test)
            elif now_local < self.test_alert_until:
                alerta_lvl = 3 if silenciar else 2
                preview = {
                    "modo": "ONIBUS",
                    "estado": "TESTE",
                    "dist_m": 120,
                    "vel_kmh": 35,
                    "eta_min": 1,
                    "passaram": passaram,
                    "alerta": alerta_lvl,
                    "prefixo": "TESTE",
                    "prox_m": -1,
                    "ativos": len(veiculos),
                    "sentido": ">CTR",
                }
                serial_line = (
                    f"D|{preview['estado']}|{preview['dist_m']}|{preview['vel_kmh']}|"
                    f"{preview['eta_min']}|{preview['passaram']}|{preview['alerta']}|"
                    f"{preview['prefixo']}|{preview['prox_m']}|{preview['ativos']}|{preview['sentido']}"
                )
            else:
                mostrar_aviao = False
                if modo_oled == "SO_AVIOES":
                    mostrar_aviao = True
                elif modo_oled == "MISTO":
                    if bus_alertando:
                        mostrar_aviao = False
                    elif av_alertando:
                        mostrar_aviao = True
                    elif passou_foco is not None:
                        mostrar_aviao = False
                    elif av_proximo is not None and av_proximo["dist_m"] <= max(80000.0, float(cfg.get("alerta_aviao_m", 10000)) * 2.0):
                        # Modo calmo: alterna 8s Onibus 371 / 5s Aviao mais proximo
                        mostrar_aviao = (int(now_local) % 13) >= 8

                if mostrar_aviao:
                    alvo_av = av_alertando[0] if av_alertando else av_proximo
                    preview, serial_line = montar_pacote_aviao(alvo_av)
                elif not filtrados:
                    preview = {
                        "modo": "ONIBUS",
                        "estado": "WAIT",
                        "dist_m": -1,
                        "vel_kmh": 0,
                        "eta_min": 0,
                        "passaram": passaram,
                        "alerta": 0,
                        "prefixo": "---",
                        "prox_m": -1,
                        "ativos": len(veiculos),
                        "sentido": "",
                    }
                    serial_line = (
                        f"D|{preview['estado']}|{preview['dist_m']}|{preview['vel_kmh']}|"
                        f"{preview['eta_min']}|{preview['passaram']}|{preview['alerta']}|"
                        f"{preview['prefixo']}|{preview['prox_m']}|{preview['ativos']}|{preview['sentido']}"
                    )
                else:
                    prox_m = int(round(bus_aprox[0]["dist_m"])) if bus_aprox else -1
                    if bus_alertando:
                        alvo = bus_alertando[0]
                        d_int = int(round(alvo["dist_m"]))
                        alerta_lvl = 3 if silenciar else (2 if d_int <= urgente_m else 1)
                        preview = {
                            "modo": "ONIBUS",
                            "estado": "PERTO",
                            "dist_m": d_int,
                            "vel_kmh": int(alvo["vel"]),
                            "eta_min": int(alvo["eta_min"]),
                            "passaram": passaram,
                            "alerta": alerta_lvl,
                            "prefixo": str(alvo["prefixo"])[:8],
                            "prox_m": prox_m,
                            "ativos": len(veiculos),
                            "sentido": alvo["sentido_oled"],
                        }
                    elif passou_foco is not None:
                        preview = {
                            "modo": "ONIBUS",
                            "estado": "PASSOU",
                            "dist_m": int(round(passou_foco["dist_m"])),
                            "vel_kmh": int(passou_foco["vel"]),
                            "eta_min": 0,
                            "passaram": passaram,
                            "alerta": 0,
                            "prefixo": str(passou_foco["prefixo"])[:8],
                            "prox_m": prox_m,
                            "ativos": len(veiculos),
                            "sentido": passou_foco["sentido_oled"],
                        }
                    elif bus_aprox:
                        alvo = bus_aprox[0]
                        preview = {
                            "modo": "ONIBUS",
                            "estado": "APROX",
                            "dist_m": int(round(alvo["dist_m"])),
                            "vel_kmh": int(alvo["vel"]),
                            "eta_min": int(alvo["eta_min"]),
                            "passaram": passaram,
                            "alerta": 0,
                            "prefixo": str(alvo["prefixo"])[:8],
                            "prox_m": prox_m,
                            "ativos": len(veiculos),
                            "sentido": alvo["sentido_oled"],
                        }
                    else:
                        alvo = filtrados[0]
                        preview = {
                            "modo": "ONIBUS",
                            "estado": alvo["tendencia_code"],
                            "dist_m": int(round(alvo["dist_m"])),
                            "vel_kmh": int(alvo["vel"]),
                            "eta_min": int(alvo["eta_min"]),
                            "passaram": passaram,
                            "alerta": 0,
                            "prefixo": str(alvo["prefixo"])[:8],
                            "prox_m": -1,
                            "ativos": len(veiculos),
                            "sentido": alvo["sentido_oled"],
                        }
                    serial_line = (
                        f"D|{preview['estado']}|{preview['dist_m']}|{preview['vel_kmh']}|"
                        f"{preview['eta_min']}|{preview['passaram']}|{preview['alerta']}|"
                        f"{preview['prefixo']}|{preview['prox_m']}|{preview['ativos']}|{preview['sentido']}"
                    )

            self.oled_preview = preview

        self.arduino.send_data_line(serial_line)

    def _poll_loop(self):
        self.fetch_once(force=True)
        while not self._stop.is_set():
            cfg = self.get_config()
            intervalo = max(2.0, float(cfg.get("intervalo_poll_s", 3)))
            triggered = self._force_poll.wait(intervalo)
            if self._stop.is_set():
                break
            force = False
            if triggered:
                self._force_poll.clear()
                force = True
            self.fetch_once(force=force)

    def _tick_loop(self):
        """Loop de alta precisao a 1 Hz: atualiza distancias de onibus + avioes e OLED todo segundo."""
        while not self._stop.is_set():
            self._stop.wait(1.0)
            if self._stop.is_set():
                break
            now = time.time()
            if self.test_alert_until > 0 and now >= self.test_alert_until:
                self.test_alert_until = 0.0
            if self.test_flight_until > 0 and now >= self.test_flight_until:
                self.test_flight_until = 0.0
            self._recompute_1hz()

    def snapshot(self) -> dict:
        voos_snap = self.flights.snapshot()
        with self.lock:
            return {
                "ok": self.last_summary["ok"],
                "erro": self.last_summary["erro"],
                "atualizado_em": self.last_summary["atualizado_em"],
                "feed_hora": self.last_summary["feed_hora"],
                "feed_lag_s": self.last_summary["feed_lag_s"],
                "clock_offset_s": self.last_summary["clock_offset_s"],
                "total": self.last_summary["total"],
                "exibidos": self.last_summary["exibidos"],
                "veiculos": list(self.last_vehicles),
                "dir_summary": dict(self.dir_summary),
                "voos_data": voos_snap,
                "config": _config_publica(self.config),
                "oled": dict(self.oled_preview),
                "passaram_hoje": self.state["passaram_hoje"],
                "historico": list(self.state["historico"][:30]),
                "arduino": self.arduino.status_dict(),
                "em_teste": time.time() < self.test_alert_until or time.time() < self.test_flight_until,
                "corridor_loaded": self.corridor.loaded,
            }


# =============================================================================
# SERVIDOR WEB LOCAL (FLASK + MAPA LEAFLET 2 PISTAS + PAINEL ARDUINO 1HZ)
# =============================================================================
app = Flask(__name__)
engine = RadarEngine()

DASHBOARD_HTML = r"""<!DOCTYPE html>
<html lang="pt-BR">
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0" />
  <title>Radar 371 + Aviões ADS-B (Alta Precisão 1Hz) — Rio de Janeiro</title>
  <link rel="stylesheet" href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css" />
  <style>
    :root {
      --bg: #0b1120;
      --panel: #131c31;
      --card: #1b2742;
      --border: #2a3a5c;
      --text: #f1f5f9;
      --muted: #94a3b8;
      --accent: #38bdf8;
      --green: #22c55e;
      --red: #ef4444;
      --amber: #f59e0b;
    }
    * { box-sizing: border-box; }
    body {
      margin: 0;
      font-family: system-ui, -apple-system, Segoe UI, Roboto, sans-serif;
      background: var(--bg);
      color: var(--text);
      min-height: 100vh;
      display: flex;
      flex-direction: column;
    }
    header {
      background: var(--panel);
      border-bottom: 1px solid var(--border);
      padding: 11px 18px;
      display: flex;
      flex-wrap: wrap;
      align-items: center;
      justify-content: space-between;
      gap: 12px;
    }
    .title-group h1 {
      margin: 0;
      font-size: 17px;
      display: flex;
      align-items: center;
      gap: 8px;
    }
    .title-group small { color: var(--muted); font-size: 12px; }
    .badges { display: flex; flex-wrap: wrap; align-items: center; gap: 8px; }
    .mode-switch {
      display: inline-flex;
      align-items: center;
      background: #0b1120;
      border: 1px solid var(--border);
      border-radius: 10px;
      padding: 3px;
      gap: 4px;
    }
    .mode-btn {
      background: transparent;
      color: var(--muted);
      border: 1px solid transparent;
      border-radius: 7px;
      padding: 6px 12px;
      font-size: 12px;
      font-weight: 700;
      cursor: pointer;
      transition: all 0.15s ease;
    }
    .mode-btn:hover { color: var(--text); background: #17213a; }
    .mode-btn.active-bus { background: #1d4ed8; color: #fff; border-color: #60a5fa; box-shadow: 0 0 10px rgba(37, 99, 235, 0.45); }
    .mode-btn.active-air { background: #7e22ce; color: #fff; border-color: #d8b4fe; box-shadow: 0 0 10px rgba(147, 51, 234, 0.45); }
    .mode-btn.active-mix { background: #0f766e; color: #fff; border-color: #5eead4; box-shadow: 0 0 10px rgba(13, 148, 136, 0.45); }
    .dir-strip.cols-2 { grid-template-columns: 1fr 1fr; }
    .dir-strip.cols-1 { grid-template-columns: 1fr; }
    .radar-card.alert-av { border-color: #d946ef; background: #2b1238; }
    .pill {
      display: inline-flex;
      align-items: center;
      gap: 6px;
      padding: 5px 10px;
      border-radius: 999px;
      font-size: 12px;
      font-weight: 600;
      background: var(--card);
      border: 1px solid var(--border);
    }
    .dot { width: 8px; height: 8px; border-radius: 50%; background: var(--muted); }
    .dot.ok { background: var(--green); box-shadow: 0 0 8px var(--green); }
    .dot.err { background: var(--red); box-shadow: 0 0 8px var(--red); }

    main {
      display: grid;
      grid-template-columns: 1fr 380px;
      gap: 14px;
      padding: 14px;
      flex: 1;
      min-height: 0;
    }
    @media (max-width: 1040px) { main { grid-template-columns: 1fr; } }

    .map-shell {
      display: flex;
      flex-direction: column;
      background: var(--panel);
      border: 1px solid var(--border);
      border-radius: 12px;
      overflow: hidden;
      min-height: 580px;
    }
    .map-toolbar {
      padding: 9px 14px;
      background: #17213a;
      border-bottom: 1px solid var(--border);
      display: flex;
      flex-wrap: wrap;
      align-items: center;
      justify-content: space-between;
      gap: 8px;
      font-size: 12px;
    }
    .dir-strip {
      display: grid;
      grid-template-columns: 1fr 1fr 1fr;
      gap: 8px;
      padding: 8px 12px;
      background: #0f172a;
      border-bottom: 1px solid var(--border);
    }
    @media (max-width: 900px) { .dir-strip { grid-template-columns: 1fr; } }
    .dir-card {
      background: var(--card);
      border: 1px solid var(--border);
      border-left: 4px solid var(--accent);
      border-radius: 8px;
      padding: 8px 10px;
      font-size: 12px;
      cursor: pointer;
    }
    .dir-card.vindo { border-left-color: var(--amber); }
    .dir-card.indo { border-left-color: var(--accent); }
    .dir-card.aviao { border-left-color: #c084fc; }
    .dir-card.alert { border-color: var(--red); background: #2c1522; }
    .dir-card.alert-av { border-color: #d946ef; background: #2b1238; }
    .dir-card .dir-top {
      display: flex;
      justify-content: space-between;
      align-items: center;
      margin-bottom: 3px;
    }
    .dir-dist { font-size: 18px; font-weight: 800; }

    #map { flex: 1; min-height: 440px; width: 100%; }
    .radar-footer {
      padding: 10px 14px;
      background: #0d1527;
      border-top: 1px solid var(--border);
      font-size: 12px;
    }
    .radar-cards { display: flex; flex-wrap: wrap; gap: 8px; margin-top: 7px; }
    .radar-card {
      background: var(--card);
      border: 1px solid var(--border);
      border-radius: 8px;
      padding: 7px 10px;
      min-width: 205px;
      cursor: pointer;
    }
    .radar-card:hover { border-color: var(--accent); }
    .radar-card.alert { border-color: var(--red); background: #2c1522; }

    .sidebar { display: flex; flex-direction: column; gap: 12px; }
    .box {
      background: var(--panel);
      border: 1px solid var(--border);
      border-radius: 12px;
      padding: 13px;
    }
    .box h2 {
      margin: 0 0 9px 0;
      font-size: 12px;
      text-transform: uppercase;
      letter-spacing: 0.06em;
      color: var(--muted);
      display: flex;
      align-items: center;
      justify-content: space-between;
    }

    /* Espelho fiel do OLED Amarelo + Azul */
    .oled-frame {
      background: #04070d;
      border: 3px solid #334155;
      border-radius: 10px;
      padding: 8px 10px;
      font-family: "Consolas", "Courier New", monospace;
      box-shadow: inset 0 0 18px rgba(0, 0, 0, 0.9);
      user-select: none;
    }
    .oled-yellow {
      color: #fde047;
      display: flex;
      justify-content: space-between;
      font-size: 13px;
      font-weight: 700;
      border-bottom: 1px solid #fde047;
      padding-bottom: 4px;
      margin-bottom: 6px;
    }
    .oled-yellow.alert-flash {
      background: #fde047;
      color: #04070d;
      padding: 2px 6px;
      border-radius: 3px;
      justify-content: center;
      animation: blinkBanner 0.55s steps(1) infinite;
    }
    @keyframes blinkBanner { 50% { background: #04070d; color: #fde047; } }
    .oled-blue { color: #38bdf8; text-align: center; }
    .oled-dist {
      font-size: 34px;
      font-weight: 800;
      line-height: 1.1;
      margin: 3px 0;
      text-shadow: 0 0 10px rgba(56, 189, 248, 0.45);
    }
    .oled-sub { display: flex; justify-content: space-between; font-size: 12px; margin-top: 4px; }
    .hw-indicators { display: flex; gap: 8px; margin-top: 9px; }
    .hw-chip {
      flex: 1;
      background: var(--card);
      border: 1px solid var(--border);
      border-radius: 8px;
      padding: 6px 9px;
      font-size: 12px;
      display: flex;
      align-items: center;
      justify-content: space-between;
    }
    .led-bulb {
      width: 12px;
      height: 12px;
      border-radius: 50%;
      background: #451a1a;
      border: 1px solid #7f1d1d;
    }
    .led-bulb.on {
      background: #ef4444;
      box-shadow: 0 0 12px #ef4444;
      animation: blinkLed 0.4s infinite;
    }
    @keyframes blinkLed { 50% { opacity: 0.2; } }

    .counter-row { display: flex; align-items: baseline; justify-content: space-between; margin-bottom: 8px; }
    .counter-num { font-size: 34px; font-weight: 800; color: var(--green); line-height: 1; }

    .controls-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 8px; }
    label.field {
      display: flex;
      flex-direction: column;
      gap: 4px;
      font-size: 12px;
      color: var(--muted);
    }
    input[type="text"], select {
      background: var(--card);
      color: var(--text);
      border: 1px solid var(--border);
      border-radius: 6px;
      padding: 6px 8px;
      font-size: 12px;
    }
    input[type="range"] { width: 100%; accent-color: var(--accent); }
    button {
      background: #2563eb;
      color: #fff;
      border: none;
      border-radius: 7px;
      padding: 7px 10px;
      font-size: 12px;
      font-weight: 600;
      cursor: pointer;
    }
    button:hover { filter: brightness(1.12); }
    button.sec { background: #334155; }
    button.danger { background: #dc2626; }
    button.warn { background: #d97706; }
    button.ok { background: #16a34a; }
    .btn-row { display: flex; flex-wrap: wrap; gap: 8px; margin-top: 9px; }
    .btn-row button { flex: 1; min-width: 110px; }

    .history-list {
      max-height: 165px;
      overflow-y: auto;
      display: flex;
      flex-direction: column;
      gap: 5px;
    }
    .hist-item {
      background: var(--card);
      border: 1px solid var(--border);
      border-radius: 7px;
      padding: 6px 9px;
      font-size: 12px;
      display: flex;
      justify-content: space-between;
      align-items: center;
      gap: 6px;
    }
    .hint { font-size: 11px; color: #94a3b8; line-height: 1.35; margin-top: 4px; }

    /* Marcadores do mapa */
    .bus-wrap {
      position: relative;
      display: flex;
      flex-direction: column;
      align-items: center;
      pointer-events: auto;
    }
    .bus-marker {
      position: relative;
      width: 34px;
      height: 34px;
      display: flex;
      align-items: center;
      justify-content: center;
    }
    .bus-body {
      width: 26px;
      height: 26px;
      border-radius: 50%;
      background: #2563eb;
      border: 2.5px solid #fff;
      box-shadow: 0 2px 8px rgba(0, 0, 0, 0.7);
      display: flex;
      align-items: center;
      justify-content: center;
      font-size: 13px;
      z-index: 2;
    }
    .bus-vindo { background: #ea580c; }
    .bus-indo { background: #0284c7; }
    .bus-alerta { background: #dc2626 !important; animation: pulseBus 0.65s infinite; box-shadow: 0 0 14px rgba(239, 68, 68, 0.95); }
    .bus-passou { background: #16a34a !important; }
    .bus-parado { background: #64748b !important; }
    @keyframes pulseBus { 0%, 100% { transform: scale(1); } 50% { transform: scale(1.2); } }
    .bus-arrow { position: absolute; inset: 0; pointer-events: none; z-index: 1; }
    .bus-arrow::after {
      content: "";
      position: absolute;
      top: -6px;
      left: 50%;
      transform: translateX(-50%);
      border-left: 6px solid transparent;
      border-right: 6px solid transparent;
      border-bottom: 9px solid #fde047;
      filter: drop-shadow(0 1px 2px rgba(0,0,0,0.8));
    }
    .bus-tag {
      margin-top: -1px;
      padding: 1px 6px;
      border-radius: 999px;
      font-size: 10px;
      font-weight: 700;
      white-space: nowrap;
      color: #fff;
      background: rgba(15, 23, 42, 0.92);
      border: 1.5px solid #475569;
      box-shadow: 0 1px 5px rgba(0,0,0,0.75);
      letter-spacing: 0.01em;
    }
    .bus-tag.vindo { border-color: #f59e0b; color: #fef3c7; }
    .bus-tag.indo { border-color: #38bdf8; color: #e0f2fe; }
    .bus-tag.alerta { background: #b91c1c; border-color: #fecaca; color: #fff; }
    .bus-tag.passou { background: #14532d; border-color: #86efac; color: #dcfce7; }

    .milestone-tag {
      padding: 1px 5px;
      border-radius: 4px;
      font-size: 10px;
      font-weight: 700;
      white-space: nowrap;
      background: rgba(15, 23, 42, 0.85);
      border: 1px solid #f59e0b;
      color: #fde68a;
      box-shadow: 0 1px 4px rgba(0,0,0,0.6);
      transform: translate(-50%, -50%);
    }
    .milestone-tag.indo { border-color: #38bdf8; color: #bae6fd; }

    .home-pin-wrap {
      display: flex;
      flex-direction: column;
      align-items: center;
      transform: translate(-50%, -88%);
    }
    .home-pin-badge {
      background: #0f172a;
      color: #fde047;
      border: 1.5px solid #fde047;
      border-radius: 6px;
      padding: 2px 6px;
      font-size: 10px;
      font-weight: 800;
      white-space: nowrap;
      box-shadow: 0 2px 6px rgba(0,0,0,0.75);
      margin-bottom: 1px;
    }
    .home-pin-icon {
      font-size: 26px;
      line-height: 26px;
      filter: drop-shadow(0 2px 4px rgba(0,0,0,0.9));
    }

    /* Marcadores de avioes (ADS-B) */
    .plane-wrap {
      display: flex;
      flex-direction: column;
      align-items: center;
      pointer-events: auto;
    }
    .plane-svg-box {
      width: 30px;
      height: 30px;
      display: flex;
      align-items: center;
      justify-content: center;
      filter: drop-shadow(0 2px 5px rgba(0,0,0,0.85));
    }
    .plane-tag {
      margin-top: -2px;
      padding: 1px 6px;
      border-radius: 999px;
      font-size: 10px;
      font-weight: 700;
      white-space: nowrap;
      background: rgba(30, 12, 48, 0.92);
      border: 1.5px solid #c084fc;
      color: #f3e8ff;
      box-shadow: 0 1px 5px rgba(0,0,0,0.75);
    }
    .plane-tag.alerta {
      background: #9333ea;
      border-color: #fde047;
      color: #fff;
      animation: pulseBus 0.8s infinite;
    }
    button.purple { background: #7e22ce; }
    .tab-row { display: flex; gap: 6px; margin-bottom: 8px; }
    .tab-btn { flex: 1; padding: 5px 8px; font-size: 11px; background: #1e293b; border: 1px solid #334155; }
    .tab-btn.active { background: #2563eb; border-color: #60a5fa; }

    .map-wrap-rel { position: relative; flex: 1; display: flex; flex-direction: column; min-height: 470px; }
    .map-legend {
      position: absolute;
      left: 10px;
      bottom: 12px;
      z-index: 650;
      background: rgba(11, 17, 32, 0.88);
      backdrop-filter: blur(6px);
      border: 1px solid #334155;
      border-radius: 8px;
      padding: 7px 10px;
      font-size: 11px;
      color: #e2e8f0;
      display: flex;
      flex-direction: column;
      gap: 4px;
      pointer-events: none;
    }
    .leg-row { display: flex; align-items: center; gap: 6px; }
    .leg-dot { width: 10px; height: 10px; border-radius: 50%; display: inline-block; }
  </style>
</head>
<body>
  <header>
    <div class="title-group">
      <h1>🚌✈️ Radar <span id="hdr-linha">371</span> + Aviões <span style="font-size:11px; background:#16a34a; padding:2px 7px; border-radius:99px;">1Hz AO VIVO</span></h1>
      <small id="hdr-home">Av. Dom Hélder Câmara — Del Castilho, Rio de Janeiro</small>
    </div>
    <div class="mode-switch" role="group" aria-label="Escolher modo do radar">
      <button type="button" class="mode-btn" id="btn-mode-bus" data-mode="SO_ONIBUS">🚌 Só Ônibus</button>
      <button type="button" class="mode-btn" id="btn-mode-air" data-mode="SO_AVIOES">✈️ Só Aviões</button>
      <button type="button" class="mode-btn" id="btn-mode-mix" data-mode="MISTO">🔀 Ambos</button>
    </div>
    <div class="badges">
      <span class="pill"><span id="dot-api" class="dot"></span><span id="txt-api">GPS Ônibus...</span></span>
      <span class="pill"><span id="dot-air" class="dot"></span><span id="txt-air">Aviões ADS-B...</span></span>
      <span class="pill"><span id="dot-ard" class="dot"></span><span id="txt-ard">Arduino: ...</span></span>
    </div>
  </header>

  <main>
    <section class="map-shell">
      <div class="map-toolbar">
        <div>
          <span id="status-line">Carregando pistas, ônibus e voos ao vivo...</span>
          <span id="feed-lag-badge" style="color:#94a3b8; margin-left:8px;"></span>
        </div>
        <div style="display:flex; align-items:center; gap:6px; flex-wrap:wrap;">
          <label id="wrap-chk-ghost" style="display:flex; align-items:center; gap:4px; cursor:pointer;">
            <input id="chk-raw-ghost" type="checkbox" checked /> Sombra GPS
          </label>
          <label id="wrap-chk-planes" style="display:flex; align-items:center; gap:4px; cursor:pointer; margin-right:4px;">
            <input id="chk-planes" type="checkbox" checked /> ✈️ Aviões
          </label>
          <button class="sec" id="btn-center">🏠 Meu Ponto</button>
          <button class="sec" id="btn-zoom-1k">🔍 1 km</button>
          <button class="purple" id="btn-sky">✈️ Céu do Rio</button>
          <button class="sec" id="btn-fit-all">🗺️ Enquadrar</button>
          <button class="sec" id="btn-unlock-pin">🔒 Mover Portaria</button>
          <button class="sec" id="btn-refresh">↻ Sync</button>
        </div>
      </div>

      <!-- RESUMO SEPARADO: 2 SENTIDOS DO 371 + AVIAO MAIS PROXIMO -->
      <div class="dir-strip">
        <div class="dir-card vindo" id="card-dir0">
          <div class="dir-top">
            <strong style="color:#fbbf24;">🟠 Vindo do NorteShopping (&gt;CTR)</strong>
            <span id="dir0-pref" style="color:#94a3b8;">---</span>
          </div>
          <div style="display:flex; justify-content:space-between; align-items:baseline;">
            <span class="dir-dist" id="dir0-dist">---</span>
            <span id="dir0-meta" style="color:#cbd5e1;">Aguardando...</span>
          </div>
        </div>
        <div class="dir-card indo" id="card-dir1">
          <div class="dir-top">
            <strong style="color:#38bdf8;">🔵 Indo p/ NorteShopping (&gt;NS)</strong>
            <span id="dir1-pref" style="color:#94a3b8;">---</span>
          </div>
          <div style="display:flex; justify-content:space-between; align-items:baseline;">
            <span class="dir-dist" id="dir1-dist">---</span>
            <span id="dir1-meta" style="color:#cbd5e1;">Aguardando...</span>
          </div>
        </div>
        <div class="dir-card aviao" id="card-plane">
          <div class="dir-top">
            <strong style="color:#d8b4fe;">✈️ Avião Mais Próximo</strong>
            <span id="plane-cs" style="color:#cbd5e1; font-weight:700;">---</span>
          </div>
          <div style="display:flex; justify-content:space-between; align-items:baseline;">
            <span class="dir-dist" id="plane-dist" style="color:#e9d5ff;">---</span>
            <span id="plane-meta" style="color:#cbd5e1;">Buscando voos...</span>
          </div>
        </div>
      </div>

      <div class="map-wrap-rel">
        <div id="map"></div>
        <div class="map-legend">
          <div class="leg-row"><span class="leg-dot" style="background:#ea580c;"></span> 371 Vindo NorteShopping (&gt;CTR)</div>
          <div class="leg-row"><span class="leg-dot" style="background:#0284c7;"></span> 371 Indo NorteShopping (&gt;NS)</div>
          <div class="leg-row"><span class="leg-dot" style="background:#d946ef;"></span> Avião ADS-B (baixa altitude)</div>
          <div class="leg-row"><span class="leg-dot" style="background:#dc2626;"></span> Em Alerta (LED + Buzzer)</div>
        </div>
      </div>
      <div class="radar-footer" id="radar-cards-wrap">
        Pistas da Av. Dom Hélder Câmara carregadas para o ponto de referência.
      </div>
    </section>

    <aside class="sidebar">
      <!-- ESPELHO DO OLED + LED + BUZZER -->
      <div class="box">
        <h2>
          <span>Display OLED (Ao Vivo 1 Hz)</span>
          <span id="ard-port-badge" style="color:#38bdf8;">COM?</span>
        </h2>
        <div class="oled-frame">
          <div id="oled-top" class="oled-yellow">
            <span id="oled-hdr-l">LINHA 371</span>
            <span id="oled-hdr-r">P:0</span>
          </div>
          <div class="oled-blue">
            <div id="oled-dist" class="oled-dist">---</div>
            <div class="oled-sub">
              <span id="oled-status">AGUARDANDO</span>
              <span id="oled-vel">0km/h</span>
            </div>
            <div class="oled-sub" style="opacity:0.85;">
              <span id="oled-pref">---</span>
              <span id="oled-right">Bus:0</span>
            </div>
          </div>
        </div>
        <div class="hw-indicators">
          <div class="hw-chip">
            <span>LED Vermelho (P8)</span>
            <span id="sim-led" class="led-bulb"></span>
          </div>
          <div class="hw-chip">
            <span>Buzzer (P7)</span>
            <strong id="sim-buzz" style="color:#94a3b8;">OFF</strong>
          </div>
        </div>
        <div class="btn-row">
          <button class="danger" id="btn-test">🔔 Testar 371</button>
          <button class="purple" id="btn-test-air">✈️ Testar Avião</button>
          <button class="sec" id="btn-mute">🔇 Silenciar</button>
        </div>
      </div>

      <!-- CONTADORES DE PASSAGENS (ONIBUS + AVIOES) -->
      <div class="box">
        <h2>
          <span>Passaram Hoje no Ponto</span>
          <button class="sec" id="btn-reset-cnt" style="padding:4px 8px; font-size:11px;">Zerar</button>
        </h2>
        <div class="counter-row">
          <div>
            <span class="counter-num" id="cnt-pass">0</span>
            <span style="font-size:11px; color:#94a3b8;"> 🚌 371</span>
          </div>
          <div>
            <span class="counter-num" id="cnt-air" style="color:#c084fc;">0</span>
            <span style="font-size:11px; color:#94a3b8;"> ✈️ aviões</span>
          </div>
        </div>
        <div class="tab-row">
          <button class="tab-btn active" id="tab-hist-bus">🚌 Histórico 371</button>
          <button class="tab-btn" id="tab-hist-air">✈️ Sobrevoos</button>
        </div>
        <div class="history-list" id="hist-list">
          <div style="color:#64748b; font-size:12px;">Nenhuma passagem registrada ainda hoje.</div>
        </div>
      </div>

      <!-- CONFIGURACOES DE PRECISAO -->
      <div class="box">
        <h2>Ajuste Fino (371 + Aviões)</h2>
        <div class="controls-grid">
          <label class="field">
            Linha
            <input id="inp-linha" type="text" value="371" />
          </label>
          <label class="field">
            Tipo de Buzzer
            <select id="sel-buzzer">
              <option value="passivo">Passivo (tone)</option>
              <option value="ativo">Ativo (5V fixo)</option>
            </select>
          </label>
        </div>
        <label class="field" style="margin-top:8px;">
          Modo do Display OLED
          <select id="sel-modo-oled">
            <option value="MISTO">Misto (371 + Aviões automático)</option>
            <option value="SO_ONIBUS">Só Ônibus 371</option>
            <option value="SO_AVIOES">Só Aviões ✈️</option>
          </select>
        </label>
        <label class="field" style="margin-top:8px;">
          Sentido do 371 monitorado
          <select id="sel-sentido">
            <option value="AMBOS">Ambos os sentidos (Vindo NS + Indo NS)</option>
            <option value="VINDO_NS">Só Vindo do NorteShopping (&gt;CTR)</option>
            <option value="INDO_NS">Só Indo para o NorteShopping (&gt;NS)</option>
          </select>
        </label>
        <label class="field" style="margin-top:9px;">
          <span>Raio Alerta 371: <strong id="lbl-raio" style="color:#f8fafc;">600 m</strong> <span style="font-size:11px; color:#94a3b8;">(urgente: <span id="lbl-urg">250 m</span>)</span></span>
          <input id="rng-raio" type="range" min="150" max="1500" step="25" value="600" />
        </label>
        <label class="field" style="margin-top:8px;">
          <span>Raio Alerta Aviões: <strong id="lbl-raio-air" style="color:#d8b4fe;">10.0 km</strong> <span style="font-size:11px; color:#94a3b8;">(alcance até 50 km)</span></span>
          <input id="rng-raio-air" type="range" min="1500" max="50000" step="500" value="10000" />
        </label>
        <label class="field" style="margin-top:8px;">
          <span>Altitude Máx. Alerta Aviões: <strong id="lbl-alt-air" style="color:#d8b4fe;">12.0 km</strong></span>
          <input id="rng-alt-air" type="range" min="1000" max="15000" step="500" value="12000" />
        </label>
        <label style="display:flex; align-items:center; gap:6px; margin-top:7px; font-size:12px; color:#cbd5e1; cursor:pointer;">
          <input id="chk-apitar-air" type="checkbox" checked /> Tocar alerta sonar no buzzer para aviões
        </label>
        <label class="field" style="margin-top:8px;">
          <span>Compensação atraso GPS (371): <strong id="lbl-comp" style="color:#38bdf8;">95%</strong></span>
          <input id="rng-comp" type="range" min="0" max="130" step="5" value="95" />
        </label>
        <div class="btn-row">
          <button class="ok" id="btn-save">Salvar Ajustes</button>
          <button class="sec" id="btn-reset-home">Ponto Padrão</button>
        </div>
      </div>
    </aside>
  </main>

  <script src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js"></script>
  <script>
    const DEFAULT_HOME = { lat: -22.881, lon: -43.272 };

    const ruasGoogle = L.tileLayer(
      "https://mt1.google.com/vt/lyrs=m&x={x}&y={y}&z={z}",
      { attribution: "Google Maps", maxZoom: 20 }
    );
    const hibridoGoogle = L.tileLayer(
      "https://mt1.google.com/vt/lyrs=y&x={x}&y={y}&z={z}",
      { attribution: "Google Satélite", maxZoom: 20 }
    );
    const mapaEscuro = L.tileLayer(
      "https://{s}.basemaps.cartocdn.com/dark_all/{z}/{x}/{y}{r}.png",
      { attribution: "CartoDB", maxZoom: 19 }
    );
    const sateliteEsri = L.tileLayer(
      "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}",
      { attribution: "Esri", maxZoom: 19 }
    );

    const mapa = L.map("map", {
      center: [DEFAULT_HOME.lat, DEFAULT_HOME.lon],
      zoom: 16,
      layers: [ruasGoogle],
    });
    L.control.layers({
      "Google Ruas (Detalhado)": ruasGoogle,
      "Google Satélite + Ruas": hibridoGoogle,
      "Mapa Escuro (Radar)": mapaEscuro,
      "Satélite (Esri)": sateliteEsri,
    }).addTo(mapa);

    const routeLayers = L.layerGroup().addTo(mapa);
    const milestoneLayers = L.layerGroup().addTo(mapa);

    async function carregarRotasEMarcos() {
      try {
        const rt = await fetch("/api/routes").then(r => r.json());
        routeLayers.clearLayers();
        milestoneLayers.clearLayers();

        if (rt.dir_0) {
          L.polyline(rt.dir_0, { color: "#ea580c", weight: 4, opacity: 0.55 }).addTo(routeLayers);
        }
        if (rt.dir_1) {
          L.polyline(rt.dir_1, { color: "#0284c7", weight: 4, opacity: 0.55 }).addTo(routeLayers);
        }
        if (rt.milestones) {
          for (const pt of (rt.milestones.dir_0 || [])) {
            L.marker([pt.lat, pt.lon], {
              interactive: false,
              icon: L.divIcon({
                className: "",
                html: `<div class="milestone-tag">-${pt.m}m (&gt;CTR)</div>`,
                iconSize: [0, 0],
              }),
            }).addTo(milestoneLayers);
          }
          for (const pt of (rt.milestones.dir_1 || [])) {
            L.marker([pt.lat, pt.lon], {
              interactive: false,
              icon: L.divIcon({
                className: "",
                html: `<div class="milestone-tag indo">-${pt.m}m (&gt;NS)</div>`,
                iconSize: [0, 0],
              }),
            }).addTo(milestoneLayers);
          }
        }
      } catch (e) {}
    }
    carregarRotasEMarcos();

    const iconeCasa = L.divIcon({
      className: "",
      html: `<div class="home-pin-wrap"><div class="home-pin-badge">MEU PONTO</div><div class="home-pin-icon">🏠</div></div>`,
      iconSize: [0, 0],
    });

    const pinoCasa = L.marker([DEFAULT_HOME.lat, DEFAULT_HOME.lon], {
      icon: iconeCasa,
      draggable: false,
      zIndexOffset: 900,
    }).addTo(mapa);

    // Anel externo: raio total de alerta (600m)
    const circuloAlerta = L.circle([DEFAULT_HOME.lat, DEFAULT_HOME.lon], {
      radius: 600,
      color: "#f59e0b",
      fillColor: "#f59e0b",
      fillOpacity: 0.08,
      weight: 2,
      dashArray: "7, 6",
    }).addTo(mapa);

    // Anel interno: zona urgente (250m)
    const circuloUrgente = L.circle([DEFAULT_HOME.lat, DEFAULT_HOME.lon], {
      radius: 250,
      color: "#ef4444",
      fillColor: "#ef4444",
      fillOpacity: 0.12,
      weight: 2,
    }).addTo(mapa);

    // Anel aereo: raio de alerta de avioes sobrevoando (padrao 10.0 km)
    const circuloAviao = L.circle([DEFAULT_HOME.lat, DEFAULT_HOME.lon], {
      radius: 10000,
      color: "#c084fc",
      fillColor: "#a855f7",
      fillOpacity: 0.03,
      weight: 1.5,
      dashArray: "8, 8",
    }).addTo(mapa);

    let modoAtual = "MISTO";
    function aplicarModoVisual(modo) {
      modoAtual = modo || "MISTO";
      const showBus = (modoAtual !== "SO_AVIOES");
      const showAir = (modoAtual !== "SO_ONIBUS");

      document.getElementById("btn-mode-bus").className = "mode-btn" + (modoAtual === "SO_ONIBUS" ? " active-bus" : "");
      document.getElementById("btn-mode-air").className = "mode-btn" + (modoAtual === "SO_AVIOES" ? " active-air" : "");
      document.getElementById("btn-mode-mix").className = "mode-btn" + (modoAtual === "MISTO" ? " active-mix" : "");
      document.getElementById("sel-modo-oled").value = modoAtual;

      const strip = document.querySelector(".dir-strip");
      strip.classList.toggle("cols-2", modoAtual === "SO_ONIBUS");
      strip.classList.toggle("cols-1", modoAtual === "SO_AVIOES");
      document.getElementById("card-dir0").style.display = showBus ? "" : "none";
      document.getElementById("card-dir1").style.display = showBus ? "" : "none";
      document.getElementById("card-plane").style.display = showAir ? "" : "none";

      document.getElementById("wrap-chk-ghost").style.display = showBus ? "flex" : "none";
      document.getElementById("wrap-chk-planes").style.display = (modoAtual === "MISTO") ? "flex" : "none";

      if (showBus) {
        if (!mapa.hasLayer(routeLayers)) routeLayers.addTo(mapa);
        if (!mapa.hasLayer(milestoneLayers)) milestoneLayers.addTo(mapa);
      } else {
        if (mapa.hasLayer(routeLayers)) mapa.removeLayer(routeLayers);
        if (mapa.hasLayer(milestoneLayers)) mapa.removeLayer(milestoneLayers);
      }
    }

    async function selecionarModo(modo, ajustarMapa = true) {
      aplicarModoVisual(modo);
      if (modo === "SO_ONIBUS") {
        abaHistorico = "BUS";
        document.getElementById("tab-hist-bus").classList.add("active");
        document.getElementById("tab-hist-air").classList.remove("active");
      } else if (modo === "SO_AVIOES") {
        abaHistorico = "AIR";
        document.getElementById("tab-hist-air").classList.add("active");
        document.getElementById("tab-hist-bus").classList.remove("active");
      }
      await postJson("/api/config", { modo_oled: modo });
      await atualizarEstado();
      if (ajustarMapa && cfgAtual) {
        if (modo === "SO_AVIOES") {
          mapa.fitBounds(circuloAviao.getBounds(), { padding: [30, 30], maxZoom: 12 });
        } else if (modo === "SO_ONIBUS") {
          mapa.setView([cfgAtual.home_lat, cfgAtual.home_lon], 16, { animate: true });
        }
      }
    }

    const estadoMap = new Map();
    const planesMap = new Map();
    let cfgAtual = null;
    let configCarregada = false;
    let dir0FocusId = null;
    let dir1FocusId = null;
    let planeFocusId = null;
    let pinDesbloqueado = false;
    let abaHistorico = "BUS";
    let ultimoDado = null;

    function esc(s) {
      return String(s ?? "").replace(/[&<>"']/g, c => ({
        "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;"
      }[c]));
    }

    function fmtDist(m, plus = false) {
      if (m === null || m === undefined || m < 0) return "---";
      const s = plus ? "+" : "";
      if (m < 1000) return `${s}${Math.round(m)} m`;
      return `${s}${(m / 1000).toFixed(2)} km`;
    }

    function criarIcone(v) {
      let cls = "bus-body";
      let tagCls = "bus-tag";
      if (v.em_alerta) {
        cls += " bus-alerta";
        tagCls += " alerta";
      } else if (v.recem_passou) {
        cls += " bus-passou";
        tagCls += " passou";
      } else if (v.vel === 0) {
        cls += " bus-parado";
        tagCls += (v.direction_id === 0 ? " vindo" : " indo");
      } else if (v.direction_id === 0) {
        cls += " bus-vindo";
        tagCls += " vindo";
      } else if (v.direction_id === 1) {
        cls += " bus-indo";
        tagCls += " indo";
      }

      const seta = (v.bearing !== null && v.bearing !== undefined)
        ? `<div class="bus-arrow" style="transform: rotate(${Math.round(v.bearing)}deg);"></div>`
        : "";

      const distLabel = fmtDist(v.dist_m, v.recem_passou);
      const tagTxt = `${distLabel} • ${v.vel}km/h`;

      return L.divIcon({
        className: "",
        html: `<div class="bus-wrap"><div class="bus-marker">${seta}<div class="${cls}">🚌</div></div><div class="${tagCls}">${esc(tagTxt)}</div></div>`,
        iconSize: [90, 50],
        iconAnchor: [45, 17],
      });
    }

    function popupHtml(v) {
      return `
        <b>Linha:</b> ${esc(v.linha)} • <b>${esc(v.prefixo)}</b><br>
        <b>Sentido:</b> ${esc(v.sentido_nome)}<br>
        <b>Distância AGORA (na pista):</b> <b>${fmtDist(v.dist_m)}</b><br>
        <b>Último GPS bruto (há ${v.idade_s}s):</b> ${fmtDist(v.raw_dist_m)} (+${v.avanco_m}m comp.)<br>
        <b>Velocidade:</b> ${v.vel} km/h (média pista: ${v.vel_media} km/h)<br>
        <b>Status:</b> ${esc(v.tendencia)} • Sinal ${esc(v.hora)}
      `;
    }

    function criarIconeAviao(f) {
      let cor = "#38bdf8"; // cruzeiro alto
      if (f.em_alerta) cor = "#ef4444";
      else if (f.alt_m < 1800) cor = "#e879f9";
      else if (f.alt_m < 4000) cor = "#c084fc";

      const trk = Math.round(f.track || 0);
      const tagCls = f.em_alerta ? "plane-tag alerta" : "plane-tag";
      const altTxt = f.alt_m >= 1000 ? `${(f.alt_m / 1000).toFixed(1)}km` : `${f.alt_m}m`;
      const tagTxt = `${f.callsign} • ${fmtDist(f.dist_m)} • ${altTxt}`;

      const svg = `<svg width="26" height="26" viewBox="0 0 24 24" style="transform: rotate(${trk}deg);"><path fill="${cor}" stroke="#0f172a" stroke-width="1.2" d="M21 16v-2l-8-5V3.5A1.5 1.5 0 0 0 11.5 2 1.5 1.5 0 0 0 10 3.5V9l-8 5v2l8-2.5V19l-2 1.5V22l3.5-1 3.5 1v-1.5L13 19v-5.5l8 2.5z"/></svg>`;
      return L.divIcon({
        className: "",
        html: `<div class="plane-wrap"><div class="plane-svg-box">${svg}</div><div class="${tagCls}">${esc(tagTxt)}</div></div>`,
        iconSize: [140, 46],
        iconAnchor: [70, 15],
      });
    }

    function popupAviaoHtml(f) {
      return `
        <b>✈️ ${esc(f.callsign)}</b> — ${esc(f.airline)}<br>
        <b>Aeronave:</b> ${esc(f.modelo)} ${f.reg ? "(" + esc(f.reg) + ")" : ""}<br>
        <b>Rota:</b> ${esc(f.rota_longa)}<br>
        <b>Distância da casa:</b> <b>${fmtDist(f.dist_m)}</b> • <b>Altitude:</b> ${f.alt_m} m (${f.alt_ft} ft)<br>
        <b>Velocidade:</b> ${f.vel_kmh} km/h • ${esc(f.v_trend)}<br>
        <b>👁️ Do seu ponto:</b> olhe para <b>${esc(f.dir_nome)} (${esc(f.dir_sigla)})</b> a <b>${f.elev_deg}°</b> acima do horizonte<br>
        <span style="color:#64748b; font-size:11px;">Fonte: ${esc(f.fonte)} (sinal há ${f.idade_s}s)</span>
      `;
    }

    function loopAnimacao() {
      for (const st of estadoMap.values()) {
        st.curLat += (st.alvoLat - st.curLat) * 0.2;
        st.curLon += (st.alvoLon - st.curLon) * 0.2;
        st.marker.setLatLng([st.curLat, st.curLon]);
      }
      for (const st of planesMap.values()) {
        st.curLat += (st.alvoLat - st.curLat) * 0.22;
        st.curLon += (st.alvoLon - st.curLon) * 0.22;
        st.marker.setLatLng([st.curLat, st.curLon]);
      }
      requestAnimationFrame(loopAnimacao);
    }
    requestAnimationFrame(loopAnimacao);

    async function postJson(url, body) {
      const r = await fetch(url, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(body || {}),
      });
      return r.json();
    }

    // Modo seguro de arrastar/mover o pino da portaria (sem cliques acidentais!)
    const btnUnlockPin = document.getElementById("btn-unlock-pin");
    function setPinUnlock(unlocked) {
      pinDesbloqueado = unlocked;
      if (unlocked) {
        pinoCasa.dragging.enable();
        btnUnlockPin.textContent = "🔓 Arraste a 🏠 ou clique";
        btnUnlockPin.className = "warn";
      } else {
        pinoCasa.dragging.disable();
        btnUnlockPin.textContent = "🔒 Mover Portaria";
        btnUnlockPin.className = "sec";
      }
    }
    btnUnlockPin.addEventListener("click", () => setPinUnlock(!pinDesbloqueado));

    async function salvarNovaPortaria(lat, lng) {
      await postJson("/api/config", {
        home_lat: lat,
        home_lon: lng,
        home_label: `Ponto personalizado (${lat.toFixed(5)}, ${lng.toFixed(5)})`,
      });
      setPinUnlock(false);
      await carregarRotasEMarcos();
      atualizarEstado();
    }

    pinoCasa.on("dragend", (e) => {
      const pos = e.target.getLatLng();
      salvarNovaPortaria(pos.lat, pos.lng);
    });
    mapa.on("click", (e) => {
      if (!pinDesbloqueado) return;
      salvarNovaPortaria(e.latlng.lat, e.latlng.lng);
    });

    function focarOnibus(vid) {
      const st = estadoMap.get(vid);
      if (st) {
        mapa.setView([st.curLat, st.curLon], 17, { animate: true });
        st.marker.openPopup();
      }
    }

    function focarAviao(icao) {
      const st = planesMap.get(icao);
      if (st) {
        mapa.setView([st.curLat, st.curLon], 13, { animate: true });
        st.marker.openPopup();
      }
    }

    document.getElementById("card-dir0").addEventListener("click", () => { if (dir0FocusId) focarOnibus(dir0FocusId); });
    document.getElementById("card-dir1").addEventListener("click", () => { if (dir1FocusId) focarOnibus(dir1FocusId); });
    document.getElementById("card-plane").addEventListener("click", () => { if (planeFocusId) focarAviao(planeFocusId); });

    function atualizarOledUI(oled, ard) {
      const topEl = document.getElementById("oled-top");
      const hdrL = document.getElementById("oled-hdr-l");
      const hdrR = document.getElementById("oled-hdr-r");
      const distEl = document.getElementById("oled-dist");
      const stEl = document.getElementById("oled-status");
      const velEl = document.getElementById("oled-vel");
      const prefEl = document.getElementById("oled-pref");
      const rightEl = document.getElementById("oled-right");

      const ehAviao = (oled.modo === "AVIAO");
      const emAlerta = oled.alerta > 0;

      if (ehAviao) {
        const semAv = (oled.dist_m < 0 || oled.callsign === "WAIT");
        if (emAlerta) {
          topEl.className = "oled-yellow alert-flash";
          hdrL.textContent = oled.callsign === "TESTE"
            ? "!! TESTE AVIAO !!"
            : `AVIAO! OLHE ${oled.dir} ${oled.elev_deg}°`;
          hdrR.textContent = "";
        } else {
          topEl.className = "oled-yellow";
          hdrL.textContent = semAv ? "RADAR AVIOES" : `VOO ${oled.callsign}`;
          hdrR.textContent = `V:${oled.passaram}`;
        }
        distEl.textContent = semAv ? "---" : fmtDist(oled.dist_m, false);
        stEl.textContent = semAv ? "CEU LIVRE" : (oled.modelo || "---");
        velEl.textContent = semAv ? "" : `Alt:${oled.alt_m}m`;
        prefEl.textContent = semAv ? "GIG / SDU" : (oled.rota || "---");
        rightEl.textContent = semAv ? "" : `Olhe:${oled.dir} ${oled.elev_deg}°`;
      } else {
        const passou = oled.estado === "PASSOU";
        const sTag = oled.sentido || "";

        if (emAlerta) {
          topEl.className = "oled-yellow alert-flash";
          hdrL.textContent = oled.estado === "TESTE"
            ? "!! TESTE ONIBUS !!"
            : (oled.dist_m <= 80 ? `! 371${sTag} NA PORTA !` : `! 371${sTag} PERTO !`);
          hdrR.textContent = "";
        } else {
          topEl.className = "oled-yellow";
          hdrL.textContent = passou ? `PASSOU ${sTag}`.trim() : `371 ${sTag}`.trim();
          hdrR.textContent = `P:${oled.passaram}`;
        }

        distEl.textContent = fmtDist(oled.dist_m, passou);

        const mapaSt = {
          TESTE: "TESTE HARDWARE",
          PERTO: oled.dist_m <= 80 ? "PASSANDO AGORA" : "CHEGANDO!",
          PASSOU: "AFASTANDO",
          APROX: oled.vel_kmh <= 2 ? "SINAL/PONTO" : "APROXIMANDO",
          AFAST: "AFASTANDO",
          PARADO: "SINAL/PONTO",
          ESTAVEL: "RASTREANDO",
          WAIT: "SEM 371 ATIVO",
        };
        stEl.textContent = mapaSt[oled.estado] || oled.estado;
        velEl.textContent = `${oled.vel_kmh}km/h`;
        prefEl.textContent = oled.prefixo || "---";

        if (passou && oled.prox_m >= 0) {
          rightEl.textContent = `Prox:${fmtDist(oled.prox_m)}`;
        } else if (oled.eta_min > 0 && !passou) {
          rightEl.textContent = `ETA ~${oled.eta_min}m`;
        } else {
          rightEl.textContent = `Bus:${oled.ativos}`;
        }
      }

      const simLed = document.getElementById("sim-led");
      const simBuzz = document.getElementById("sim-buzz");
      if (emAlerta) {
        simLed.className = "led-bulb on";
        if (oled.alerta === 3 || oled.alerta === 5) {
          simBuzz.textContent = "MUDO";
          simBuzz.style.color = "#f59e0b";
        } else if (oled.alerta === 4) {
          simBuzz.textContent = "SONAR ✈️";
          simBuzz.style.color = "#d946ef";
        } else {
          simBuzz.textContent = oled.alerta === 2 ? "APITANDO!!" : "APITANDO";
          simBuzz.style.color = "#ef4444";
        }
      } else {
        simLed.className = "led-bulb";
        simBuzz.textContent = "OFF";
        simBuzz.style.color = "#94a3b8";
      }

      const dotArd = document.getElementById("dot-ard");
      const txtArd = document.getElementById("txt-ard");
      const badgePort = document.getElementById("ard-port-badge");
      if (ard.conectado) {
        dotArd.className = "dot ok";
        txtArd.textContent = `Arduino OK (${ard.porta})`;
        badgePort.textContent = ard.porta;
      } else {
        dotArd.className = "dot err";
        txtArd.textContent = "Arduino desconectado";
        badgePort.textContent = "OFFLINE";
      }
    }

    function renderHistorico(d) {
      const histEl = document.getElementById("hist-list");
      if (!d) return;
      if (abaHistorico === "BUS") {
        if (!d.historico || d.historico.length === 0) {
          histEl.innerHTML = `<div style="color:#64748b; font-size:12px;">Nenhum 371 registrado ainda hoje.</div>`;
        } else {
          histEl.innerHTML = d.historico.map(ev => `
            <div class="hist-item">
              <div><strong>#${ev.numero}</strong> • 🚌 ${esc(ev.prefixo)} <span style="color:#94a3b8;">(${esc(ev.sentido || "")})</span></div>
              <div style="color:#94a3b8;">${esc(ev.hora)}</div>
            </div>
          `).join("");
        }
      } else {
        const hv = d.voos_data?.historico || [];
        if (hv.length === 0) {
          histEl.innerHTML = `<div style="color:#64748b; font-size:12px;">Nenhum sobrevoo dentro do raio ainda hoje.</div>`;
        } else {
          histEl.innerHTML = hv.map(ev => `
            <div class="hist-item">
              <div><strong>#${ev.numero}</strong> • ✈️ ${esc(ev.callsign)} <span style="color:#d8b4fe;">${esc(ev.modelo)}</span> <span style="color:#94a3b8;">${esc(ev.rota)}</span></div>
              <div style="color:#94a3b8;">${esc(ev.hora)} • ${ev.alt_m}m</div>
            </div>
          `).join("");
        }
      }
    }

    document.getElementById("tab-hist-bus").addEventListener("click", () => {
      abaHistorico = "BUS";
      document.getElementById("tab-hist-bus").classList.add("active");
      document.getElementById("tab-hist-air").classList.remove("active");
      renderHistorico(ultimoDado);
    });
    document.getElementById("tab-hist-air").addEventListener("click", () => {
      abaHistorico = "AIR";
      document.getElementById("tab-hist-air").classList.add("active");
      document.getElementById("tab-hist-bus").classList.remove("active");
      renderHistorico(ultimoDado);
    });

    function atualizarCardSentido(elPrefix, v, cardId) {
      const card = document.getElementById(cardId);
      const prefEl = document.getElementById(elPrefix + "-pref");
      const distEl = document.getElementById(elPrefix + "-dist");
      const metaEl = document.getElementById(elPrefix + "-meta");
      if (!v) {
        prefEl.textContent = "nenhum";
        distEl.textContent = "---";
        metaEl.textContent = "Sem ônibus aproximando";
        card.classList.remove("alert");
        return null;
      }
      prefEl.textContent = `🚌 ${v.prefixo}`;
      distEl.textContent = fmtDist(v.dist_m);
      metaEl.textContent = `${v.vel} km/h • GPS há ${v.idade_s}s • ~${v.eta_min}m`;
      card.classList.toggle("alert", Boolean(v.em_alerta));
      return v.id;
    }

    async function atualizarEstado() {
      try {
        const res = await fetch("/api/state");
        const d = await res.json();
        ultimoDado = d;
        cfgAtual = d.config;

        if (!configCarregada) {
          document.getElementById("inp-linha").value = d.config.filtro_linha;
          document.getElementById("rng-raio").value = d.config.alerta_metros;
          document.getElementById("lbl-raio").textContent = `${d.config.alerta_metros} m`;
          document.getElementById("lbl-urg").textContent = `${d.config.urgente_metros} m`;
          document.getElementById("rng-comp").value = d.config.compensacao_lag;
          document.getElementById("lbl-comp").textContent = `${d.config.compensacao_lag}%`;
          document.getElementById("sel-buzzer").value = d.config.buzzer_passivo ? "passivo" : "ativo";
          document.getElementById("sel-sentido").value = d.config.filtro_sentido || "AMBOS";
          document.getElementById("sel-modo-oled").value = d.config.modo_oled || "MISTO";
          const rAir = d.config.alerta_aviao_m || 10000;
          document.getElementById("rng-raio-air").value = rAir;
          document.getElementById("lbl-raio-air").textContent = `${(rAir / 1000).toFixed(1)} km`;
          const altAir = d.config.alt_max_alerta_m || 12000;
          document.getElementById("rng-alt-air").value = altAir;
          document.getElementById("lbl-alt-air").textContent = `${(altAir / 1000).toFixed(1)} km`;
          document.getElementById("chk-apitar-air").checked = d.config.apitar_aviao !== false;
          aplicarModoVisual(d.config.modo_oled || "MISTO");
          if ((d.config.modo_oled || "MISTO") === "SO_AVIOES") {
            circuloAviao.setLatLng([d.config.home_lat, d.config.home_lon]);
            circuloAviao.setRadius(rAir);
            mapa.fitBounds(circuloAviao.getBounds(), { padding: [30, 30], maxZoom: 12 });
          } else {
            mapa.setView([d.config.home_lat, d.config.home_lon], 16);
          }
          configCarregada = true;
        } else if ((d.config.modo_oled || "MISTO") !== modoAtual) {
          aplicarModoVisual(d.config.modo_oled || "MISTO");
        }

        document.getElementById("hdr-linha").textContent = d.config.filtro_linha || "TODAS";
        document.getElementById("hdr-home").textContent = d.config.home_label;

        const btnMute = document.getElementById("btn-mute");
        if (d.config.silenciar_buzzer) {
          btnMute.textContent = "🔊 Som";
          btnMute.className = "warn";
        } else {
          btnMute.textContent = "🔇 Silenciar";
          btnMute.className = "sec";
        }

        if (!pinDesbloqueado) {
          pinoCasa.setLatLng([d.config.home_lat, d.config.home_lon]);
        }
        const showBus = (modoAtual !== "SO_AVIOES");
        const showPlanes = (modoAtual !== "SO_ONIBUS") && (modoAtual === "SO_AVIOES" || document.getElementById("chk-planes").checked);

        circuloAlerta.setLatLng([d.config.home_lat, d.config.home_lon]);
        circuloAlerta.setRadius(d.config.alerta_metros);
        circuloAlerta.setStyle({ opacity: showBus ? 0.9 : 0, fillOpacity: showBus ? 0.08 : 0 });
        circuloUrgente.setLatLng([d.config.home_lat, d.config.home_lon]);
        circuloUrgente.setRadius(d.config.urgente_metros || 250);
        circuloUrgente.setStyle({ opacity: showBus ? 0.9 : 0, fillOpacity: showBus ? 0.12 : 0 });

        circuloAviao.setLatLng([d.config.home_lat, d.config.home_lon]);
        circuloAviao.setRadius(d.config.alerta_aviao_m || 10000);
        circuloAviao.setStyle({ opacity: showPlanes ? 0.7 : 0, fillOpacity: showPlanes ? 0.04 : 0 });

        const dotApi = document.getElementById("dot-api");
        const txtApi = document.getElementById("txt-api");
        if (d.ok) {
          dotApi.className = "dot ok";
          txtApi.textContent = `371 ${d.feed_hora} (há ${d.feed_lag_s}s)`;
        } else {
          dotApi.className = "dot err";
          txtApi.textContent = "Erro GPS";
        }

        const vd = d.voos_data || { status: {}, voos: [], passaram_hoje: 0 };
        const dotAir = document.getElementById("dot-air");
        const txtAir = document.getElementById("txt-air");
        if (vd.status?.ok) {
          dotAir.className = "dot ok";
          txtAir.textContent = `✈️ ${vd.voos.length} voos (${vd.status.fonte})`;
        } else {
          dotAir.className = "dot";
          txtAir.textContent = "✈️ Conectando...";
        }

        const modoLbl = modoAtual === "SO_ONIBUS" ? "Modo: SÓ ÔNIBUS" : (modoAtual === "SO_AVIOES" ? "Modo: SÓ AVIÕES" : "Modo: AMBOS");
        document.getElementById("status-line").textContent =
          `${modoLbl} • 371: ${d.exibidos} ônibus • Céu RJ: ${vd.voos.length} voos • Alerta ${d.config.alerta_metros}m / ${((d.config.alerta_aviao_m || 10000)/1000).toFixed(1)}km`;

        document.getElementById("feed-lag-badge").textContent =
          d.corridor_loaded ? "✓ Pistas 2 sentidos OK" : "";

        dir0FocusId = atualizarCardSentido("dir0", d.dir_summary?.dir_0, "card-dir0");
        dir1FocusId = atualizarCardSentido("dir1", d.dir_summary?.dir_1, "card-dir1");

        // Card do aviao mais proximo
        const pCard = document.getElementById("card-plane");
        const pBest = vd.mais_proximo;
        if (pBest) {
          planeFocusId = pBest.icao24;
          document.getElementById("plane-cs").textContent = `${pBest.callsign} (${pBest.icao_type})`;
          document.getElementById("plane-dist").textContent = fmtDist(pBest.dist_m);
          document.getElementById("plane-meta").textContent =
            `${pBest.rota_curta !== "---" ? pBest.rota_curta + " • " : ""}Alt ${pBest.alt_m}m • Olhe ${pBest.dir_sigla} ${pBest.elev_deg}°`;
          pCard.classList.toggle("alert-av", Boolean(pBest.em_alerta));
        } else {
          planeFocusId = null;
          document.getElementById("plane-cs").textContent = "céu livre";
          document.getElementById("plane-dist").textContent = "---";
          document.getElementById("plane-meta").textContent = "Sem aeronaves próximas";
          pCard.classList.remove("alert-av");
        }

        atualizarOledUI(d.oled, d.arduino);
        document.getElementById("cnt-pass").textContent = d.passaram_hoje;
        document.getElementById("cnt-air").textContent = vd.passaram_hoje || 0;
        renderHistorico(d);

        // Atualiza marcadores de AVIOES no mapa
        const activePlanes = new Set();
        if (showPlanes) {
          for (const f of vd.voos) {
            activePlanes.add(f.icao24);
            if (planesMap.has(f.icao24)) {
              const st = planesMap.get(f.icao24);
              st.alvoLat = f.lat;
              st.alvoLon = f.lon;
              st.marker.setIcon(criarIconeAviao(f));
              st.marker.setPopupContent(popupAviaoHtml(f));
              st.marker.setZIndexOffset(f.em_alerta ? 850 : 500);
              const pts = [...(f.trail || []), [f.lat, f.lon]];
              st.trail.setLatLngs(pts);
            } else {
              const m = L.marker([f.lat, f.lon], {
                icon: criarIconeAviao(f),
                zIndexOffset: f.em_alerta ? 850 : 500,
              })
                .bindPopup(popupAviaoHtml(f))
                .addTo(mapa);
              const tr = L.polyline([...(f.trail || []), [f.lat, f.lon]], {
                color: "#c084fc",
                weight: 2,
                opacity: 0.55,
                dashArray: "4, 6",
              }).addTo(mapa);
              planesMap.set(f.icao24, {
                marker: m,
                trail: tr,
                curLat: f.lat,
                curLon: f.lon,
                alvoLat: f.lat,
                alvoLon: f.lon,
              });
            }
          }
        }
        for (const [icao, st] of planesMap.entries()) {
          if (!activePlanes.has(icao)) {
            mapa.removeLayer(st.marker);
            mapa.removeLayer(st.trail);
            planesMap.delete(icao);
          }
        }

        const showGhost = showBus && document.getElementById("chk-raw-ghost").checked;
        const ativosIds = new Set();

        if (showBus) {
          for (const v of d.veiculos) {
            ativosIds.add(v.id);
            if (estadoMap.has(v.id)) {
              const st = estadoMap.get(v.id);
              st.alvoLat = v.lat;
              st.alvoLon = v.lon;
              st.data = v;
              st.marker.setIcon(criarIcone(v));
              st.marker.setPopupContent(popupHtml(v));
              st.marker.setZIndexOffset(v.em_alerta ? 800 : 400);

              st.ghost.setLatLng([v.raw_lat, v.raw_lon]);
              st.ghostLine.setLatLngs([[v.raw_lat, v.raw_lon], [v.lat, v.lon]]);
              const showThisGhost = showGhost && v.avanco_m > 15;
              st.ghost.setStyle({ opacity: showThisGhost ? 0.7 : 0, fillOpacity: showThisGhost ? 0.35 : 0 });
              st.ghostLine.setStyle({ opacity: showThisGhost ? 0.55 : 0 });
            } else {
              const m = L.marker([v.lat, v.lon], {
                icon: criarIcone(v),
                zIndexOffset: v.em_alerta ? 800 : 400,
              })
                .bindPopup(popupHtml(v))
                .addTo(mapa);

              const ghost = L.circleMarker([v.raw_lat, v.raw_lon], {
                radius: 5,
                color: "#94a3b8",
                fillColor: "#94a3b8",
                fillOpacity: 0.35,
                weight: 1,
              }).addTo(mapa);

              const ghostLine = L.polyline([[v.raw_lat, v.raw_lon], [v.lat, v.lon]], {
                color: "#94a3b8",
                weight: 2,
                dashArray: "3, 5",
                opacity: 0.55,
              }).addTo(mapa);

              estadoMap.set(v.id, {
                marker: m,
                ghost,
                ghostLine,
                curLat: v.lat,
                curLon: v.lon,
                alvoLat: v.lat,
                alvoLon: v.lon,
                data: v,
              });
            }
          }
        }
        for (const [id, st] of estadoMap.entries()) {
          if (!ativosIds.has(id)) {
            mapa.removeLayer(st.marker);
            mapa.removeLayer(st.ghost);
            mapa.removeLayer(st.ghostLine);
            estadoMap.delete(id);
          }
        }

        const cardsWrap = document.getElementById("radar-cards-wrap");
        if (modoAtual === "SO_AVIOES") {
          const topAir = (vd.voos || []).slice(0, 4);
          if (topAir.length === 0) {
            cardsWrap.innerHTML = `<span style="color:#94a3b8;">Nenhum avião detectado no céu do Rio no momento (raio de busca 180 km).</span>`;
          } else {
            cardsWrap.innerHTML = `
              <div style="color:#d8b4fe;">✈️ Voos mais próximos de <b>${esc(d.config.home_label)}</b> (clique para focar):</div>
              <div class="radar-cards">
                ${topAir.map(f => `
                  <div class="radar-card ${f.em_alerta ? "alert-av" : ""}" data-icao="${esc(f.icao24)}">
                    <div style="display:flex; justify-content:space-between; gap:8px; margin-bottom:2px;">
                      <strong>✈️ ${esc(f.callsign)} <span style="color:#d8b4fe; font-size:11px;">${esc(f.icao_type)}</span></strong>
                      <span style="color:${esc(f.v_cor)}; font-weight:600; font-size:11px;">${esc(f.v_trend)}</span>
                    </div>
                    <div>Dist: <strong>${fmtDist(f.dist_m)}</strong> • Alt <strong>${f.alt_m} m</strong> <span style="color:#94a3b8; font-size:11px;">(${esc(f.rota_curta)})</span></div>
                    <div style="color:#94a3b8; font-size:11px;">${f.vel_kmh} km/h • Olhe ${esc(f.dir_sigla)} ${f.elev_deg}° • ${esc(f.airline)}</div>
                  </div>
                `).join("")}
              </div>
            `;
            cardsWrap.querySelectorAll(".radar-card").forEach(el => {
              el.addEventListener("click", () => focarAviao(el.dataset.icao));
            });
          }
        } else {
          const top = d.veiculos.slice(0, 4);
          if (top.length === 0) {
            cardsWrap.innerHTML = `<span style="color:#94a3b8;">Nenhum ônibus ativo da linha ${esc(d.config.filtro_linha)} no momento.</span>`;
          } else {
            cardsWrap.innerHTML = `
              <div style="color:#94a3b8;">📍 Ônibus mais próximos de <b>${esc(d.config.home_label)}</b> (clique para focar):</div>
              <div class="radar-cards">
                ${top.map(v => `
                  <div class="radar-card ${v.em_alerta ? "alert" : ""}" data-vid="${esc(v.id)}">
                    <div style="display:flex; justify-content:space-between; gap:8px; margin-bottom:2px;">
                      <strong>🚌 ${esc(v.prefixo)} <span style="color:${v.sentido_cor}; font-size:11px;">${esc(v.sentido_curto)}</span></strong>
                      <span style="color:${v.cor_tend}; font-weight:600; font-size:11px;">${esc(v.tendencia)}</span>
                    </div>
                    <div>Agora: <strong>${fmtDist(v.dist_m)}</strong> <span style="color:#94a3b8; font-size:11px;">(GPS bruto: ${fmtDist(v.raw_dist_m)})</span></div>
                    <div style="color:#94a3b8; font-size:11px;">${v.vel} km/h • GPS há ${v.idade_s}s • comp +${v.avanco_m}m</div>
                  </div>
                `).join("")}
              </div>
            `;
            cardsWrap.querySelectorAll(".radar-card").forEach(el => {
              el.addEventListener("click", () => focarOnibus(el.dataset.vid));
            });
          }
        }
      } catch (err) {
        document.getElementById("dot-api").className = "dot err";
        document.getElementById("txt-api").textContent = "Servidor offline";
      }
    }

    document.getElementById("rng-raio").addEventListener("input", (e) => {
      const am = Number(e.target.value);
      const urg = Math.max(60, Math.min(Math.floor(am * 0.42), 300));
      document.getElementById("lbl-raio").textContent = `${am} m`;
      document.getElementById("lbl-urg").textContent = `${urg} m`;
    });
    document.getElementById("rng-comp").addEventListener("input", (e) => {
      document.getElementById("lbl-comp").textContent = `${e.target.value}%`;
    });
    document.getElementById("btn-mode-bus").addEventListener("click", () => selecionarModo("SO_ONIBUS", true));
    document.getElementById("btn-mode-air").addEventListener("click", () => selecionarModo("SO_AVIOES", true));
    document.getElementById("btn-mode-mix").addEventListener("click", () => selecionarModo("MISTO", true));
    document.getElementById("sel-modo-oled").addEventListener("change", (e) => selecionarModo(e.target.value, true));

    document.getElementById("rng-raio-air").addEventListener("input", (e) => {
      document.getElementById("lbl-raio-air").textContent = `${(Number(e.target.value) / 1000).toFixed(1)} km`;
    });
    document.getElementById("rng-alt-air").addEventListener("input", (e) => {
      document.getElementById("lbl-alt-air").textContent = `${(Number(e.target.value) / 1000).toFixed(1)} km`;
    });
    document.getElementById("btn-save").addEventListener("click", async () => {
      await postJson("/api/config", {
        filtro_linha: document.getElementById("inp-linha").value.trim(),
        alerta_metros: Number(document.getElementById("rng-raio").value),
        alerta_aviao_m: Number(document.getElementById("rng-raio-air").value),
        alt_max_alerta_m: Number(document.getElementById("rng-alt-air").value),
        apitar_aviao: document.getElementById("chk-apitar-air").checked,
        modo_oled: document.getElementById("sel-modo-oled").value,
        compensacao_lag: Number(document.getElementById("rng-comp").value),
        buzzer_passivo: document.getElementById("sel-buzzer").value === "passivo",
        filtro_sentido: document.getElementById("sel-sentido").value,
      });
      atualizarEstado();
    });
    document.getElementById("btn-reset-home").addEventListener("click", async () => {
      await postJson("/api/config", {
        home_lat: DEFAULT_HOME.lat,
        home_lon: DEFAULT_HOME.lon,
        home_label: "Del Castilho, RJ (ponto aproximado)",
      });
      setPinUnlock(false);
      await carregarRotasEMarcos();
      mapa.setView([DEFAULT_HOME.lat, DEFAULT_HOME.lon], 17, { animate: true });
      atualizarEstado();
    });
    document.getElementById("btn-center").addEventListener("click", () => {
      if (cfgAtual) mapa.setView([cfgAtual.home_lat, cfgAtual.home_lon], 17, { animate: true });
    });
    document.getElementById("btn-zoom-1k").addEventListener("click", () => {
      if (cfgAtual) mapa.setView([cfgAtual.home_lat, cfgAtual.home_lon], 15, { animate: true });
    });
    document.getElementById("btn-sky").addEventListener("click", () => {
      if (cfgAtual) {
        mapa.fitBounds(circuloAviao.getBounds(), { padding: [30, 30], maxZoom: 12 });
      }
    });
    document.getElementById("btn-fit-all").addEventListener("click", () => {
      const pts = [cfgAtual ? [cfgAtual.home_lat, cfgAtual.home_lon] : [DEFAULT_HOME.lat, DEFAULT_HOME.lon]];
      if (modoAtual !== "SO_AVIOES") {
        for (const st of estadoMap.values()) pts.push([st.curLat, st.curLon]);
      }
      if (modoAtual !== "SO_ONIBUS") {
        for (const st of planesMap.values()) pts.push([st.curLat, st.curLon]);
      }
      if (pts.length > 1) mapa.fitBounds(pts, { padding: [35, 35], maxZoom: modoAtual === "SO_AVIOES" ? 12 : 15 });
    });
    document.getElementById("btn-refresh").addEventListener("click", async () => {
      await postJson("/api/refresh");
      atualizarEstado();
    });
    document.getElementById("btn-test").addEventListener("click", async () => {
      await postJson("/api/test-alert", { seconds: 5 });
      atualizarEstado();
    });
    document.getElementById("btn-test-air").addEventListener("click", async () => {
      await postJson("/api/test-flight", { seconds: 5 });
      atualizarEstado();
    });
    document.getElementById("btn-mute").addEventListener("click", async () => {
      const atual = Boolean(cfgAtual?.silenciar_buzzer);
      await postJson("/api/config", { silenciar_buzzer: !atual });
      atualizarEstado();
    });
    document.getElementById("btn-reset-cnt").addEventListener("click", async () => {
      if (abaHistorico === "AIR") {
        if (!confirm("Zerar o contador de aviões que sobrevoaram hoje?")) return;
        await postJson("/api/reset-flights");
      } else {
        if (!confirm("Zerar o contador de ônibus 371 que passaram hoje?")) return;
        await postJson("/api/reset-counter");
      }
      atualizarEstado();
    });

    atualizarEstado();
    setInterval(atualizarEstado, 1000);
  </script>
</body>
</html>
"""



@app.before_request
def _bloquear_post_de_outro_site():
    if request.method != "POST":
        return None
    origem = request.headers.get("Origin") or request.headers.get("Referer")
    if origem:
        from urllib.parse import urlparse
        if urlparse(origem).netloc != request.host:
            return jsonify({"ok": False, "erro": "origem nao permitida"}), 403
    return None

@app.route("/")
def index():
    return Response(DASHBOARD_HTML, mimetype="text/html")


@app.route("/api/state")
def api_state():
    return jsonify(engine.snapshot())


@app.route("/api/routes")
def api_routes():
    return jsonify(engine.corridor.export_for_map())


@app.route("/api/config", methods=["POST"])
def api_config():
    data = request.get_json(silent=True) or {}
    if not isinstance(data, dict):
        return jsonify({"ok": False, "erro": "payload invalido"}), 400
    try:
        cfg = engine.update_config(data)
    except (ValueError, TypeError):
        return jsonify({"ok": False, "erro": "parametro invalido"}), 400
    return jsonify({"ok": True, "config": cfg})


@app.route("/api/test-alert", methods=["POST"])
def api_test_alert():
    data = request.get_json(silent=True) or {}
    try:
        secs = float(data.get("seconds", 5)) if isinstance(data, dict) else 5.0
    except (ValueError, TypeError):
        secs = 5.0
    engine.trigger_test_alert(secs)
    return jsonify({"ok": True})


@app.route("/api/test-flight", methods=["POST"])
def api_test_flight():
    data = request.get_json(silent=True) or {}
    try:
        secs = float(data.get("seconds", 5)) if isinstance(data, dict) else 5.0
    except (ValueError, TypeError):
        secs = 5.0
    engine.trigger_test_flight(secs)
    return jsonify({"ok": True})


@app.route("/api/reset-counter", methods=["POST"])
def api_reset_counter():
    engine.reset_counter()
    return jsonify({"ok": True})


@app.route("/api/reset-flights", methods=["POST"])
def api_reset_flights():
    engine.reset_flight_counter()
    return jsonify({"ok": True})


@app.route("/api/refresh", methods=["POST"])
def api_refresh():
    engine._force_poll.set()
    engine.flights.force_refresh()
    return jsonify({"ok": True})


def main():
    cfg = engine.get_config()
    port = int(cfg.get("porta_web", 5000))
    no_browser = os.environ.get("RADAR_NO_BROWSER", "0") == "1"

    print("=" * 64)
    print("  RADAR ONIBUS 371 (ALTA PRECISAO 1HZ + 2 PISTAS) + ARDUINO")
    print(f"  Casa:   {cfg['home_label']} ({cfg['home_lat']}, {cfg['home_lon']})")
    print(f"  Linha:  {cfg['filtro_linha']} | Sentido: {cfg['filtro_sentido']} | Alerta: <= {cfg['alerta_metros']} m")
    print(f"  Pistas: {'OK (rotas_371.json)' if engine.corridor.loaded else 'Fallback Haversine'} | Comp. Lag: {cfg['compensacao_lag']}%")
    print(f"  Painel: http://127.0.0.1:{port}")
    print("=" * 64)

    engine.start()

    if not no_browser:
        threading.Timer(1.3, lambda: webbrowser.open(f"http://127.0.0.1:{port}")).start()

    try:
        app.run(host="127.0.0.1", port=port, debug=False, use_reloader=False)
    finally:
        engine.stop()


if __name__ == "__main__":
    main()
