import json
import math
import queue
import threading
import time
from datetime import datetime, timezone, timedelta
from pathlib import Path

import requests

BASE_DIR = Path(__file__).resolve().parent
FLIGHT_STATE_FILE = BASE_DIR / "estado_avioes.json"
FLIGHT_CACHE_FILE = BASE_DIR / "cache_avioes.json"

FUSO_RIO = timezone(timedelta(hours=-3))

AIRLINE_PREFIXES = {
    "GLO": "GOL",
    "TAM": "LATAM Brasil",
    "LAN": "LATAM",
    "LPE": "LATAM Peru",
    "AZU": "Azul",
    "SKU": "Sky Airline",
    "JAT": "JetSMART",
    "JES": "JetSMART",
    "ARG": "Aerolineas Arg.",
    "AVA": "Avianca",
    "CMP": "Copa Airlines",
    "TAP": "TAP Portugal",
    "AFR": "Air France",
    "KLM": "KLM",
    "IBE": "Iberia",
    "BAW": "British Airways",
    "DLH": "Lufthansa",
    "AAL": "American Airlines",
    "UAL": "United Airlines",
    "DAL": "Delta Air Lines",
    "UAE": "Emirates",
    "QTR": "Qatar Airways",
    "ETH": "Ethiopian",
    "FAB": "Forca Aerea BR",
    "PTB": "Voepass",
    "ACN": "Azul Conecta",
}

COMPASS_8 = [
    ("N", "Norte"),
    ("NE", "Nordeste"),
    ("L", "Leste"),
    ("SE", "Sudeste"),
    ("S", "Sul"),
    ("SO", "Sudoeste"),
    ("O", "Oeste"),
    ("NO", "Noroeste"),
]


def _dist_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    r = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp, dl = math.radians(lat2 - lat1), math.radians(lon2 - lon1)
    a = math.sin(dp / 2.0) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2.0) ** 2
    return 2.0 * r * math.atan2(math.sqrt(a), math.sqrt(max(0.0, 1.0 - a)))


def _bearing(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return (math.degrees(math.atan2(y, x)) + 360.0) % 360.0


def _advance(lat: float, lon: float, track_deg: float, meters: float) -> tuple[float, float]:
    rad = math.radians(track_deg)
    d_lat = (meters * math.cos(rad)) / 111320.0
    d_lon = (meters * math.sin(rad)) / (111320.0 * max(0.2, math.cos(math.radians(lat))))
    return lat + d_lat, lon + d_lon


def _compass_dir(deg: float) -> tuple[str, str]:
    idx = int(((deg + 22.5) % 360.0) // 45.0)
    return COMPASS_8[idx]


def _guess_airline(callsign: str) -> str:
    cs = (callsign or "").strip().upper()
    if len(cs) >= 3 and cs[:3] in AIRLINE_PREFIXES:
        return AIRLINE_PREFIXES[cs[:3]]
    return ""


class FlightTracker:
    """
    Rastreador ADS-B ao vivo para o Rio de Janeiro (GIG / SDU / Del Castilho):
      - Fusao OpenSky Network (ampla cobertura no RJ, polling adaptativo por cota)
        + adsb.lol (tempo real sem cota diaria rigida)
      - Enriquecimento assincrono via adsbdb.com (modelo, companhia, matricula, origem -> destino)
        com cache persistente em disco (cache_avioes.json)
      - Dead-reckoning 3D a 1 Hz (posicao, altitude, distancia horizontal, direcao da bussola
        e angulo de elevacao para localizar o aviao olhando do ponto de referencia!)
    """

    def __init__(self, get_config_fn):
        self.get_config = get_config_fn
        self.lock = threading.Lock()
        self.cache = self._load_cache()
        self.state = self._load_state()

        self.aircraft_raw: dict[str, dict] = {}
        self.last_flights: list[dict] = []
        self.counted_ts: dict[str, float] = {}
        self.enrich_queued: set[str] = set()
        self._enrich_q: queue.Queue = queue.Queue()

        self.opensky_remaining: int | None = None
        self.opensky_backoff_until: float = 0.0
        self.last_opensky_ts: float = 0.0
        self.last_adsblol_ts: float = 0.0
        self.status_info = {
            "ok": False,
            "fonte": "Iniciando...",
            "atualizado_em": "--:--:--",
            "opensky_cota": None,
            "ativos": 0,
            "erro": "",
        }

        self._stop = threading.Event()
        self._force_poll = threading.Event()
        self._session = requests.Session()
        self._session.headers.update({"User-Agent": "RadarRioArduino/4.0"})

        self._poll_thread = threading.Thread(target=self._poll_loop, daemon=True)
        self._enrich_thread = threading.Thread(target=self._enrich_loop, daemon=True)

    def _today_str(self) -> str:
        return datetime.now(FUSO_RIO).strftime("%Y-%m-%d")

    def _load_cache(self) -> dict:
        base = {"aircraft": {}, "routes": {}}
        if FLIGHT_CACHE_FILE.exists():
            try:
                saved = json.loads(FLIGHT_CACHE_FILE.read_text(encoding="utf-8"))
                if isinstance(saved, dict):
                    base["aircraft"] = saved.get("aircraft", {})
                    base["routes"] = saved.get("routes", {})
            except Exception:
                pass
        return base

    def _save_cache(self):
        try:
            FLIGHT_CACHE_FILE.write_text(
                json.dumps(self.cache, ensure_ascii=False),
                encoding="utf-8",
            )
        except Exception:
            pass

    def _load_state(self) -> dict:
        hoje = self._today_str()
        base = {"data": hoje, "passaram_hoje": 0, "historico": []}
        if FLIGHT_STATE_FILE.exists():
            try:
                saved = json.loads(FLIGHT_STATE_FILE.read_text(encoding="utf-8"))
                if saved.get("data") == hoje:
                    base["passaram_hoje"] = int(saved.get("passaram_hoje", 0))
                    base["historico"] = list(saved.get("historico", []))[:100]
            except Exception:
                pass
        return base

    def _save_state(self):
        try:
            FLIGHT_STATE_FILE.write_text(
                json.dumps(self.state, indent=2, ensure_ascii=False),
                encoding="utf-8",
            )
        except Exception:
            pass

    def _check_day_rollover_locked(self):
        hoje = self._today_str()
        if self.state.get("data") != hoje:
            self.state = {"data": hoje, "passaram_hoje": 0, "historico": []}
            self._save_state()

    def reset_counter(self):
        with self.lock:
            self.state = {"data": self._today_str(), "passaram_hoje": 0, "historico": []}
            self.counted_ts.clear()
            self._save_state()

    def force_refresh(self):
        self._force_poll.set()

    def start(self):
        self._poll_thread.start()
        self._enrich_thread.start()

    def stop(self):
        self._stop.set()
        self._force_poll.set()

    def _queue_enrich(self, icao24: str, callsign: str):
        now = time.time()
        need_ac = icao24 not in self.cache["aircraft"]
        cs = (callsign or "").strip().upper()
        route_entry = self.cache["routes"].get(cs) if cs else None
        need_rt = bool(cs and len(cs) >= 4 and (route_entry is None or (now - route_entry.get("ts", 0)) > 43200))

        if need_ac and f"ac:{icao24}" not in self.enrich_queued:
            self.enrich_queued.add(f"ac:{icao24}")
            self._enrich_q.put(("ac", icao24))
        if need_rt and f"rt:{cs}" not in self.enrich_queued:
            self.enrich_queued.add(f"rt:{cs}")
            self._enrich_q.put(("rt", cs))

    def _enrich_loop(self):
        dirty = False
        last_save = time.time()
        while not self._stop.is_set():
            try:
                kind, key = self._enrich_q.get(timeout=1.5)
            except queue.Empty:
                if dirty and (time.time() - last_save) > 5.0:
                    with self.lock:
                        self._save_cache()
                    dirty = False
                    last_save = time.time()
                continue

            try:
                if kind == "ac":
                    r = self._session.get(f"https://api.adsbdb.com/v0/aircraft/{key}", timeout=7)
                    if r.status_code == 200:
                        ac = (r.json().get("response") or {}).get("aircraft") or {}
                        info = {
                            "icao_type": (ac.get("icao_type") or "").strip(),
                            "model": f"{ac.get('manufacturer') or ''} {ac.get('type') or ''}".strip(),
                            "reg": (ac.get("registration") or "").strip(),
                            "airline": (ac.get("registered_owner") or "").strip(),
                            "photo": ac.get("url_photo_thumbnail"),
                            "ts": time.time(),
                        }
                        with self.lock:
                            self.cache["aircraft"][key] = info
                            dirty = True
                    elif r.status_code == 404:
                        with self.lock:
                            self.cache["aircraft"][key] = {"icao_type": "", "model": "", "reg": "", "airline": "", "ts": time.time()}
                            dirty = True
                elif kind == "rt":
                    r = self._session.get(f"https://api.adsbdb.com/v0/callsign/{key}", timeout=7)
                    if r.status_code == 200:
                        fr = (r.json().get("response") or {}).get("flightroute") or {}
                        orig = fr.get("origin") or {}
                        dest = fr.get("destination") or {}
                        airl = fr.get("airline") or {}
                        info = {
                            "orig_iata": (orig.get("iata_code") or orig.get("icao_code") or "").strip(),
                            "orig_city": (orig.get("municipality") or orig.get("name") or "").strip(),
                            "dest_iata": (dest.get("iata_code") or dest.get("icao_code") or "").strip(),
                            "dest_city": (dest.get("municipality") or dest.get("name") or "").strip(),
                            "airline": (airl.get("name") or "").strip(),
                            "ts": time.time(),
                        }
                        with self.lock:
                            self.cache["routes"][key] = info
                            dirty = True
                    elif r.status_code == 404:
                        with self.lock:
                            self.cache["routes"][key] = {"orig_iata": "", "dest_iata": "", "ts": time.time()}
                            dirty = True
            except Exception:
                pass

            time.sleep(0.25)

    def _upsert_aircraft_locked(self, rec: dict, now: float):
        icao = rec["icao24"]
        cur = self.aircraft_raw.get(icao)
        if cur is None:
            rec["trail"] = [[round(rec["lat"], 5), round(rec["lon"], 5)]]
            self.aircraft_raw[icao] = rec
        else:
            # So sobrescreve posicao se o pacote for mais recente (ou mesma fonte atualizada)
            if rec["pos_ts"] >= cur["pos_ts"] - 1.0:
                moved = _dist_m(cur["lat"], cur["lon"], rec["lat"], rec["lon"])
                cur["lat"] = rec["lat"]
                cur["lon"] = rec["lon"]
                cur["alt_m"] = rec["alt_m"]
                cur["vel_ms"] = rec["vel_ms"]
                cur["track"] = rec["track"] if rec["track"] is not None else cur["track"]
                cur["vr_ms"] = rec["vr_ms"] if rec["vr_ms"] is not None else cur["vr_ms"]
                cur["pos_ts"] = rec["pos_ts"]
                cur["fonte"] = rec["fonte"]
                if moved > 120.0:
                    cur["trail"].append([round(rec["lat"], 5), round(rec["lon"], 5)])
                    if len(cur["trail"]) > 28:
                        cur["trail"] = cur["trail"][-28:]
            if rec["callsign"]:
                cur["callsign"] = rec["callsign"]
            if rec.get("reg"):
                cur["reg"] = rec["reg"]
            if rec.get("icao_type"):
                cur["icao_type"] = rec["icao_type"]
            if rec.get("model_hint"):
                cur["model_hint"] = rec["model_hint"]
            cur["last_seen"] = now

        self._queue_enrich(icao, self.aircraft_raw[icao]["callsign"])

    def _poll_adsblol(self):
        cfg = self.get_config()
        lat = float(cfg["home_lat"])
        lon = float(cfg["home_lon"])
        url = f"https://api.adsb.lol/v2/lat/{lat:.5f}/lon/{lon:.5f}/dist/100"
        try:
            r = self._session.get(url, timeout=8)
            if r.status_code != 200:
                return False
            js = r.json()
            ac_list = js.get("ac") or []
            now = time.time()
            with self.lock:
                for a in ac_list:
                    if "lat" not in a or "lon" not in a:
                        continue
                    alt_raw = a.get("alt_baro")
                    if alt_raw == "ground" or alt_raw is None:
                        continue
                    try:
                        alt_m = float(alt_raw) * 0.3048
                    except Exception:
                        continue
                    if alt_m < 30.0:
                        continue
                    icao = str(a.get("hex") or "").strip().lower()
                    if not icao:
                        continue
                    seen_pos = float(a.get("seen_pos") or a.get("seen") or 0.0)
                    gs_kt = float(a.get("gs") or 0.0)
                    vr_fpm = a.get("baro_rate")
                    rec = {
                        "icao24": icao,
                        "callsign": str(a.get("flight") or "").strip().upper(),
                        "lat": float(a["lat"]),
                        "lon": float(a["lon"]),
                        "alt_m": alt_m,
                        "vel_ms": gs_kt * 0.514444,
                        "track": float(a["track"]) if a.get("track") is not None else None,
                        "vr_ms": float(vr_fpm) * 0.00508 if vr_fpm is not None else 0.0,
                        "pos_ts": now - max(0.0, min(60.0, seen_pos)),
                        "last_seen": now,
                        "reg": str(a.get("r") or "").strip(),
                        "icao_type": str(a.get("t") or "").strip(),
                        "model_hint": str(a.get("desc") or "").strip(),
                        "fonte": "adsb.lol",
                    }
                    self._upsert_aircraft_locked(rec, now)
                self.last_adsblol_ts = now
                self.status_info["ok"] = True
                self.status_info["erro"] = ""
            return True
        except Exception as exc:
            with self.lock:
                if not self.status_info["ok"]:
                    self.status_info["erro"] = str(exc)
            return False

    def _poll_opensky(self):
        now = time.time()
        if now < self.opensky_backoff_until:
            return False

        cfg = self.get_config()
        lat = float(cfg["home_lat"])
        lon = float(cfg["home_lon"])
        # Caixa ampliada (~220 km x 245 km) cobrindo todo o RJ, GIG, SDU, Costa Verde, Serra e Lagos
        url = (
            f"https://opensky-network.org/api/states/all"
            f"?lamin={lat - 1.00:.4f}&lomin={lon - 1.20:.4f}"
            f"&lamax={lat + 1.00:.4f}&lomax={lon + 1.20:.4f}"
        )
        auth = None
        if cfg.get("opensky_user") and cfg.get("opensky_pass"):
            auth = (cfg["opensky_user"], cfg["opensky_pass"])

        try:
            r = self._session.get(url, auth=auth, timeout=10)
            rem = r.headers.get("X-Rate-Limit-Remaining")
            if rem is not None:
                try:
                    self.opensky_remaining = int(rem)
                except Exception:
                    pass

            if r.status_code == 429:
                retry = int(r.headers.get("X-Rate-Limit-Retry-After-Seconds") or 600)
                self.opensky_backoff_until = time.time() + min(1800, max(120, retry))
                print(f"[AVIOES] OpenSky cota atingida (429), seguindo via adsb.lol por {retry}s.")
                return False

            if r.status_code != 200:
                return False

            js = r.json()
            states = js.get("states") or []
            now = time.time()
            with self.lock:
                for s in states:
                    if not s or len(s) < 12:
                        continue
                    icao = str(s[0] or "").strip().lower()
                    lon_v, lat_v = s[5], s[6]
                    on_ground = bool(s[8])
                    alt_v = s[7] if s[7] is not None else s[13]
                    if not icao or lat_v is None or lon_v is None or on_ground:
                        continue
                    alt_m = float(alt_v) if alt_v is not None else 0.0
                    if alt_m < 30.0:
                        continue
                    # time_position (s[3]) ou last_contact (s[4])
                    t_pos = float(s[3] or s[4] or now)
                    # Protege contra desvios do relogio local do PC
                    if abs(now - t_pos) > 120.0:
                        t_pos = now - 5.0
                    rec = {
                        "icao24": icao,
                        "callsign": str(s[1] or "").strip().upper(),
                        "lat": float(lat_v),
                        "lon": float(lon_v),
                        "alt_m": alt_m,
                        "vel_ms": float(s[9]) if s[9] is not None else 0.0,
                        "track": float(s[10]) if s[10] is not None else None,
                        "vr_ms": float(s[11]) if s[11] is not None else 0.0,
                        "pos_ts": t_pos,
                        "last_seen": now,
                        "reg": "",
                        "icao_type": "",
                        "model_hint": "",
                        "fonte": "OpenSky",
                    }
                    self._upsert_aircraft_locked(rec, now)

                self.last_opensky_ts = now
                self.status_info["ok"] = True
                self.status_info["erro"] = ""
                self.status_info["opensky_cota"] = self.opensky_remaining
                self.status_info["fonte"] = "OpenSky + adsb.lol"
                self.status_info["atualizado_em"] = datetime.now(FUSO_RIO).strftime("%H:%M:%S")
            return True
        except Exception as exc:
            with self.lock:
                self.status_info["erro"] = str(exc)
            return False

    def _opensky_interval_s(self) -> float:
        cfg = self.get_config()
        if cfg.get("opensky_user") and cfg.get("opensky_pass"):
            return 12.0
        rem = self.opensky_remaining
        # Verifica se ha algum aviao proximo para aumentar cadencia
        raio_prox = max(20000.0, float(cfg.get("alerta_aviao_m", 10000)) * 1.5)
        tem_perto = any(f["dist_m"] <= raio_prox for f in self.last_flights)
        if rem is not None:
            if rem <= 35:
                return 180.0
            if rem <= 100:
                return 80.0
        return 25.0 if tem_perto else 40.0

    def _poll_loop(self):
        # Coleta inicial imediata das duas fontes
        self._poll_opensky()
        self._poll_adsblol()
        self.recompute_1hz()

        while not self._stop.is_set():
            triggered = self._force_poll.wait(4.0)
            if self._stop.is_set():
                break
            now = time.time()
            force = False
            if triggered:
                self._force_poll.clear()
                force = True

            if force or (now - self.last_adsblol_ts) >= 10.0:
                self._poll_adsblol()

            if force or (now - self.last_opensky_ts) >= self._opensky_interval_s():
                self._poll_opensky()

            with self.lock:
                # Remove aeronaves sem sinal ha mais de 95 segundos
                exp = [k for k, v in self.aircraft_raw.items() if (now - v["last_seen"]) > 95.0]
                for k in exp:
                    del self.aircraft_raw[k]
                if self.status_info["ok"]:
                    self.status_info["atualizado_em"] = datetime.now(FUSO_RIO).strftime("%H:%M:%S")
                    if now < self.opensky_backoff_until:
                        self.status_info["fonte"] = "adsb.lol (OpenSky pausa)"

    def recompute_1hz(self) -> list[dict]:
        """Projecao cinematica 3D a 1 Hz de todas as aeronaves no ceu do Rio."""
        cfg = self.get_config()
        home_lat = float(cfg["home_lat"])
        home_lon = float(cfg["home_lon"])
        alerta_aviao_m = float(cfg.get("alerta_aviao_m", 10000))
        alt_max_alerta_m = float(cfg.get("alt_max_alerta_m", 12000))
        now = time.time()

        flights = []
        with self.lock:
            self._check_day_rollover_locked()

            for icao, rec in self.aircraft_raw.items():
                age_s = max(0.0, min(50.0, now - rec["pos_ts"]))
                trk = rec["track"]
                vel_ms = rec["vel_ms"]
                vr_ms = rec["vr_ms"]

                if trk is not None and vel_ms >= 15.0:
                    est_lat, est_lon = _advance(rec["lat"], rec["lon"], trk, vel_ms * age_s)
                else:
                    est_lat, est_lon = rec["lat"], rec["lon"]

                est_alt_m = max(30.0, rec["alt_m"] + vr_ms * min(age_s, 25.0))
                alt_ft = int(round(est_alt_m * 3.28084))

                dist_h = _dist_m(home_lat, home_lon, est_lat, est_lon)
                if dist_h > 180000.0:
                    continue

                dist_3d = math.hypot(dist_h, est_alt_m)
                brg_from_home = _bearing(home_lat, home_lon, est_lat, est_lon)
                dir_sigla, dir_nome = _compass_dir(brg_from_home)
                elev_deg = int(round(math.degrees(math.atan2(est_alt_m, max(1.0, dist_h)))))

                if vr_ms > 1.5:
                    v_trend, v_cor = "Subindo ↗", "#38bdf8"
                elif vr_ms < -1.5:
                    v_trend, v_cor = "Descendo ↘", "#f59e0b"
                else:
                    v_trend, v_cor = "Nivelado →", "#94a3b8"

                cs = rec["callsign"] or icao.upper()
                ac_meta = self.cache["aircraft"].get(icao) or {}
                rt_meta = self.cache["routes"].get(cs) or {}

                icao_type = ac_meta.get("icao_type") or rec.get("icao_type") or ""
                modelo = ac_meta.get("model") or rec.get("model_hint") or icao_type or "Aeronave"
                reg = ac_meta.get("reg") or rec.get("reg") or ""
                airline = ac_meta.get("airline") or rt_meta.get("airline") or _guess_airline(cs) or "Aviação Geral"

                orig_iata = rt_meta.get("orig_iata") or ""
                dest_iata = rt_meta.get("dest_iata") or ""
                rota_curta = f"{orig_iata}>{dest_iata}" if (orig_iata and dest_iata) else "---"
                rota_longa = (
                    f"{orig_iata} ({rt_meta.get('orig_city', '')}) → {dest_iata} ({rt_meta.get('dest_city', '')})"
                    if (orig_iata and dest_iata) else "Rota não informada"
                )

                em_alerta = (dist_h <= alerta_aviao_m and est_alt_m <= alt_max_alerta_m)

                # Conta sobrevoo (cooldown de 15 min por aeronave)
                if em_alerta and (now - self.counted_ts.get(icao, 0.0)) > 900.0:
                    self.counted_ts[icao] = now
                    self.state["passaram_hoje"] += 1
                    ev = {
                        "numero": self.state["passaram_hoje"],
                        "hora": datetime.now(FUSO_RIO).strftime("%H:%M:%S"),
                        "callsign": cs,
                        "modelo": icao_type or modelo[:10],
                        "companhia": airline,
                        "rota": rota_curta,
                        "dist_m": int(round(dist_h)),
                        "alt_m": int(round(est_alt_m)),
                        "dir": dir_sigla,
                        "elev_deg": elev_deg,
                    }
                    self.state["historico"].insert(0, ev)
                    self.state["historico"] = self.state["historico"][:100]
                    self._save_state()
                    print(
                        f"[SOBREVOO #{ev['numero']}] {ev['hora']} | {cs} ({ev['modelo']}) "
                        f"| {rota_curta} | {ev['dist_m']}m Alt {ev['alt_m']}m | Olhe {dir_sigla} {elev_deg}°"
                    )

                flights.append({
                    "icao24": icao,
                    "callsign": cs,
                    "airline": airline,
                    "icao_type": icao_type or "---",
                    "modelo": modelo,
                    "reg": reg,
                    "photo": ac_meta.get("photo"),
                    "rota_curta": rota_curta,
                    "rota_longa": rota_longa,
                    "lat": round(est_lat, 5),
                    "lon": round(est_lon, 5),
                    "alt_m": int(round(est_alt_m)),
                    "alt_ft": alt_ft,
                    "vel_kmh": int(round(vel_ms * 3.6)),
                    "track": round(trk, 1) if trk is not None else 0.0,
                    "vr_ms": round(vr_ms, 1),
                    "v_trend": v_trend,
                    "v_cor": v_cor,
                    "dist_m": round(dist_h, 1),
                    "dist_3d_m": round(dist_3d, 1),
                    "dir_sigla": dir_sigla,
                    "dir_nome": dir_nome,
                    "elev_deg": elev_deg,
                    "idade_s": int(round(age_s)),
                    "fonte": rec["fonte"],
                    "em_alerta": em_alerta,
                    "trail": list(rec["trail"]),
                })

            flights.sort(key=lambda x: x["dist_m"])
            self.last_flights = flights
            self.status_info["ativos"] = len(flights)

        return flights

    def snapshot(self) -> dict:
        with self.lock:
            return {
                "status": dict(self.status_info),
                "voos": list(self.last_flights),
                "mais_proximo": self.last_flights[0] if self.last_flights else None,
                "passaram_hoje": self.state["passaram_hoje"],
                "historico": list(self.state["historico"][:25]),
            }
