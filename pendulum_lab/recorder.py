"""Telemetri oturumunu CSV'ye kaydeder (Excel / Matlab / pandas ile açılabilir).

TelemetryReader.sinks listesine eklenir; satırlar okuyucu thread'inden gelir, dosyaya tamponlu yazılır.

θ işareti (#50: θ > 0 sarkaç sola yatık):
* `# theta_pozitif: sol`: kayıt yeni arayüzle yazıldı; PC'nin yazdığı alanlar (K'lar, ayarlar, komutlar) yeni kuralda.
  Bu alanı olmayan eski kayıtlar (başlıksız, elle üretilmiş bir CSV de) bütünüyle θ sağa + kuralında sayılır;
  load_recording θ, θ̇ sütunlarını, K'ların θ, θ̇ kazançlarını ve θ taşıyan komut alanlarını (eski biçim kick
  `dth`, reset `th0_deg`) ters çevirir.
* `# cihaz_theta_pozitif: sag`: yeni arayüz θ'yı eski kuralla gönderen (θ sağa +) bir firmware'e bağlıydı. Yalnız
  cihazdan gelen θ, θ̇ sütunları çevrilir; PC'nin yazdığı K'lara dokunulmaz.
Böylece oynatma ve simülasyonla karşılaştırma her durumda yeni kuralla yapılır.
"""

from __future__ import annotations

import copy
import csv
import json
import math
from dataclasses import asdict, dataclass
from dataclasses import fields as dc_fields
from dataclasses import replace as dc_replace
from collections import deque
import threading
import time
from pathlib import Path

import numpy as np

from .analysis.summary import TrialSummary, compute_trial_summary
from .comm.reader import COLUMNS, OLD_COLUMNS, match_ack, mode_name
from .comm.rig_protocol import RIG_COLUMNS, parse_rig_csv_row
from .control.lqr import design_lqr
from .control.supervisor import CATCH_DEG, LQI_ULIM, RELEASE_DEG, Mode, Supervisor
from .control.swingup import EnergySwingUp
from .model.params import PendulumParams, load_params
from .sim.simulator import SensorModel, SimResult, simulate_closed_loop


# Kayıt başlığındaki θ işareti alanı. Değer "sol": θ > 0 sarkaç sola yatık (mekatronik raporu 8.1.3, #50).
THETA_SIGN_KEY = "theta_pozitif"
THETA_SIGN_VALUE = "sol"
# Alanı olmayan (ya da bu değerlerden birini taşıyan) kayıtlar eski kuralla (θ sağa +) yazılmıştır
OLD_THETA_SIGN_VALUES = ("sag", "sağ")
# Yeni arayüzün kaydında cihazın (telemetrinin) θ kuralı; "sag": eski firmware, yalnız θ, θ̇ sütunları çevrilir
DEVICE_THETA_KEY = "cihaz_theta_pozitif"
# Kayıt başlığındaki swing-up ayarlarında E_ratio yoksa (eski kayıt): #50 Aşama 2 öncesi varsayılan
LEGACY_E_RATIO = 1.0


def _gy_cell(r) -> str:
    """CSV'nin gy hücresi: jiroskop yoksa (sütun eksik ya da NaN) boş."""
    gy = r[7] if len(r) > 7 else math.nan
    return "" if gy is None or math.isnan(gy) else f"{gy:.4f}"


class Recorder:
    def __init__(self, path: str | Path, meta: dict | None = None):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        meta = dict(meta or {})
        meta.pop(THETA_SIGN_KEY, None)            # PC'nin yazdığı her şey bu arayüzün kuralında
        dev = meta.get(DEVICE_THETA_KEY)          # cihaz telemetrisinin kuralı (eski firmware: "sag")
        if dev is not None and dev != THETA_SIGN_VALUE and dev not in OLD_THETA_SIGN_VALUES:
            raise ValueError(f"tanınmayan {DEVICE_THETA_KEY} değeri {dev!r}")
        meta = {THETA_SIGN_KEY: THETA_SIGN_VALUE, **meta}
        self._f = open(self.path, "x", newline="", encoding="utf-8")   # "x": varsa üzerine yazma
        for k, v in meta.items():
            encoded = v if isinstance(v, str) and '\n' not in v and '\r' not in v else json.dumps(v, ensure_ascii=False, allow_nan=False)
            self._f.write(f"# {k}: {encoded}\n")
        self._w = csv.writer(self._f)
        self._w.writerow(COLUMNS)
        self._lock = threading.Lock()
        self.rows = 0
        self._last_flush = time.perf_counter()

    def write_rows(self, rows):
        with self._lock:
            if self._f.closed:
                return
            self._w.writerows(tuple(r[:6]) + (mode_name(r[6]), _gy_cell(r)) for r in rows)
            self.rows += len(rows)
            if time.perf_counter() - self._last_flush > 1.0:
                self._f.flush()
                self._last_flush = time.perf_counter()

    def close(self):
        with self._lock:
            if not self._f.closed:
                self._f.close()

    def write_event(self, kind: str, data: dict):
        """JSON comment, ignored by CSV readers using comment='#'."""
        payload = json.dumps({"kind": kind, **data}, ensure_ascii=False, allow_nan=False)
        with self._lock:
            if not self._f.closed:
                self._f.write(f"# event: {payload}\n")

    def record_message(self, msg):
        self.write_event(type(msg).__name__, asdict(msg))

    @staticmethod
    def default_path(folder: str | Path = "kayitlar", prefix: str = "oturum") -> Path:
        """Zaman damgalı, var olan bir dosyanın üzerine asla yazmayan yol. prefix: ör. "sim" / "gercek"."""
        base = Path(folder) / time.strftime(f"{prefix}_%Y%m%d_%H%M%S")
        path, i = base.with_suffix(".csv"), 1
        while path.exists():
            path, i = Path(f"{base}_{i}.csv"), i + 1
        return path


ACTIVE_TRIAL_MODES = ("WAIT", "SWING_UP", "BALANCE")
SWINGUP_FIELDS = tuple(f.name for f in dc_fields(EnergySwingUp))
CATCH_LIMIT_KEYS = ("catch_dth", "catch_x", "catch_dx")


@dataclass
class RecordedSession:
    """CSV telemetri kaydının başlık bilgileri, olayları ve sayısal dizileri."""

    path: Path
    meta: dict
    events: list[dict]
    t: np.ndarray
    x: np.ndarray
    dx: np.ndarray
    th: np.ndarray
    dth: np.ndarray
    u: np.ndarray
    mode: list[str]
    gy: np.ndarray | None = None      # MPU6050 [rad/s]; kayıtta sütun yoksa ya da hep boşsa None

    def active_slice(self) -> slice:
        """İlk WAIT/SWING_UP/BALANCE örneğinden deneme bitişine kadar olan dilimi döndürür."""
        i0 = next((i for i, m in enumerate(self.mode) if m in ACTIVE_TRIAL_MODES), None)
        if i0 is None:
            return slice(0, len(self.t))
        for i in range(i0 + 1, len(self.mode)):
            if self.mode[i] not in ACTIVE_TRIAL_MODES:
                return slice(i0, i)        # deneme bitişindeki ilk IDLE/FAULT örneği karşılaştırmaya girmesin
        return slice(i0, len(self.mode))


@dataclass
class ReplayComparison:
    """CSV kaydı ile aynı başlangıç koşullu simülasyonun karşılaştırma sonucu."""

    session: RecordedSession
    t: np.ndarray
    x: np.ndarray
    dx: np.ndarray
    th: np.ndarray
    dth: np.ndarray
    u: np.ndarray
    mode: list[str]
    sim: SimResult
    params: PendulumParams
    K: np.ndarray
    rec_summary: TrialSummary
    sim_summary: TrialSummary
    rmse_th_deg: float
    rmse_x: float
    rmse_u: float
    max_err_th_deg: float
    max_err_x: float
    t_start: float = 0.0                 # simülasyonun başladığı an (BAŞLAT), gösterilen eksende [s]
    changed_during_trial: list = None    # deneme sırasında cihazın onayladığı ayar anahtarları
    sim_actions_during_trial: list = None  # deneme sırasında gönderilen dürt/duraklat/sıfırla (simülasyon içermez)
    x_ref: float = 0.0                   # simülasyonun kullandığı hedef konum [m]
    k_unconfirmed: bool = False          # gerçek kart K'yı onaylamamıştı (gains.h'deki K çalışmış olabilir)
    gy: np.ndarray | None = None         # kayıttaki MPU6050 θ̇ (gösterilen dilim; jiroskop yoksa None)


def _select_rig_run(
    entries: list[tuple[tuple[float, float, float, float, float, float, float], bool]],
) -> tuple[list[tuple[float, float, float, float, float, float, float]], bool]:
    """Çoklu koşu logundan son geçerli koşuyu seçer; koşu ortasındaki tek bozuk zaman satırını atlar."""
    if not entries:
        return [], False
    runs: list[list[tuple[float, float, float, float, float, float, float]]] = [[entries[0][0]]]
    n = len(entries)
    for i in range(1, n):
        vals, sep = entries[i]
        t_cur = vals[0]
        t_prev = runs[-1][-1][0]
        if t_cur < t_prev:
            next_t = entries[i + 1][0][0] if i + 1 < n else None
            if not sep and next_t is not None and next_t >= t_prev:
                continue   # tek satırlık bozuk zaman damgası: tüm koşuyu atma
            if sep or (t_cur < 0.5 and (t_prev - t_cur) > 1.0):
                runs.append([vals])
                continue
            continue
        runs[-1].append(vals)

    if len(runs) == 1:
        return runs[0], False
    substantial = [r for r in runs if len(r) >= 5]
    chosen = substantial[-1] if substantial else max(runs, key=len)
    return chosen, True


def _label_rig_modes(
    vals_list: list[tuple[float, float, float, float, float, float, float]],
) -> list[str]:
    """Gerçek Rig `mode ∈ {0, 1}` sütununu SWING_UP / WAIT / BALANCE / IDLE olarak etiketler."""
    has_active_swing = any(v[6] < 0.5 and abs(v[5]) >= 0.15 for v in vals_list)
    seen_balance = False
    modes: list[str] = []
    for _, _, _, _, _, volt, mode_num in vals_list:
        if mode_num >= 0.5:
            seen_balance = True
            modes.append("BALANCE")
        elif has_active_swing:
            modes.append("IDLE" if (seen_balance and abs(volt) < 0.05) else "SWING_UP")
        else:
            modes.append("IDLE" if (seen_balance and abs(volt) < 0.05) else "WAIT")
    return modes


def load_recording(path: str | Path) -> RecordedSession:
    """Recorder CSV dosyasını veya Gerçek Rig (`SwingUp_LQR_Final_log.ino`) 50 Hz CSV/TXT kaydını okur."""
    p = Path(path)
    raw_meta: dict = {}
    rig_comments: list[str] = []
    events: list[dict] = []
    header: list[str] | None = None
    rig_mode = False
    rig_header_seen = False
    non_binary_7col_seen = False
    first_bad_header: list[str] | None = None
    saw_rig_sep = False
    rig_entries: list[tuple[tuple[float, float, float, float, float, float, float], bool]] = []
    rows: list[tuple[float, float, float, float, float, float, str, float]] = []

    with open(p, encoding="utf-8", errors="replace", newline="") as f:
        for raw_line in f:
            line = raw_line.strip()
            if not line:
                continue
            if line.startswith("# event: "):
                saw_rig_sep = True
                try:
                    ev = json.loads(line[len("# event: "):])
                except json.JSONDecodeError:
                    continue
                if isinstance(ev, dict):
                    ev["_row"] = len(rows)    # olay, bu indeksteki telemetri satırından önce geldi
                    events.append(ev)
                continue
            if line.startswith("#"):
                saw_rig_sep = True
                body = line[1:].strip()
                if body:
                    rig_comments.append(body)
                if ": " in body:
                    k, v = body.split(": ", 1)
                    try:
                        raw_meta[k.strip()] = json.loads(v)
                    except json.JSONDecodeError:
                        raw_meta[k.strip()] = v
                continue
            parts = [c.strip() for c in next(csv.reader([line]))]
            if header is None:
                if parts in (list(COLUMNS), list(OLD_COLUMNS)):   # eski kayıtlarda "gy" sütunu yok
                    header = parts
                    continue
                if tuple(parts) == RIG_COLUMNS:
                    header = list(RIG_COLUMNS)
                    rig_mode = True
                    rig_header_seen = True
                    saw_rig_sep = True
                    continue
                rig_vals = parse_rig_csv_row(line, strict_mode=True)
                if rig_vals is not None:
                    # 7 sütunlu farklı bir CSV başlığı görüldüyse (ör. a,b,c,d,e,f,g) başlıksız rig sayma
                    if first_bad_header is not None and len(first_bad_header) == 7:
                        non_binary_7col_seen = True
                        continue
                    header = list(RIG_COLUMNS)
                    rig_mode = True
                    rig_entries.append((rig_vals, False))
                    saw_rig_sep = False
                    continue
                if parse_rig_csv_row(line, strict_mode=False) is not None:
                    non_binary_7col_seen = True
                if first_bad_header is None:
                    first_bad_header = parts
                saw_rig_sep = True
                continue
            if rig_mode:
                if tuple(parts) == RIG_COLUMNS:
                    rig_header_seen = True
                    saw_rig_sep = True
                    continue
                rig_vals = parse_rig_csv_row(line, strict_mode=True)
                if rig_vals is None:
                    if parse_rig_csv_row(line, strict_mode=False) is not None:
                        non_binary_7col_seen = True
                    saw_rig_sep = True
                    continue
                rig_entries.append((rig_vals, saw_rig_sep))
                saw_rig_sep = False
                continue
            if len(parts) < 7:
                continue
            try:
                vals = [float(v) for v in parts[:6]]
            except ValueError:
                continue
            if not all(math.isfinite(v) for v in vals):
                continue
            try:
                gy = float(parts[7]) if len(parts) > 7 and parts[7] else math.nan
            except ValueError:
                gy = math.nan
            rows.append((vals[0], vals[1], vals[2], vals[3], vals[4], vals[5], parts[6], gy))

    if rig_mode and not rig_header_seen and non_binary_7col_seen:
        raise ValueError(
            f"Beklenen CSV sütunları {list(COLUMNS)} veya {list(RIG_COLUMNS)}: "
            f"{p.name} içinde 0/1 dışında sayısal mod değerleri var (Gerçek Rig kaydı değil)."
        )

    if header is None and first_bad_header is not None:
        raise ValueError(f"Beklenen CSV sütunları {list(COLUMNS)} veya {list(RIG_COLUMNS)}, bulunan: {first_bad_header}")

    if rig_mode:
        chosen, multi = _select_rig_run(rig_entries)
        labeled_modes = _label_rig_modes(chosen)
        rows = [
            (v[0], v[1], v[2], v[3], v[4], v[5], m, math.nan)
            for v, m in zip(chosen, labeled_modes)
        ]
        # Rig yorumlarını meta anahtarlarına (K, Ts, params) karıştırma: ayrı listede tut
        meta = {
            THETA_SIGN_KEY: THETA_SIGN_VALUE,
            "kaynak": "Real Rig (SwingUp_LQR_Final_log)",
            "rig_log": True,
            "Ts": 0.002,
        }
        if multi:
            meta["coklu_kosu_son"] = True
        if rig_comments:
            meta["rig_yorumlar"] = rig_comments
        events = []
    else:
        meta = raw_meta

    if len(rows) < 2:
        raise ValueError(f"Kayıtta karşılaştırma için en az 2 geçerli telemetri satırı olmalı ({p.name}).")

    arr = np.array([r[:6] for r in rows], dtype=float)
    modes = [r[6] for r in rows]
    flip = _convert_old_theta_sign(meta, events, p.name)
    dev = meta.get(DEVICE_THETA_KEY)
    if dev is not None and dev != THETA_SIGN_VALUE and dev not in OLD_THETA_SIGN_VALUES:
        raise ValueError(f"{p.name}: tanınmayan {DEVICE_THETA_KEY} değeri {dev!r} (beklenen "
                         f"{THETA_SIGN_VALUE!r} ya da {OLD_THETA_SIGN_VALUES[0]!r})")
    if dev in OLD_THETA_SIGN_VALUES:                          # yeni arayüz, eski firmware: yalnız telemetri
        flip = True
        meta["cihaz_theta_donusturuldu"] = True
    gy = np.array([r[7] for r in rows], dtype=float)
    if flip:
        arr[:, 3] *= -1.0                     # th
        arr[:, 4] *= -1.0                     # dth
        gy *= -1.0
    return RecordedSession(
        path=p,
        meta=meta,
        events=events,
        t=arr[:, 0],
        x=arr[:, 1],
        dx=arr[:, 2],
        th=arr[:, 3],
        dth=arr[:, 4],
        u=arr[:, 5],
        mode=modes,
        gy=gy if np.isfinite(gy).any() else None,
    )


def _flip_gain(K):
    """Eski kuralda (θ sağa +) yazılmış K'yı yeni kurala çevirir: θ ve θ̇ kazançlarının işareti ters."""
    if isinstance(K, (list, tuple)) and len(K) == 4 and all(isinstance(v, (int, float)) for v in K):
        return [K[0], K[1], -K[2], -K[3]]
    return K


def _convert_old_theta_sign(meta: dict, events: list[dict], name: str = "") -> bool:
    """Kayıt bütünüyle eski θ kuralındaysa (başlıkta theta_pozitif yok ya da "sag") başlıktaki ve olaylardaki
    K'ları ve θ taşıyan komut alanlarını yerinde çevirir, meta'yı yeni kurala işaretler ve True döndürür;
    telemetrinin θ, θ̇ sütunlarını çağıran çevirir. (cihaz_theta_pozitif ayrı ele alınır: load_recording.)"""
    sign = meta.get(THETA_SIGN_KEY)
    if sign == THETA_SIGN_VALUE:
        return False
    if sign is not None and sign not in OLD_THETA_SIGN_VALUES:
        raise ValueError(f"{name}: tanınmayan {THETA_SIGN_KEY} değeri {sign!r} (beklenen {THETA_SIGN_VALUE!r})")
    if "K" in meta:
        meta["K"] = _flip_gain(meta["K"])
    ack = meta.get("device_acknowledged_settings")
    if isinstance(ack, dict) and "K" in ack:
        ack["K"] = _flip_gain(ack["K"])
    for ev in events:
        fields = ev.get("fields")
        if ev.get("kind") == "command_sent" and isinstance(fields, dict):
            if "K" in fields:
                fields["K"] = _flip_gain(fields["K"])
            for key in ("dth", "th0_deg"):           # kick (eski biçim) ve reset: θ işaretli alanlar
                if isinstance(fields.get(key), (int, float)) and not isinstance(fields[key], bool):
                    fields[key] = -fields[key]
        settings = ev.get("settings")
        if ev.get("kind") == "pc_design_snapshot" and isinstance(settings, dict):
            if "K" in settings:
                settings["K"] = _flip_gain(settings["K"])
            sack = settings.get("device_acknowledged_settings")
            if isinstance(sack, dict) and "K" in sack:
                sack["K"] = _flip_gain(sack["K"])
    meta[THETA_SIGN_KEY] = THETA_SIGN_VALUE
    meta["theta_isareti_donusturuldu"] = True     # arayüz bilgi olarak gösterebilir
    return True


def _extract_replay_config(meta: dict, fallback_state=None):
    """Kayıt başlığından (veya eksikse AppState'ten) fiziksel model ve kontrol ayarlarını çıkarır."""
    fb_p = getattr(fallback_state, "p", None)
    fb_K = getattr(fallback_state, "K", None)
    fb_Ts = getattr(fallback_state, "Ts", 0.002)
    fb_su = getattr(fallback_state, "swingup", None)
    fb_catch = getattr(fallback_state, "catch_deg", CATCH_DEG)
    fb_release = getattr(fallback_state, "release_deg", RELEASE_DEG)
    fb_su_en = getattr(fallback_state, "swingup_enabled", True)
    fb_xref = getattr(fallback_state, "x_ref", 0.0)

    rig_profile_loaded = False
    if isinstance(meta.get("params"), dict):
        p = PendulumParams.from_dict(meta["params"])
    elif meta.get("rig_log"):
        # Gerçek düzenek logu ("Kayıttaki model" seçiliyken): mevcut sekmedeki tasarımdan bağımsız olarak
        # her zaman ölçülmüş Gerçek Rig profilini (config/params_gercek_rig.json) kullan.
        base_dir = getattr(fallback_state, "base_dir", None) or Path(__file__).resolve().parents[1]
        rig_cfg = Path(base_dir) / "config" / "params_gercek_rig.json"
        if not rig_cfg.exists():
            rig_cfg = Path(__file__).resolve().parents[1] / "config" / "params_gercek_rig.json"
        if rig_cfg.exists():
            p = load_params(rig_cfg)
            rig_profile_loaded = True
        else:
            p = copy.deepcopy(fb_p) if fb_p is not None else PendulumParams()
    else:
        p = copy.deepcopy(fb_p) if fb_p is not None else PendulumParams()

    Ts_raw = meta.get("device_Ts") or meta.get("Ts") or fb_Ts
    Ts = float(Ts_raw) if Ts_raw and float(Ts_raw) > 0 else 0.002

    su_raw = meta.get("swingup")
    if isinstance(su_raw, dict):
        # yalnız EnergySwingUp'ın bugün tanıdığı alanlar: eski kayıtlardaki kaldırılmış alanlar
        # (ör. E_target) hata vermesin, yeni alanlar (ör. E_ratio) da kendiliğinden okunsun
        su_kw = {k: float(v) for k, v in su_raw.items() if k in SWINGUP_FIELDS}
        # E_ratio'suz eski kayıtlar (E_target dönemi) 1.0 ile alındı; bugünkü varsayılan (1.05, #50 Aşama 2) değil
        su_kw.setdefault("E_ratio", LEGACY_E_RATIO)
        swingup = EnergySwingUp(**su_kw)
    else:
        swingup = copy.deepcopy(fb_su) if fb_su is not None else EnergySwingUp()

    catch_deg = float(meta.get("catch_deg", fb_catch))
    release_deg = float(meta.get("release_deg", fb_release))
    swingup_enabled = bool(meta.get("swingup_enabled", fb_su_en))
    x_ref = float(meta.get("x_ref", fb_xref))

    K_raw = meta.get("K")
    if K_raw is not None:
        K = np.asarray(K_raw, dtype=float).ravel()
    elif rig_profile_loaded:
        Q_lqr = list(getattr(fallback_state, "Q", [10.0, 1.0, 100.0, 1.0]))
        R_lqr = float(getattr(fallback_state, "R", 0.1))
        K = design_lqr(p, Q_lqr, [[R_lqr]], Ts=Ts)[0].ravel()
    elif fb_K is not None:
        K = np.asarray(fb_K, dtype=float).ravel()
    else:
        K = design_lqr(p, [10.0, 1.0, 100.0, 1.0], [[0.1]], Ts=Ts)[0].ravel()
    if K.size != 4 or not np.all(np.isfinite(K)):
        K = design_lqr(p, [10.0, 1.0, 100.0, 1.0], [[0.1]], Ts=Ts)[0].ravel()

    sup_p = copy.deepcopy(p)
    ack = meta.get("device_acknowledged_settings")
    if isinstance(ack, dict):
        if "K" in ack and len(ack["K"]) == 4:
            K = np.asarray(ack["K"], dtype=float).ravel()
        if "swingup" in ack:
            swingup_enabled = bool(ack["swingup"])
        if "catch_deg" in ack:
            catch_deg = float(ack["catch_deg"])
        if "release_deg" in ack:
            release_deg = float(ack["release_deg"])
        for k in SWINGUP_FIELDS:
            if k in ack:
                setattr(swingup, k, float(ack[k]))
        if "u_max" in ack:
            p.u_max = min(float(ack["u_max"]), p.motor.V_max) if p.input_mode == "voltage" else float(ack["u_max"])
            sup_p.u_max = p.u_max
        if "x_ref" in ack:
            x_ref = float(ack["x_ref"])
        if "fc_volt" in ack and sup_p.input_mode == "voltage" and sup_p.motor.alpha > 0:
            sup_p.motor.T_f = max(0.0, float(ack["fc_volt"])) * sup_p.motor.alpha * sup_p.motor.r_pulley / sup_p.motor.gear

    return p, sup_p, K, Ts, swingup, catch_deg, release_deg, swingup_enabled, x_ref


def _lqi_settings(meta: dict) -> tuple[float, float]:
    """LQI (Ki, lqi_ulim): cihazın onayladığı > kayıt başlığı > kapalı (Ki = 0). Onaylı ayarlarda K var ama Ki
    yoksa cihaz saf LQR çalışıyordur (Ki'siz set_gain Ki'yi 0 yapar)."""
    ack = meta.get("device_acknowledged_settings") or {}
    if "Ki" in ack:
        Ki = ack["Ki"]
    elif "K" in ack:
        Ki = 0.0
    else:
        Ki = meta.get("Ki", 0.0)
    ulim = ack.get("lqi_ulim", meta.get("lqi_ulim", LQI_ULIM))
    try:
        Ki, ulim = float(Ki), float(ulim)
    except (TypeError, ValueError):
        return 0.0, LQI_ULIM
    return (Ki if math.isfinite(Ki) else 0.0), (ulim if math.isfinite(ulim) and ulim >= 0 else LQI_ULIM)


def _catch_limits(meta: dict, fallback_state=None) -> dict:
    """LQR'a geçiş sınırları (catch_dth, catch_x, catch_dx): cihazın onayladığı > kayıt başlığı > AppState."""
    ack = meta.get("device_acknowledged_settings") or {}
    out = {}
    for k in CATCH_LIMIT_KEYS:
        v = ack.get(k, meta.get(k, getattr(fallback_state, k, None)))
        if v is not None:
            out[k] = float(v)
    return out


def _settings_at_row(session: RecordedSession, row: int, end_row: int | None = None) -> tuple[dict, list[str]]:
    """Kayıt olaylarını sırayla işleyerek `row` indeksli telemetri satırından önce geçerli ayarları çıkarır.

    Başlıktaki ayarlar kaydın açıldığı anı gösterir; kayıt sırasında gönderilip cihazca onaylanan
    set_param/set_gain komutları (command_sent + Ack olayları) ve PC tasarım anlık görüntüleri
    (pc_design_snapshot) üzerine uygulanır. Cihaz yeniden başlarsa (boot) onaylı ayarlar sıfırlanır.
    Dönüş: (etkin meta, deneme sırasında [row, end_row) onaylanan ayar anahtarları).
    """
    meta = dict(session.meta)
    ack = dict(meta.get("device_acknowledged_settings") or {})
    pending: deque = deque()
    later: set[str] = set()
    for ev in session.events:
        at = int(ev.get("_row", 0))
        before = at <= row
        kind = ev.get("kind")
        if kind == "command_sent":
            pending.append((ev.get("cmd"), dict(ev.get("fields") or {})))
        elif kind == "Ack":
            req = match_ack(pending, ev.get("cmd"))     # okuyucuyla aynı sıra kuralı ("?" dahil)
            if req is None:
                continue
            if not ev.get("ok", True) or req[0] not in ("set_param", "set_gain"):
                continue
            if before:
                ack.update(req[1])
                if req[0] == "set_gain" and "Ki" not in req[1]:
                    ack.pop("Ki", None)                     # Ki'siz set_gain = LQR (cihaz Ki'yi 0 yapar)
            elif end_row is None or at < end_row:
                later.update(req[1].keys())
        elif kind == "Event" and ev.get("name") == "boot":
            pending.clear()
            if before:
                ack = {}
        elif kind == "pc_design_snapshot" and before:
            snap = ev.get("settings")
            if isinstance(snap, dict):
                if not snap.get("lqi_enabled"):
                    # LQI alanları yalnız açıkken yazılır: kapalı anlık görüntü eski Ki'yi silmeli
                    for k in ("lqi_enabled", "q_i", "Ki", "lqi_ulim"):
                        meta.pop(k, None)
                meta.update({k: v for k, v in snap.items()
                             if k not in ("device_acknowledged_settings", THETA_SIGN_KEY, DEVICE_THETA_KEY)})
    meta["device_acknowledged_settings"] = ack
    return meta, sorted(later)


SIM_ACTION_NAMES = {"kick": "push", "pause": "pause", "reset": "reset"}


def _sim_actions_between(session: RecordedSession, row: int, end_row: int | None) -> list[str]:
    """[row, end_row) aralığında gönderilen yalnız-simülasyon komutları (kick/pause/reset). Karşılaştırma
    simülasyonu bunları modellemez: dürtme yapılmaz, duraklatma kayıt zamanını kaydırır."""
    found = []
    for ev in session.events:
        at = int(ev.get("_row", 0))
        if ev.get("kind") == "command_sent" and ev.get("cmd") in SIM_ACTION_NAMES and at >= row \
                and (end_row is None or at < end_row):
            name = SIM_ACTION_NAMES[ev["cmd"]]
            if name not in found:
                found.append(name)
    return found


def compare_recording_with_simulation(
    session: RecordedSession,
    *,
    active_only: bool = True,
    use_recorded_config: bool = True,
    fallback_state=None,
    realistic_sensor: bool = True,
    use_kalman: bool = True,
) -> ReplayComparison:
    """Kayıttaki denemeyi aynı başlangıç koşullu kapalı çevrim simülasyonuyla karşılaştırır.

    Simülasyon her zaman denemenin BAŞLAT anındaki (ilk WAIT/SWING_UP/BALANCE satırı) durum ve o ana kadar
    cihazın onayladığı ayarlarla başlar. active_only=False iken kaydın tamamı gösterilir; simülasyon eğrisi
    BAŞLAT anına kaydırılır, hata metrikleri yine yalnız aktif deneme aralığında hesaplanır.
    """
    n_rows = len(session.t)
    act = session.active_slice()
    has_active = any(m in ACTIVE_TRIAL_MODES for m in session.mode)
    if act.stop - act.start < 2:
        act, has_active = slice(0, n_rows), False
    # Gerçek Rig (SwingUp_LQR_Final_log) 's'/'b' ile yeni koşuya başlarken t_s saatini 0'a sıfırlar:
    # kayıt önceden başladıysa aktif dilimin ilk 1-2 satırı sıfırlama öncesinde kalabilir (ör. 69.5 s → 0.02 s).
    # Bu durumda aktif dilimi son saat sıfırlamasının sonrasından başlat.
    if act.stop - act.start >= 3:
        t_act_raw = session.t[act]
        resets = np.flatnonzero(np.diff(t_act_raw) < -0.5)
        if len(resets):
            new_start = act.start + int(resets[-1]) + 1
            if act.stop - new_start >= 2:
                act = slice(new_start, act.stop)
    shown = act if active_only else slice(0, n_rows)
    i_start = act.start if has_active else shown.start

    t0 = float(session.t[shown.start])
    t_seg = session.t[shown] - t0
    x_seg = session.x[shown]
    dx_seg = session.dx[shown]
    th_seg = session.th[shown]
    dth_seg = session.dth[shown]
    u_seg = session.u[shown]
    m_seg = session.mode[shown]

    if use_recorded_config:
        meta, changed_later = _settings_at_row(session, i_start, act.stop)
    else:
        meta, changed_later = {}, []
    sim_actions = _sim_actions_between(session, i_start, act.stop)
    p, sup_p, K, Ts, swingup, catch_deg, release_deg, swingup_enabled, x_ref = _extract_replay_config(
        meta, fallback_state=fallback_state
    )

    Ki, lqi_ulim = _lqi_settings(meta)
    sup = Supervisor(
        sup_p,
        K,
        swingup=swingup,
        catch_deg=catch_deg,
        release_deg=release_deg,
        swingup_enabled=swingup_enabled,
        Ki=Ki,
        lqi_ulim=lqi_ulim,
        Ts=Ts,
    )
    for k, v in _catch_limits(meta, fallback_state).items():
        if hasattr(sup, k):                 # Supervisor'ın desteklediği geçiş sınırları
            setattr(sup, k, v)
    lim = max(0.0, p.rail_half - 0.1)
    sup.x_ref = max(-lim, min(lim, x_ref))
    m_start = session.mode[i_start]
    if m_start == "BALANCE":
        sup.mode = Mode.BALANCE
    elif m_start == "WAIT":
        sup.mode = Mode.WAIT
    else:
        sup.start()

    s0 = [float(session.x[i_start]), float(session.dx[i_start]),
          float(session.th[i_start]), float(session.dth[i_start])]
    t_off = float(session.t[i_start]) - t0
    T = max(float(session.t[shown.stop - 1]) - float(session.t[i_start]), Ts)
    sensor = SensorModel.for_params(p, seed=0) if realistic_sensor else None
    sim = simulate_closed_loop(p, sup, s0, T, dt=Ts, sensor=sensor, use_kalman=use_kalman)
    sim_sum_src = sim
    sim = dc_replace(sim, t=sim.t + t_off)      # kaydın zaman eksenine (BAŞLAT anı) hizala

    # hata metrikleri: yalnız aktif deneme aralığı (tam kayıt modunda da)
    t_m = session.t[act] - t0
    th_m, x_m, u_m = session.th[act], session.x[act], session.u[act]
    th_sim_i = np.interp(t_m, sim.t, sim.th)
    x_sim_i = np.interp(t_m, sim.t, sim.x)
    u_sim_i = np.interp(t_m, sim.t, sim.u)
    err_th_deg = np.degrees(np.arctan2(np.sin(th_m - th_sim_i), np.cos(th_m - th_sim_i)))
    err_x = x_m - x_sim_i
    err_u = u_m - u_sim_i

    m_act = session.mode[act]
    # Kesin artan zaman maskesi (kümülatif maksimum ile: saat geri sıçrasa bile monotonic kalır)
    inc = np.zeros(len(t_m), dtype=bool)
    last_t = -math.inf
    for idx_t, tv in enumerate(t_m):
        if float(tv) > last_t:
            inc[idx_t] = True
            last_t = float(tv)
    rec_summary = compute_trial_summary(
        t_m[inc] - t_m[inc][0], x_m[inc], th_m[inc], u_m[inc],
        modes=[m for m, ok in zip(m_act, inc) if ok],
        u_max=p.u_max,
        rail_half=p.rail_half,
    )
    sim_summary = compute_trial_summary(
        sim_sum_src.t, sim_sum_src.x, sim_sum_src.th, sim_sum_src.u,
        modes=sim_sum_src.mode, u_max=p.u_max, rail_half=p.rail_half,
    )

    return ReplayComparison(
        session=session,
        t=t_seg,
        x=x_seg,
        dx=dx_seg,
        th=th_seg,
        dth=dth_seg,
        u=u_seg,
        mode=m_seg,
        sim=sim,
        params=p,
        K=K,
        # aktif dilim bitişteki ilk IDLE/FAULT örneğini dışarıda bırakır; denemenin NASIL bittiği özette görünsün
        rec_summary=(dc_replace(rec_summary, final_mode=str(session.mode[act.stop]))
                     if act.stop < len(session.mode) and session.mode[act.stop] in ("FAULT", "IDLE")
                     else rec_summary),
        sim_summary=sim_summary,
        t_start=t_off,
        changed_during_trial=changed_later,
        sim_actions_during_trial=sim_actions,
        k_unconfirmed=bool(
            session.meta.get("rig_log")
            or session.meta.get("protocol_mode") == "rig_csv"
            or (
                use_recorded_config
                and str(session.meta.get("kaynak", "")).startswith(("gerçek kart", "real device"))
                and "K" not in (meta.get("device_acknowledged_settings") or {})
            )
        ),
        x_ref=float(sup.x_ref),
        gy=session.gy[shown] if session.gy is not None else None,
        rmse_th_deg=float(np.sqrt(np.mean(err_th_deg ** 2))),
        rmse_x=float(np.sqrt(np.mean(err_x ** 2))),
        rmse_u=float(np.sqrt(np.mean(err_u ** 2))),
        max_err_th_deg=float(np.max(np.abs(err_th_deg))),
        max_err_x=float(np.max(np.abs(err_x))),
    )
