"""Sistem tanılama testleri için sentetik kayıt üretimi: sanal ESP32 (fizik = bilinen parametreler, enkoder ve AS5600
nicemlemesi + Gauss gürültüsü) gerçek komutlarla sürülür, telemetrisi RecordedSession'a çevrilir."""

from __future__ import annotations

import copy
import json
import math
from pathlib import Path

import numpy as np

from pendulum_lab.comm import protocol as P
from pendulum_lab.comm.mock_device import MockDevice
from pendulum_lab.control.supervisor import Mode
from pendulum_lab.model.params import load_params
from pendulum_lab.recorder import RecordedSession

ROOT = Path(__file__).resolve().parents[1]


def true_params():
    """Bilinen 'gerçek' parametreler: params.json'dan biraz farklı (araç tasarım değerlerine yaslanmasın)."""
    p = load_params(ROOT / "config" / "params.json")
    p = copy.deepcopy(p)
    p.motor.Kt *= 1.12
    p.motor.Ke *= 1.12
    p.motor.R *= 0.95
    p.motor.T_f *= 0.8
    p.b = 0.4
    p.l *= 1.05
    p.c = 0.0008
    return p


def make_device(p, seed=3, x_noise=2e-5, th_noise=4e-4):
    dev = MockDevice(params=copy.deepcopy(p), seed=seed, realtime=False, x0=0.0, telemetry_hz=500)
    out = []
    dev.output = out.append
    dev.start()
    dev.sensor.x_noise_std, dev.sensor.th_noise_std = x_noise, th_noise
    dev.homed, dev.x_offset = True, 0.0
    dev.s = [0.0, 0.0, math.pi, 0.0]
    return dev, out


def run(dev, out, seconds, until_event=None):
    for _ in range(int(seconds / dev.Ts)):
        dev.step()
        if until_event and any(f'"evt":"{until_event}"'.encode() in o for o in out):
            break


def session_from_output(out) -> RecordedSession:
    rows = []
    for line in out:
        d = json.loads(line)
        if "n" in d:
            rows.append((d["t"], d["x"], d["dx"], d["th"], d["dth"], d["u"], d["mode"]))
    a = np.array([r[:6] for r in rows], float)
    return RecordedSession(path=Path("sentetik.csv"), meta={}, events=[], t=a[:, 0], x=a[:, 1], dx=a[:, 2],
                           th=a[:, 3], dth=a[:, 4], u=a[:, 5], mode=[r[6] for r in rows])


def step_recording(p, voltages=(2.0, 3.5, 5.0), dur=0.5, seed=3):
    """Her V için bir step komutu; aralarda araba ortaya elle (fizikte) geri konur."""
    dev, out = make_device(p, seed=seed)
    run(dev, out, 0.2)
    for V in voltages:
        dev.s = [0.0, 0.0, math.pi, 0.0]
        run(dev, out, 0.2)
        n_evt = sum(b'"evt":"step"' in o for o in out)
        dev.feed(P.encode_command("step", V=V, dur=dur))
        for _ in range(int(10 / dev.Ts)):
            dev.step()
            if sum(b'"evt":"step"' in o for o in out) > n_evt:
                break
        assert dev.sup.mode == Mode.IDLE
        run(dev, out, 0.1)
    return session_from_output(out), out


def swing_recording(p, amp_deg=12.0, seconds=25.0, seed=4):
    dev, out = make_device(p, seed=seed)
    dev.s = [0.0, 0.0, math.pi + math.radians(amp_deg), 0.0]
    run(dev, out, seconds)
    return session_from_output(out)
