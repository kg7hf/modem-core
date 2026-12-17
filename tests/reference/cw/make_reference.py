#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Paul R. Decker (KG7HF)
"""Generate synthetic captures and the CW reference algorithm's expected output.

The C++ CwToneCanceller follows the bundled cw_fixed_lag.py reference to rounding. This script writes the
vectors the Catch2 reference tests (tests/m110_import/m110a/cw_tone_canceller_tests.cpp) compare against:
  keyed     a 600S burst at 10 dB SNR with a Markov-keyed 2000 Hz tone at C/I 0 dB on the band throughout (2.5 s)
  pileup    two steady tones 50 Hz apart over light noise, no burst (2.0 s)
  comb      a 600S burst at 30 dB SNR with a steady 1905 Hz tone 10 dB under the band, on one of the burst's own 15 Hz teeth (3.0 s):
            the comb rule refuses it (on_comb, share under -6 dB), so nothing is cancelled and the output is the input
For each: <name>.wav (the 16-bit input), <name>.report.json (the prototype's events and tracks), <name>.residual.f32 (the residual power
per 2400 Bd symbol, float32), and where a line is born <name>.cleaned.f32 (the prototype's cleaned audio in the WAV's integer units,
float32). manifest.json records the prototype's hash and this script's parameters.

usage: make_reference.py --prototype DIR --tx m110_tx_to_pcm.exe [--out tests/data/cw]
DIR holds cw_fixed_lag.py and canceller.py. The bursts are rendered with the transmitter CLI, 16-bit WAV.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import subprocess
import sys
import tempfile
import wave
from pathlib import Path

import numpy as np

FS = 48000
SYMBOL_RATE = 2400
SHORT_MESSAGE = "CW CANCELLER REFERENCE VECTOR ONE"
LONG_MESSAGE = "THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG 0123456789 " * 5
BURST_RMS = 3000.0  # the burst's level in 16-bit units (about -21 dBFS)
EDGE_S = 0.005      # raised-cosine keying edges


def read_wav(path: Path) -> np.ndarray:
    with wave.open(str(path), "rb") as w:
        assert w.getsampwidth() == 2 and w.getnchannels() == 1 and w.getframerate() == FS
        return np.frombuffer(w.readframes(w.getnframes()), dtype="<i2").astype(np.float64)


def write_wav(path: Path, x: np.ndarray) -> None:
    v = np.clip(np.round(x), -32768, 32767).astype("<i2")
    with wave.open(str(path), "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(FS)
        w.writeframes(v.tobytes())


def render_burst(tx: Path, message: str, work: Path) -> np.ndarray:
    out = work / "burst.wav"
    subprocess.run([str(tx), "--bits", "16", "600", "short", str(out), message], check=True, capture_output=True)
    x = read_wav(out)
    live = np.nonzero(np.abs(x) > 0)[0]
    return x[: live[-1] + 1]  # the trailing second of silence dropped


def scaled(burst: np.ndarray, rms: float) -> np.ndarray:
    return burst * (rms / math.sqrt(float(np.mean(burst ** 2))))


def white_noise(rng: np.random.Generator, count: int, burst_rms: float, snr_db: float) -> np.ndarray:
    """White noise whose power in a 3 kHz band is the burst's power over the SNR: the band is an eighth of 24 kHz."""
    band_noise_power = burst_rms ** 2 / 10 ** (snr_db / 10)
    return rng.normal(0.0, math.sqrt(band_noise_power * 8.0), count)


def markov_key(rng: np.random.Generator, count: int, down_ms: float, up_ms: float) -> np.ndarray:
    """A key state per sample from exponential dwells, with raised-cosine edges of EDGE_S."""
    state = np.zeros(count)
    n, down = 0, False
    while n < count:
        dwell = int(rng.exponential(down_ms if down else up_ms) * FS / 1000.0) + 1
        state[n: n + dwell] = 1.0 if down else 0.0
        n += dwell
        down = not down
    edge = int(EDGE_S * FS)
    smooth = np.convolve(state, np.ones(edge) / edge, mode="same")
    return np.clip(smooth, 0.0, 1.0)


def tone(hz: float, count: int, phase: float) -> np.ndarray:
    return np.cos(2 * np.pi * hz * np.arange(count) / FS + phase)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--prototype", required=True)
    ap.add_argument("--tx", required=True)
    ap.add_argument("--out", default=str(Path(__file__).resolve().parent))
    a = ap.parse_args()
    sys.path.insert(0, a.prototype)
    import cw_fixed_lag  # noqa: E402

    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    manifest = {"prototype_sha256": hashlib.sha256(Path(a.prototype, "cw_fixed_lag.py").read_bytes()).hexdigest(),
                "canceller_sha256": hashlib.sha256(Path(a.prototype, "canceller.py").read_bytes()).hexdigest(),
                "numpy": np.__version__, "lag_s": 0.5, "burst_rms": BURST_RMS, "vectors": {}}

    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        short_burst = render_burst(Path(a.tx), SHORT_MESSAGE, work)
        long_burst = render_burst(Path(a.tx), LONG_MESSAGE, work)

    vectors = {}
    # keyed: the burst 0.4 s in, 10 dB, a Markov-keyed 2000 Hz tone at C/I 0 dB (key-down power = burst power).
    rng = np.random.default_rng(930001)
    count = int(2.5 * FS)
    x = white_noise(rng, count, BURST_RMS, 10.0)
    start = int(0.4 * FS)
    x[start: start + len(short_burst)] += scaled(short_burst, BURST_RMS)
    key = markov_key(rng, count, 60.0, 100.0)
    x += key * tone(2000.0, count, 0.7) * (BURST_RMS * math.sqrt(2.0))
    vectors["keyed"] = (x, True, {"snr_db": 10.0, "cw_hz": 2000.0, "ci_db": 0.0, "key_down_ms": 60.0, "key_up_ms": 100.0, "burst": "600S short",
                                  "burst_start_s": 0.4, "seed": 930001})
    # pileup: two steady tones 50 Hz apart, light noise, no burst.
    rng = np.random.default_rng(930002)
    count = int(2.0 * FS)
    x = rng.normal(0.0, 200.0, count)
    x += 2000.0 * math.sqrt(2.0) * tone(2000.0, count, 0.3) + 2000.0 * math.sqrt(2.0) * tone(2050.0, count, 2.1)
    vectors["pileup"] = (x, True, {"tones_hz": [2000.0, 2050.0], "tone_rms": 2000.0, "noise_rms": 200.0, "seed": 930002})
    # comb: the long burst from 0.1 s at 30 dB, and a steady tone on one of its 15 Hz teeth, 10 dB under the band's power.
    rng = np.random.default_rng(930003)
    count = int(3.0 * FS)
    x = white_noise(rng, count, BURST_RMS, 30.0)
    start = int(0.1 * FS)
    burst = scaled(long_burst, BURST_RMS)[: count - start]
    x[start: start + len(burst)] += burst
    x += math.sqrt(2.0 * BURST_RMS ** 2 * 10 ** (-10.0 / 10)) * tone(1905.0, count, 1.3)
    vectors["comb"] = (x, False, {"snr_db": 30.0, "burst": "600S long", "burst_start_s": 0.1, "tone_hz": 1905.0, "tone_db": -10.0, "seed": 930003})

    for name, (x, keep_cleaned, params) in vectors.items():
        wav = out / f"{name}.wav"
        write_wav(wav, x)
        x = read_wav(wav)  # the rounded samples the test will read
        engine = cw_fixed_lag.FixedLagCanceller(lag_s=0.5)
        cleaned, residual = engine.run(x)
        report = engine.report()
        (out / f"{name}.report.json").write_text(json.dumps(report, indent=1), encoding="utf-8")
        cw_fixed_lag.per_symbol(residual).astype("<f4").tofile(out / f"{name}.residual.f32")
        if keep_cleaned:
            cleaned.astype("<f4").tofile(out / f"{name}.cleaned.f32")
        manifest["vectors"][name] = params | {"samples": len(x), "events": len(report["events"]), "tracks": len(report["tracks"]),
                                              "cleaned_stored": keep_cleaned}
        print(name, len(x), "samples;", [(e["event"], e["t_s"], e["hz"], e.get("share_db")) for e in report["events"]])
    (out / "manifest.json").write_text(json.dumps(manifest, indent=1), encoding="utf-8")
    # Keep redistribution terms with the standalone binary test-data pack.
    source = Path(__file__).resolve().parents[2] / "data" / "cw"
    for name in ("README.md", "COPYING"):
        (out / name).write_bytes((source / name).read_bytes())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
