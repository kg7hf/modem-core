#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Paul R. Decker (KG7HF)
"""Whole-burst CW cancellation reference. Requires NumPy.

Each interfering line is a target with a
frequency, a fading complex amplitude c(t) and a key state e(t) (down or up); the key state is NOT the track's existence: the track lives through
key-up gaps and the amplitude coasts on its prediction there.

  1. Lines: a Welch spectrum of the whole burst against its own running median (the smooth shape of our 110A signal and the noise). Whole-burst
     averaging smooths our signal's fading out of the spectrum, so no stationarity gate is needed. A peak more than LINE_DB above the background
     in 300..3300 Hz is a line; its frequency is refined on a zero-padded FFT of the whole burst.
  2. Measurement: the audio mixed down by the line frequency, low-passed (zero phase) to +-BAND_HZ and sampled every 1 ms: z = e c + v, where v is
     our signal plus noise inside the band (its power from the key-up samples).
  3. Tracking, a few rounds: (a) the key state: a two-state hidden Markov model with Morse-like dwell times, forward-backward over the burst,
     giving P(key down) per millisecond; (b) the amplitude: a complex random-walk Kalman filter plus RTS smoother, each measurement weighted by
     P(key down) (key up = a missed detection: predict only).
  4. Subtraction: 2 Re{P(down) c exp(j w n)} at 48 kHz.

usage: canceller.py one MIX.wav [--truth-cw CW.wav --truth-clean CLEAN.wav --gain G]   (lines found, and the canceller score when the truth is known)
"""
from __future__ import annotations

import argparse
import json
import math
import wave
from pathlib import Path

import numpy as np

FS = 48000
DECIM = 48                  # 1 ms steps
BAND_HZ = 100.0             # half-width of the narrow-band measurement: keying edges of 5 ms need about this much
LINE_DB = 10.0              # a line stands this far above the running median of the whole-burst spectrum
BACKGROUND_HZ = 150.0       # half-width of the running median that models our own signal's smooth spectrum
SEARCH = (300.0, 3300.0)
MAX_LINES = 3
SPREAD_HZ = 2.0             # the interferer's fading rate the amplitude model allows (Watterson 0.5 to 5 Hz)
P_DOWN_UP = 1.0 / 100.0     # per ms: key-down elements last about 60 to 180 ms at 20 wpm
P_UP_DOWN = 1.0 / 150.0     # per ms: gaps last about 60 to 420 ms
ROUNDS = 3


def read_wav(path: str) -> np.ndarray:
    with wave.open(path, "rb") as w:
        width, raw = w.getsampwidth(), w.readframes(w.getnframes())
    if width == 2:
        return np.frombuffer(raw, dtype="<i2").astype(np.float64)
    b = np.frombuffer(raw, dtype=np.uint8).reshape(-1, 3).astype(np.int32)
    v = b[:, 0] | (b[:, 1] << 8) | (b[:, 2] << 16)
    return np.where(v >= 1 << 23, v - (1 << 24), v).astype(np.float64)


def fft_filter(x: np.ndarray, taps: np.ndarray) -> np.ndarray:
    """Zero-phase FIR (the taps are centred): output n lines up with input n."""
    size = 1 << int(math.ceil(math.log2(len(x) + len(taps))))
    y = np.fft.ifft(np.fft.fft(x, size) * np.fft.fft(taps, size))
    half = (len(taps) - 1) // 2
    return y[half:half + len(x)]


def lowpass_taps(cutoff_hz: float, count: int = 2401) -> np.ndarray:
    t = (np.arange(count) - (count - 1) / 2) / FS
    h = 2 * cutoff_hz / FS * np.sinc(2 * cutoff_hz * t) * np.blackman(count)
    return h / h.sum()


def find_lines(x: np.ndarray) -> list[dict]:
    seg, hop = 8192, 4096
    window = np.hanning(seg)
    frames = np.lib.stride_tricks.sliding_window_view(x, seg)[::hop]
    psd = np.mean(np.abs(np.fft.rfft(frames * window, axis=1)) ** 2, axis=0)
    freqs = np.fft.rfftfreq(seg, 1 / FS)
    width = int(round(BACKGROUND_HZ / (FS / seg)))
    padded = np.pad(psd, width, mode="edge")
    background = np.median(np.lib.stride_tricks.sliding_window_view(padded, 2 * width + 1), axis=1)
    ratio_db = 10 * np.log10(psd / np.maximum(background, 1e-30))
    lines = []
    band = np.where((freqs >= SEARCH[0]) & (freqs <= SEARCH[1]))[0]
    for i in band[np.argsort(-ratio_db[band])]:
        if ratio_db[i] < LINE_DB or len(lines) >= MAX_LINES:
            break
        if ratio_db[i] < ratio_db[max(i - 1, 0)] or ratio_db[i] < ratio_db[min(i + 1, len(psd) - 1)]:
            continue
        if any(abs(freqs[i] - l["coarse_hz"]) < 30.0 for l in lines):
            continue
        lines.append({"coarse_hz": float(freqs[i]), "excess_db": round(float(ratio_db[i]), 1)})
    # refine each line on a zero-padded spectrum of the whole burst (sub-Hz)
    size = 1 << int(math.ceil(math.log2(len(x)))) + 1
    spectrum = np.abs(np.fft.rfft(x * np.hanning(len(x)), size))
    fine = np.fft.rfftfreq(size, 1 / FS)
    for l in lines:
        near = np.where(np.abs(fine - l["coarse_hz"]) < 4.0)[0]
        k = near[np.argmax(spectrum[near])]
        a, b, c = np.log(spectrum[k - 1:k + 2] + 1e-30)
        offset = 0.5 * (a - c) / (a - 2 * b + c) if (a - 2 * b + c) != 0 else 0.0
        l["hz"] = float(fine[k] + offset * (fine[1] - fine[0]))
    return lines


def key_posterior(z: np.ndarray, c: np.ndarray, pc: np.ndarray, noise: float) -> np.ndarray:
    """P(key down) per step: two-state HMM, forward-backward; down: z ~ CN(c, noise + pc), up: z ~ CN(0, noise)."""
    var_down = noise + pc
    ll_down = -np.log(var_down) - np.abs(z - c) ** 2 / var_down
    ll_up = -math.log(noise) - np.abs(z) ** 2 / noise
    m = np.maximum(ll_down, ll_up)
    like = np.stack([np.exp(ll_up - m), np.exp(ll_down - m)], axis=1)       # [up, down]
    trans = np.array([[1 - P_UP_DOWN, P_UP_DOWN], [P_DOWN_UP, 1 - P_DOWN_UP]])
    n = len(z)
    fwd = np.empty((n, 2))
    f = np.array([0.5, 0.5])
    for k in range(n):
        f = (f @ trans) * like[k]
        f /= f.sum()
        fwd[k] = f
    post = np.empty(n)
    b = np.array([1.0, 1.0])
    for k in range(n - 1, -1, -1):
        p = fwd[k] * b
        post[k] = p[1] / p.sum()
        b = trans @ (like[k] * b)
        b /= b.sum()
    return post


def amplitude_smoother(z: np.ndarray, p_down: np.ndarray, noise: float, power: float) -> tuple[np.ndarray, np.ndarray]:
    """Complex random-walk Kalman filter + RTS smoother for c; a measurement counts in proportion to P(key down) (key up: predict only).
    Starts at the steady-state uncertainty of the walk, not a guess."""
    q = power * (2 * math.pi * SPREAD_HZ * DECIM / FS) ** 2
    p_steady = 0.5 * (q + math.sqrt(q * q + 4 * q * noise))                # the scalar DARE: the prior variance a filter settles to
    n = len(z)
    c, p = 0j, p_steady + power
    c_prior, p_prior, c_post, p_post = np.empty(n, complex), np.empty(n), np.empty(n, complex), np.empty(n)
    for k in range(n):
        c_prior[k], p_prior[k] = c, p
        w = p_down[k]
        if w > 1e-3:
            r = noise / w
            gain = p / (p + r)
            c = c + gain * (z[k] - c)
            p = (1 - gain) * p
        c_post[k], p_post[k] = c, p
        p = p + q
    cs, ps = c_post.copy(), p_post.copy()
    for k in range(n - 2, -1, -1):
        g = p_post[k] / p_prior[k + 1]
        cs[k] = c_post[k] + g * (cs[k + 1] - c_prior[k + 1])
        ps[k] = p_post[k] + g * g * (ps[k + 1] - p_prior[k + 1])
    return cs, ps


def track_line(x: np.ndarray, line: dict, taps: np.ndarray, n: np.ndarray) -> np.ndarray:
    """One line tracked on x (steps 2 and 3): its reconstruction at 48 kHz; the line's duty, noise and power are recorded in it."""
    w = 2 * math.pi * line["hz"] / FS
    base = fft_filter(x * np.exp(-1j * w * n), taps)
    z = base[::DECIM]
    power = float(np.percentile(np.abs(z) ** 2, 90))                    # key-down level, roughly
    noise = float(np.percentile(np.abs(z) ** 2, 10)) + 1e-12            # key-up level: our signal plus noise in the band
    p_down = (np.abs(z) ** 2 > 4 * noise).astype(float)
    for _round in range(ROUNDS):
        c, pc = amplitude_smoother(z, p_down, noise, power)
        p_down = key_posterior(z, c, pc, noise)
        up = p_down < 0.1
        if up.sum() > 100:
            noise = float(np.mean(np.abs(z[up]) ** 2)) + 1e-12
    steps = np.arange(len(z)) * DECIM
    soft = p_down * c
    zr = np.interp(n, steps, soft.real) + 1j * np.interp(n, steps, soft.imag)
    line.update(duty=round(float(p_down.mean()), 3), noise=noise, power=power)
    return 2.0 * np.real(zr * np.exp(1j * w * n))


def cancel(x: np.ndarray) -> tuple[np.ndarray, list[dict]]:
    """Version 1 (P28): x with every line found subtracted, each line tracked on x itself, and what was found."""
    lines = find_lines(x)
    out = x.copy()
    taps = lowpass_taps(BAND_HZ)
    n = np.arange(len(x))
    for line in lines:
        out -= track_line(x, line, taps, n)
    return out, lines


SIC_ROUNDS = 3


def cancel_v2(x: np.ndarray) -> tuple[np.ndarray, list[dict]]:
    """Version 2, for close stations (the pile-up): successive cancellation. Lines strongest first; each is tracked on x minus every OTHER line's
    current reconstruction, and the whole set is re-estimated SIC_ROUNDS times, so a neighbour 50 Hz away no longer sits in a station's own
    narrow band. With one line it is exactly version 1."""
    lines = sorted(find_lines(x), key=lambda l: -l["excess_db"])
    taps = lowpass_taps(BAND_HZ)
    n = np.arange(len(x))
    recon = [np.zeros(len(x)) for _ in lines]
    for _round in range(SIC_ROUNDS if len(lines) > 1 else 1):
        for i, line in enumerate(lines):
            others = sum((recon[j] for j in range(len(lines)) if j != i), np.zeros(len(x)))
            recon[i] = track_line(x - others, line, taps, n)
    return x - sum(recon, np.zeros(len(x))), lines


def score(cleaned: np.ndarray, mix: np.ndarray, clean: np.ndarray) -> dict:
    """The canceller's error score against the truth (design note 3.4, the GOSPA analogue). interferer = mix - clean; estimate = mix - cleaned.
    depth_db: interferer energy over what is left of it (higher is better); damage_db: the energy removed that was not interference, relative to
    our signal (lower is better; 'false track' energy)."""
    interferer = mix - clean
    estimate = mix - cleaned
    left = interferer - estimate
    e_i, e_left, e_clean = float(np.sum(interferer ** 2)), float(np.sum(left ** 2)), float(np.sum(clean ** 2))
    return {"depth_db": round(10 * math.log10(e_i / max(e_left, 1e-12)), 1) if e_i > 0 else None,
            "residual_over_signal_db": round(10 * math.log10(max(e_left, 1e-12) / e_clean), 1)}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    o = sub.add_parser("one")
    o.add_argument("mix")
    o.add_argument("--truth-clean", default="")
    a = ap.parse_args()
    x = read_wav(a.mix)
    cleaned, lines = cancel(x)
    result = {"lines": lines}
    if a.truth_clean:
        result["score"] = score(cleaned, x, read_wav(a.truth_clean))
    print(json.dumps(result, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
