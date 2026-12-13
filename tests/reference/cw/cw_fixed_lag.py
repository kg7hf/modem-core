#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Paul R. Decker (KG7HF)
"""The tracking CW canceller reference in fixed-lag form. Requires NumPy.

canceller.py's cancel_v2 sees the whole burst. The receiver is a stream, so the core needs a canceller that decides each sample with a fixed
look-ahead L. This prototype is that form, in blocks: every BLOCK seconds it
  1. looks for lines on the last ANALYSIS seconds of audio up to the look-ahead edge (now + L): canceller.py's Welch line detector;
  2. keeps tracks: a line seen within TRACK_MATCH_HZ of a track updates it; a new line is born after BIRTH consecutive analyses if it carries
     SHARE_FLOOR_DB of the band's power (a line on the burst's own comb, below, COMB_SHARE_DB); a track not seen for DEATH seconds dies
     (between, it coasts: key-up is a missed detection, not the end of the track);
  3. tracks every live line on the last TRACK seconds up to the edge, strongest first, each on the audio minus the other lines' reconstruction
     (successive cancellation), with canceller.py's tracker: the key state by a two-state HMM, the amplitude by a Kalman filter and RTS smoother;
  4. subtracts the lines from the block's output samples [now - BLOCK, now), each of which has at least L of audio after it in the tracker.
The output is aligned with the input (the delay L is the stream's, not the file's), so it decodes as any capture does. It runs over the whole
capture, including the idle line before the burst, so cancellation precedes acquisition and mode detection.

Two adaptations address different keying rates:
  - the key's dwell times are learned per track (Baum-Welch on the HMM's transitions), instead of fixed at Morse's 100 and 150 ms;
  - the narrow band follows the learned key-down dwell: +-100 Hz sampled at 1 kHz for Morse, steady or slow pulses, up to +-400 Hz at 4 kHz for
    a key that stays down a few milliseconds, so the measurement resolves its edges.

The burst's own lines. The body's data randomizer restarts every 160 symbols, and at 150 to 1200 bps its 20 probe symbols per 40-symbol
frame are fixed, so every 160 symbols (four frames) carry the same 80 probe symbols: lines every 2400 / 160 = 15 Hz, at multiples of 15 Hz
moved by the burst's frequency offset (the 1800 Hz carrier is one). The preamble repeats every 480 symbols (0.2 s; a 5 Hz grid). At high
SNR the strongest lines stand 10 to 12.5 dB over the detector's local median, as keyed and pulsed CW at C/I 0 dB do, so the detector's
excess alone does not separate them. Nor
does a candidate's power: the strongest teeth carry up to -9 dB of the band's power at 30 dB, and a pulsed tone at C/I 0 dB (6 dB below
the burst on average) as little. So a candidate is tested against the comb itself: the teeth across the band, away from the line, vote
for the comb's offset, and when the comb is there and the line is on it, the line is born only if the tracker, run on it once, finds its tone
carrying COMB_SHARE_DB of the band's power. A CW on the comb at C/I 0 to -5 dB can fail that test and go uncancelled: the cost of the rule.
Every other line must carry SHARE_FLOOR_DB. That removes the preamble's lines in the first analyses, before the comb shows in the window
(a 1 s window on 2400S at 30 dB drew 17 to 24 votes): those lines carried -18.4 dB of the band's power or less on the dev renders, and a
CW's first birth at C/I -10 to +10 dB carried -12.6 dB or more.

The residual: per step, the expected power of what the subtraction leaves of a line, 2 (p (1 - p) |c|^2 + p var(c)) with p = P(key down) and
c the amplitude's posterior mean and variance, summed over lines. Written per symbol (2400 Bd, from the capture's first sample) for the
decoder's per-symbol weighting.

usage: cw_fixed_lag.py clean IN.wav OUT.wav [--lag 0.5] [--residual OUT.csv] [--report OUT.json] [--truth-clean CLEAN.wav]
       cw_fixed_lag.py lines IN.wav                    (the lines each analysis finds, no cancellation)
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import wave
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parent))
import canceller  # noqa: E402

FS = canceller.FS
SYMBOL_RATE = 2400
LAG_S = 0.5            # the look-ahead every output sample has
BLOCK_S = 0.25         # how often lines are looked for and the tracks run
ANALYSIS_S = 4.0       # the line detector's window, up to the look-ahead edge
TRACK_S = 2.0          # the tracker's window, up to the look-ahead edge: history before the output block, and L after it
BIRTH = 2              # a line is a track once seen in this many consecutive analyses
DEATH_S = 3.0          # a track not seen for this long dies (longer than any Morse gap)
TRACK_MATCH_HZ = 5.0   # a line within this of a track is that track
MIN_ANALYSIS = 8192 * 2  # samples: two Welch segments
BANDS = ((100.0, 48), (200.0, 24), (400.0, 12))  # (half-width Hz, decimation): 1, 2 and 4 kHz steps
INITIAL_DWELL_MS = (5.0, 8.0)                    # key down, key up: a new track starts in the widest band, and narrows as its dwell is learned
ROUNDS = 3
EXPONENTIAL_P10 = -math.log(0.9)  # the 10th percentile of an exponential variable over its mean
COMB_HZ = 15.0          # the burst's own lines: 2400 Bd over the data randomizer's 160 symbols
COMB_TOLERANCE_HZ = 1.5  # a line this close to the comb's teeth is on the comb
COMB_PEAK_HZ = 0.5      # a tooth is the strongest bin this close to its position (the channel's fading widens it)
COMB_LEVEL_HZ = 7.0     # a tooth stands over the mean log power within this of it
COMB_TOOTH_DB = 10.0    # a position votes by how far its tooth stands over the level beyond this, to 20 dB at most
COMB_EXCLUDE_HZ = 100.0  # teeth this close to the line do not vote for it (a pulsed tone's own sidebands)
COMB_PRESENT_DB = 60.0  # the comb is there when its offset has this many votes (the burst's own at 24 and 30 dB on the dev renders: 97 at
                        # the first analysis, a 1 s window, and 120 to 1650 after)
COMB_SHARE_DB = -6.0    # a line on the comb is born only if its tone carries this share of the search band's power
SHARE_FLOOR_DB = -16.0  # ... and every other line only if it carries this share


def write_wav(path: str, x: np.ndarray, like: str) -> None:
    """x written with the sample format of the WAV `like` (16 or 24 bit mono, 48 kHz), clipped to its range."""
    with wave.open(like, "rb") as w:
        width, channels, rate = w.getsampwidth(), w.getnchannels(), w.getframerate()
    top = float((1 << (8 * width - 1)) - 1)
    v = np.clip(np.round(x), -top - 1, top).astype(np.int64)
    if width == 2:
        raw = v.astype("<i2").tobytes()
    else:
        u = (v & 0xFFFFFF).astype(np.uint32)
        raw = np.stack([u & 0xFF, (u >> 8) & 0xFF, (u >> 16) & 0xFF], axis=1).astype(np.uint8).tobytes()
    with wave.open(path, "wb") as w:
        w.setnchannels(channels)
        w.setsampwidth(width)
        w.setframerate(rate)
        w.writeframes(raw)


def key_posterior(z: np.ndarray, c: np.ndarray, pc: np.ndarray, noise: float, trans: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """canceller.key_posterior with the transitions given, and their Baum-Welch re-estimate: P(key down) per step and the new [[up->up,
    up->down], [down->up, down->down]]."""
    var_down = noise + pc
    ll_down = -np.log(var_down) - np.abs(z - c) ** 2 / var_down
    ll_up = -math.log(noise) - np.abs(z) ** 2 / noise
    m = np.maximum(ll_down, ll_up)
    like = np.stack([np.exp(ll_up - m), np.exp(ll_down - m)], axis=1)
    n = len(z)
    fwd = np.empty((n, 2))
    f = np.array([0.5, 0.5])
    for k in range(n):
        f = (f @ trans) * like[k]
        f /= f.sum()
        fwd[k] = f
    bwd = np.empty((n, 2))
    b = np.array([1.0, 1.0])
    for k in range(n - 1, -1, -1):
        bwd[k] = b
        b = trans @ (like[k] * b)
        b /= b.sum()
    post2 = fwd * bwd
    post2 /= post2.sum(axis=1, keepdims=True)
    # expected transitions: xi_k(i, j) ~ fwd_{k-1}(i) trans(i, j) like_k(j) bwd_k(j)
    xi = fwd[:-1, :, None] * trans[None, :, :] * (like[1:] * bwd[1:])[:, None, :]
    xi /= xi.sum(axis=(1, 2), keepdims=True)
    counts = xi.sum(axis=0) + 1.0  # one pseudo-count each, so a short window cannot zero a transition
    learned = counts / counts.sum(axis=1, keepdims=True)
    return post2[:, 1], learned


def amplitude_smoother(z: np.ndarray, p_down: np.ndarray, noise: float, power: float, decim: int) -> tuple[np.ndarray, np.ndarray]:
    """canceller.amplitude_smoother at a step of `decim` samples (its process noise scales with the step)."""
    q = power * (2 * math.pi * canceller.SPREAD_HZ * decim / FS) ** 2
    p_steady = 0.5 * (q + math.sqrt(q * q + 4 * q * noise))
    n = len(z)
    c, p = 0j, p_steady + power
    c_prior, p_prior, c_post, p_post = np.empty(n, complex), np.empty(n), np.empty(n, complex), np.empty(n)
    for k in range(n):
        c_prior[k], p_prior[k] = c, p
        w = p_down[k]
        if w > 1e-3:
            gain = p / (p + noise / w)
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


def trans_of(down_ms: float, up_ms: float, step_ms: float) -> np.ndarray:
    p_ud = min(0.5, step_ms / up_ms)
    p_du = min(0.5, step_ms / down_ms)
    return np.array([[1 - p_ud, p_ud], [p_du, 1 - p_du]])


BAND_RESOLUTION = 2000.0  # Hz ms: a band of half-width B resolves key-downs of BAND_RESOLUTION / B ms and longer (its filter's time spread)


def band_for(down_ms: float) -> tuple[float, int]:
    """The narrowest band whose filter resolves a key-down of down_ms."""
    for half, decim in BANDS:
        if down_ms >= BAND_RESOLUTION / half:
            return half, decim
    return BANDS[-1]


def initial_noise(z: np.ndarray, half: float, decim: int) -> float:
    """The band's noise (our signal plus noise) before the tracker has a key state: the smaller of two estimates.
    - From the quietest steps: the band's noise is complex Gaussian, so |z|^2 is exponential and its 10th percentile is -ln(0.9) = 0.105 of
      its mean (canceller.py took the percentile itself, ten times low, and started most key-up steps as key-down). Right while the key is up
      a tenth of the time or more; a tone that never keys up (a faded carrier) puts its own fades there instead.
    - From the band's edge: our signal is flat across the band, and a faded or slowly keyed tone has little energy at its edge, so the edge's
      density times the band's width is the noise. Fast keying spreads to the edge, so this one reads high there."""
    p10 = float(np.percentile(np.abs(z) ** 2, 10)) / EXPONENTIAL_P10
    spectrum = np.abs(np.fft.fft(z)) ** 2 / len(z) ** 2
    freqs = np.abs(np.fft.fftfreq(len(z), decim / FS))
    edge = (freqs > 0.5 * half) & (freqs < 0.85 * half)
    inside = freqs < half
    edge_estimate = float(spectrum[edge].mean() * inside.sum()) if edge.any() else p10
    return min(p10, edge_estimate) + 1e-12


COMB_STEP_HZ = 0.25  # the offsets the teeth are measured at, over one spacing


def comb_teeth(x: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """The comb's evidence in x: for each offset (rows, COMB_STEP_HZ apart over one spacing) and each multiple k of COMB_HZ in the search
    band (columns), how far the tooth at k COMB_HZ + offset stands over the local level beyond COMB_TOOTH_DB, in dB from 0 to 20. Returns
    (teeth, offsets, k). A zero-padded spectrum of the whole analysis, so a tooth is as narrow as the analysis allows."""
    size = 1 << (int(math.ceil(math.log2(len(x)))) + 1)
    step = FS / size
    level_bins, peak_bins = int(round(COMB_LEVEL_HZ / step)), int(round(COMB_PEAK_HZ / step))
    lo = max(0, int(canceller.SEARCH[0] / step) - level_bins - peak_bins)
    hi = int(canceller.SEARCH[1] / step) + level_bins + peak_bins + 2
    db = 10.0 * np.log10(np.abs(np.fft.rfft(x * np.hanning(len(x)), size)[lo:hi]) ** 2 + 1e-30)
    sums = np.concatenate(([0.0], np.cumsum(db)))
    index = np.arange(len(db))
    first, last = np.clip(index - level_bins, 0, len(db)), np.clip(index + level_bins + 1, 0, len(db))
    over = db - (sums[last] - sums[first]) / (last - first)
    peak = np.lib.stride_tricks.sliding_window_view(np.pad(over, peak_bins, mode="edge"), 2 * peak_bins + 1).max(axis=1)
    offsets = np.arange(0.0, COMB_HZ, COMB_STEP_HZ)
    k = np.arange(math.ceil(canceller.SEARCH[0] / COMB_HZ), math.floor(canceller.SEARCH[1] / COMB_HZ) + 1)
    bins = np.clip(np.round((k[None, :] * COMB_HZ + offsets[:, None]) / step).astype(int) - lo, 0, len(peak) - 1)
    return np.clip(peak[bins] - COMB_TOOTH_DB, 0.0, 20.0), offsets, k


def comb_offset(teeth: np.ndarray, offsets: np.ndarray, k: np.ndarray, hz: float) -> tuple[float, float, float]:
    """The comb measured on the teeth away from a line at hz: (its offset, the votes for it, the line's distance from its nearest tooth).
    The offset is the one with the most votes. The preamble's 0.2 s segment puts teeth every 5 Hz, but those at multiples of 15 Hz stand out
    most (9 to 25 percent more votes on the dev renders), and in the body only they remain."""
    votes = teeth[:, np.abs(k * COMB_HZ - hz) > COMB_EXCLUDE_HZ].sum(axis=1)
    best = int(np.argmax(votes))
    apart = (hz - offsets[best]) % COMB_HZ
    return float(offsets[best]), float(votes[best]), float(min(apart, COMB_HZ - apart))


@dataclass
class Track:
    hz: float
    born_s: float
    last_seen_s: float
    excess_db: float
    down_ms: float = INITIAL_DWELL_MS[0]
    up_ms: float = INITIAL_DWELL_MS[1]
    duty: float = 0.0
    tone_power: float = 0.0  # the reconstruction's power at 48 kHz, from the last run of the tracker
    blocks: int = 0
    history: list = field(default_factory=list)


class FixedLagCanceller:
    def __init__(self, lag_s: float = LAG_S, block_s: float = BLOCK_S):
        self.lag = int(round(lag_s * FS))
        self.block = int(round(block_s * FS))
        self.analysis = int(round(ANALYSIS_S * FS))
        self.track_len = int(round(TRACK_S * FS))
        if self.track_len < self.lag + self.block + FS // 2:
            self.track_len = self.lag + self.block + FS // 2  # at least half a second of history before the output block
        self.taps = {half: canceller.lowpass_taps(half) for half, _ in BANDS}
        self.tracks: list[Track] = []
        self.candidates: dict[float, int] = {}
        self.refused: list[float] = []
        self.events: list[dict] = []

    def _share_db(self, x: np.ndarray, hz: float, edge: int) -> float:
        """A candidate's tone power over the search band's power: the tracker run once on the line, over its window up to the edge."""
        start = max(0, edge - self.track_len)
        segment = x[start:edge]
        trial = Track(hz=hz, born_s=0.0, last_seen_s=0.0, excess_db=0.0)
        self._track(segment, trial, start)
        spectrum = np.abs(np.fft.rfft(segment)) ** 2
        freqs = np.fft.rfftfreq(len(segment), 1 / FS)
        band = 2.0 * float(spectrum[(freqs >= canceller.SEARCH[0]) & (freqs <= canceller.SEARCH[1])].sum()) / len(segment) ** 2
        return round(10.0 * math.log10(max(trial.tone_power, 1e-30) / max(band, 1e-30)), 1)

    def _associate(self, lines: list[dict], now_s: float, analysis: np.ndarray, x: np.ndarray, edge: int) -> None:
        seen_candidates: dict[float, int] = {}
        teeth = None
        for line in lines:
            track = next((t for t in self.tracks if abs(t.hz - line["hz"]) < TRACK_MATCH_HZ), None)
            if track is not None:
                track.hz, track.last_seen_s, track.excess_db = line["hz"], now_s, line["excess_db"]
                continue
            key = next((k for k in self.candidates if abs(k - line["hz"]) < TRACK_MATCH_HZ), None)
            count = (self.candidates.get(key, 0) if key is not None else 0) + 1
            if count < BIRTH:
                seen_candidates[line["hz"]] = count
                continue
            if teeth is None:
                teeth = comb_teeth(analysis)
            offset, votes, apart = comb_offset(*teeth, line["hz"])
            on_comb = votes >= COMB_PRESENT_DB and apart <= COMB_TOLERANCE_HZ
            event = {"t_s": round(now_s, 3), "hz": round(line["hz"], 2), "excess_db": line["excess_db"], "comb_offset_hz": offset, "comb_db": round(votes, 1),
                     "comb_apart_hz": round(apart, 2), "on_comb": on_comb, "share_db": self._share_db(x, line["hz"], edge)}
            if event["share_db"] >= (COMB_SHARE_DB if on_comb else SHARE_FLOOR_DB):
                self.tracks.append(Track(hz=line["hz"], born_s=now_s, last_seen_s=now_s, excess_db=line["excess_db"]))
                self.events.append({"event": "birth"} | event)
                continue
            # refused (a line of the burst's own, or too weak to matter): it stays a candidate, tested again at each analysis; the report
            # lists each refused line once
            seen_candidates[line["hz"]] = count
            if not any(abs(hz - line["hz"]) < TRACK_MATCH_HZ for hz in self.refused):
                self.refused.append(line["hz"])
                self.events.append({"event": "refused"} | event)
        self.candidates = seen_candidates
        for track in [t for t in self.tracks if now_s - t.last_seen_s > DEATH_S]:
            self.tracks.remove(track)
            self.events.append({"t_s": round(now_s, 3), "event": "death", "hz": round(track.hz, 2)})

    def _track(self, x: np.ndarray, track: Track, start: int) -> tuple[np.ndarray, np.ndarray]:
        """One line on the segment x (which starts at capture sample `start`): its reconstruction and its residual power, both at 48 kHz."""
        half, decim = band_for(track.down_ms)
        n = np.arange(start, start + len(x))
        w = 2 * math.pi * track.hz / FS
        z = canceller.fft_filter(x * np.exp(-1j * w * n), self.taps[half])[::decim]
        power = float(np.percentile(np.abs(z) ** 2, 90))
        noise = initial_noise(z, half, decim)
        p_down = (np.abs(z) ** 2 > 4 * noise).astype(float)
        step_ms = decim * 1000.0 / FS
        trans = trans_of(track.down_ms, track.up_ms, step_ms)
        for _round in range(ROUNDS):
            c, pc = amplitude_smoother(z, p_down, noise, power, decim)
            p_down, learned = key_posterior(z, c, pc, noise, trans)
            trans = learned
            # the band's noise (our signal plus noise): the EM update over every step, key down and key up, so a tone that is always down
            # (a faded carrier) does not leave it at the fades' depth
            noise = float(np.mean(p_down * (np.abs(z - c) ** 2 + pc) + (1.0 - p_down) * np.abs(z) ** 2)) + 1e-12
        # the learned dwell times carry to the next block, smoothed, so one window cannot swing the band
        down_ms = step_ms / max(trans[1, 0], 1e-6)
        up_ms = step_ms / max(trans[0, 1], 1e-6)
        track.down_ms = float(np.clip(0.5 * track.down_ms + 0.5 * down_ms, 1.0, 2000.0))
        track.up_ms = float(np.clip(0.5 * track.up_ms + 0.5 * up_ms, 1.0, 5000.0))
        track.duty = float(p_down.mean())
        track.tone_power = 2.0 * float(np.mean(np.abs(p_down * c) ** 2))  # a real tone of amplitude A has |c| = A / 2
        steps = np.arange(len(z)) * decim
        soft = p_down * c
        local = np.arange(len(x))
        zr = np.interp(local, steps, soft.real) + 1j * np.interp(local, steps, soft.imag)
        residual = 2.0 * (p_down * (1.0 - p_down) * np.abs(c) ** 2 + p_down * pc)
        return 2.0 * np.real(zr * np.exp(1j * w * n)), np.interp(local, steps, residual)

    def run(self, x: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """The cleaned capture and the residual power per sample."""
        total = len(x)
        out = x.copy()
        residual = np.zeros(total)
        for first in range(0, total, self.block):
            last = min(total, first + self.block)
            edge = min(total, last + self.lag)
            now_s = edge / FS
            a0 = max(0, edge - self.analysis)
            if edge - a0 >= MIN_ANALYSIS:
                self._associate(canceller.find_lines(x[a0:edge]), now_s, x[a0:edge], x, edge)
            if not self.tracks:
                continue
            t0 = max(0, edge - self.track_len)
            segment = x[t0:edge]
            ordered = sorted(self.tracks, key=lambda t: -t.excess_db)
            recon = {id(t): np.zeros(len(segment)) for t in ordered}
            res = {id(t): np.zeros(len(segment)) for t in ordered}
            for _round in range(canceller.SIC_ROUNDS if len(ordered) > 1 else 1):
                for track in ordered:
                    others = sum((recon[id(o)] for o in ordered if o is not track), np.zeros(len(segment)))
                    recon[id(track)], res[id(track)] = self._track(segment - others, track, t0)
            lo, hi = first - t0, last - t0
            out[first:last] -= sum((recon[id(t)][lo:hi] for t in ordered), np.zeros(hi - lo))
            residual[first:last] += sum((res[id(t)][lo:hi] for t in ordered), np.zeros(hi - lo))
            for track in ordered:
                track.blocks += 1
                if track.blocks % 4 == 1:
                    track.history.append({"t_s": round(first / FS, 2), "hz": round(track.hz, 2), "down_ms": round(track.down_ms, 1),
                                          "up_ms": round(track.up_ms, 1), "duty": round(track.duty, 3)})
        return out, residual

    def report(self) -> dict:
        return {"lag_s": self.lag / FS, "block_s": self.block / FS, "events": self.events,
                "tracks": [{"hz": round(t.hz, 2), "born_s": round(t.born_s, 2), "down_ms": round(t.down_ms, 1), "up_ms": round(t.up_ms, 1),
                            "duty": round(t.duty, 3), "history": t.history} for t in self.tracks]}


def per_symbol(residual: np.ndarray) -> np.ndarray:
    """The residual power averaged over each 2400 Bd symbol period from the capture's first sample (20 samples at 48 kHz)."""
    step = FS // SYMBOL_RATE
    usable = len(residual) // step * step
    return residual[:usable].reshape(-1, step).mean(axis=1)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("clean")
    c.add_argument("input")
    c.add_argument("output")
    c.add_argument("--lag", type=float, default=LAG_S)
    c.add_argument("--residual", default="")
    c.add_argument("--report", default="")
    c.add_argument("--truth-clean", default="")
    l = sub.add_parser("lines")
    l.add_argument("input")
    a = ap.parse_args()
    x = canceller.read_wav(a.input)
    if a.cmd == "lines":
        found = []
        for first in range(0, len(x), int(BLOCK_S * FS)):
            edge = min(len(x), first + int((BLOCK_S + LAG_S) * FS))
            a0 = max(0, edge - int(ANALYSIS_S * FS))
            if edge - a0 >= MIN_ANALYSIS:
                found.append({"edge_s": round(edge / FS, 2), "lines": canceller.find_lines(x[a0:edge])})
        print(json.dumps(found, indent=1))
        return 0
    engine = FixedLagCanceller(lag_s=a.lag)
    cleaned, residual = engine.run(x)
    write_wav(a.output, cleaned, a.input)
    result = engine.report()
    if a.truth_clean:
        result["score"] = canceller.score(cleaned, x, canceller.read_wav(a.truth_clean))
    if a.residual:
        symbols = per_symbol(residual)
        np.savetxt(a.residual, np.stack([np.arange(len(symbols)), symbols], axis=1), fmt=["%d", "%.6g"], delimiter=",", header="symbol,residual_power",
                   comments="")
    if a.report:
        Path(a.report).write_text(json.dumps(result, indent=1), encoding="utf-8")
    else:
        print(json.dumps({k: v for k, v in result.items() if k != "tracks"} | {"tracks": [{k: v for k, v in t.items() if k != "history"} for t in result["tracks"]]},
                         indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
