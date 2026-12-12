#!/usr/bin/env python3
"""Score recorded tap audio with the microWakeWord model the satellite runs.

Usage: afe_score_mww.py PREFIX [MODEL_JSON]
Reads PREFIX_raw.wav (4 slots, RMNM) and PREFIX_out.wav (processed). For each track it prints the
wake-word probability peaks (5-window sliding mean, the same thing the device thresholds) above
0.3, with their time in seconds from the start of the file.
"""
import sys
import wave

import numpy as np
from pymicro_wakeword import MicroWakeWord, MicroWakeWordFeatures, Model

prefix = sys.argv[1]


def load(path):
    with wave.open(path) as w:
        ch = w.getnchannels()
        data = np.frombuffer(w.readframes(w.getnframes()), dtype=np.int16)
    return data.reshape(-1, ch)


def score(samples):
    mww = MicroWakeWord.from_builtin(Model.HEY_JARVIS)
    feats = MicroWakeWordFeatures()
    probs = []
    pos = 0
    step = 160
    pcm = samples.astype(np.int16).tobytes()
    for i in range(0, len(pcm), step * 2):
        for f in feats.process_streaming(pcm[i : i + step * 2]):
            p = mww.process_streaming_prob(f)
            pos += 1
            if p is not None:
                probs.append((pos * 0.01, p))
    return probs


def peaks(probs, floor=0.3, gap=1.0):
    """Group samples above floor that are less than gap seconds apart; keep each group's max."""
    groups = []
    for t, p in probs:
        if p < floor:
            continue
        if groups and t - groups[-1]["last"] < gap:
            g = groups[-1]
            g["last"] = t
            if p > g["p"]:
                g["t"], g["p"] = t, p
        else:
            groups.append({"t": t, "p": p, "last": t})
    return [(g["t"], g["p"]) for g in groups]


raw = load(f"{prefix}_raw.wav")
out = load(f"{prefix}_out.wav")[:, 0]
tracks = {"out (AFE)": out, "mic slot1": raw[:, 1], "mic slot3": raw[:, 3]}
for name, sig in tracks.items():
    rms = 20 * np.log10(np.sqrt(np.mean(sig.astype(np.float64) ** 2)) / 32768 + 1e-12)
    pk = peaks(score(sig))
    print(f"== {name}: {len(sig)/16000:.1f} s, rms {rms:.1f} dBFS, peaks>0.3: {len(pk)}")
    for t, p in pk:
        flag = " DETECT@0.97" if p > 0.97 else (" detect@0.81" if p > 0.81 else "")
        print(f"   {t:7.2f} s  p={p:.3f}{flag}")
