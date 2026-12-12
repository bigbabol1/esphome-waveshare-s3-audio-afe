#!/usr/bin/env python3
"""Receive the esp_afe debug audio tap and write it to WAV files.

The firmware sends UDP packets: byte 0 is the kind ('R' = raw 4-slot int16 frames at 16 kHz,
'O' = processed mono int16 at 16 kHz), bytes 4-7 a little-endian sequence number per kind, then
audio. Lost packets are filled with silence so the two files stay time-aligned.

Usage: afe_tap_recv.py OUT_PREFIX [SECONDS] [PORT]
Writes OUT_PREFIX_raw.wav (4 channels, slot order as sent, RMNM) and OUT_PREFIX_out.wav (mono).
"""
import socket
import struct
import sys
import time
import wave

prefix = sys.argv[1]
seconds = float(sys.argv[2]) if len(sys.argv) > 2 else 60.0
port = int(sys.argv[3]) if len(sys.argv) > 3 else 5005

streams = {
    ord("R"): {"channels": 4, "chunks": {}, "size": None},
    ord("O"): {"channels": 1, "chunks": {}, "size": None},
}

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
sock.bind(("0.0.0.0", port))
sock.settimeout(0.5)
end = time.monotonic() + seconds
print(f"listening on udp/{port} for {seconds:.0f} s", flush=True)
while time.monotonic() < end:
    try:
        data, _ = sock.recvfrom(2048)
    except socket.timeout:
        continue
    if len(data) < 9 or data[0] not in streams:
        continue
    seq = struct.unpack_from("<I", data, 4)[0]
    st = streams[data[0]]
    if "t0" not in st:
        st["t0"] = time.time()
        st["seq0"] = seq
    st["chunks"][seq] = data[8:]
    if st["size"] is None or len(data) - 8 > st["size"]:
        st["size"] = len(data) - 8

for kind, name in ((ord("R"), "raw"), (ord("O"), "out")):
    st = streams[kind]
    if not st["chunks"]:
        print(f"{name}: no packets")
        continue
    first, last = min(st["chunks"]), max(st["chunks"])
    missing = 0
    with wave.open(f"{prefix}_{name}.wav", "wb") as w:
        w.setnchannels(st["channels"])
        w.setsampwidth(2)
        w.setframerate(16000)
        for seq in range(first, last + 1):
            chunk = st["chunks"].get(seq)
            if chunk is None:
                missing += 1
                chunk = b"\0" * st["size"]
            w.writeframes(chunk)
    total = last - first + 1
    secs = total * st["size"] / (2 * st["channels"]) / 16000
    print(f"{name}: {total} packets, {missing} lost, {secs:.1f} s -> {prefix}_{name}.wav")
    # Wall-clock time of the first packet, to line the audio up with logs.
    print(f"{name}: first packet at {time.strftime('%H:%M:%S', time.localtime(st['t0']))}"
          f".{int(st['t0'] % 1 * 1000):03d} (seq {st['seq0']}, file starts at seq {first})")
