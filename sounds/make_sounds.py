"""Erzeugt die Signaltöne des Sprachassistenten (16 kHz, Mono, 16 Bit).

Sinustöne mit weichem Ein-/Ausblenden, Pegel unter der Sprachausgabe.
Aufruf: python3 make_sounds.py  (schreibt die WAVs neben dieses Skript)
"""

import math
import struct
import wave
from pathlib import Path

RATE = 16000
LEVEL = 0.35  # ~ -9 dBFS Spitze, Sprache liegt bei -1 dBFS


def tone(freq: float, ms: int) -> list:
    n = RATE * ms // 1000
    fade = RATE * 8 // 1000
    out = []
    for i in range(n):
        env = min(1.0, i / fade, (n - i) / fade)
        out.append(LEVEL * env * math.sin(2 * math.pi * freq * i / RATE))
    return out


def pause(ms: int) -> list:
    return [0.0] * (RATE * ms // 1000)


def write(name: str, samples: list) -> None:
    path = Path(__file__).with_name(name)
    with wave.open(str(path), "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(RATE)
        w.writeframes(b"".join(struct.pack("<h", int(s * 32767)) for s in samples))


E6, G6, C6, C7 = 1318.5, 1568.0, 1046.5, 2093.0
write("zuhoeren.wav", tone(E6, 80) + tone(G6, 110))       # aufsteigend: jetzt sprechen
write("fertig.wav", tone(G6, 80) + tone(E6, 110))         # absteigend: Aufnahme beendet
melodie = tone(C6, 110) + tone(E6, 110) + tone(G6, 110) + tone(C7, 220)
write("timer.wav", melodie + pause(250) + melodie + pause(250) + melodie)
# tief und absteigend: nicht verstanden, bitte wiederholen
write("nochmal.wav", tone(659.3, 130) + pause(50) + tone(440.0, 240))
