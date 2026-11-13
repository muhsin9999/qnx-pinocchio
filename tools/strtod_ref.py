#!/usr/bin/env python3
"""Write a reference file for src/probes/strtod_roundtrip.cpp.

Each line: "<kind> <decimal text> <correctly rounded IEEE double, as 16 hex digits>".
Python's float() is correctly rounded, so the hex is the right answer.
Kinds:
  short   decimals a person writes in a robot file: 2.4, -0.35012, 1e-3 (1 to 7 digits)
  repr    the shortest text that identifies a double (what Python/JSON/modern C++ print)
  g17     17 significant digits (what Boost and Pinocchio's text archives write)
    tools/strtod_ref.py 100000 > build/target/strtod-ref.txt
"""
import random
import struct
import sys

n = int(sys.argv[1]) if len(sys.argv) > 1 else 100000
rng = random.Random(20261113)
hx = lambda x: struct.unpack("<Q", struct.pack("<d", x))[0]


def rand_double():
    while True:
        x = struct.unpack("<d", struct.pack("<Q", rng.getrandbits(64)))[0]
        if x == x and abs(x) != float("inf"):
            return x


for _ in range(n):
    digits = rng.randint(1, 7)
    mant = rng.randint(0, 10 ** digits - 1) * rng.choice((1, -1))
    s = f"{mant}e{rng.randint(-digits - 3, 3)}" if rng.random() < 0.2 else f"{mant / 10 ** rng.randint(0, digits):.{rng.randint(0, digits)}f}"
    print("short", s, f"{hx(float(s)):016x}")
    x = rand_double()
    print("repr", repr(x), f"{hx(x):016x}")
    y = rng.uniform(-1000, 1000)
    print("g17", f"{y:.17g}", f"{hx(float(f'{y:.17g}')):016x}")
