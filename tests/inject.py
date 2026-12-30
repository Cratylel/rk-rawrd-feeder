#!/usr/bin/env python3
"""Test only, runs ON THE BOARD as root: disturb the MIPI output of a streaming OV9281 to provoke receive errors.

inject.py [-n COUNT] [--exact] [--addr 0x60] BUS PERIOD_S HOLD_MS [KIND...]
KIND: pll standby mipi lane vc vc2 size lpx tim burst (default: pll)

Every PERIOD_S (randomised phase) one register is changed for about HOLD_MS and put back; --exact switches the
randomness off. Nothing persists: the driver rewrites all of these registers at every stream start."""
import argparse, ctypes, fcntl, os, random, struct, time
class Msg(ctypes.Structure): _fields_ = [("addr", ctypes.c_uint16), ("flags", ctypes.c_uint16), ("len", ctypes.c_uint16), ("buf", ctypes.c_char_p)]
class Rdwr(ctypes.Structure): _fields_ = [("msgs", ctypes.POINTER(Msg)), ("n", ctypes.c_uint32)]
# register, value the driver uses, disturbing value
KINDS = {"pll": (0x0302, 0x32, 0x20), "standby": (0x0100, 1, 0), "mipi": (0x4800, 0x00, 0x20), "lane": (0x3013, 0x18, 0x08),
         "vc": (0x4814, 0x2a, 0x6a), "vc2": (0x4813, 0x00, 0x01), "size": (0x380b, 0x20, 0x90), "lpx": (0x4800, 0x00, 0x04), "tim": (0x481f, 0x26, 0x02)}
ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("-n", type=int, default=0, help="stop after COUNT disturbances (default: never)")
ap.add_argument("--exact", action="store_true")
ap.add_argument("--addr", type=lambda s: int(s, 0), default=0x60)
ap.add_argument("bus", type=int); ap.add_argument("period", type=float); ap.add_argument("hold_ms", type=float)
ap.add_argument("kinds", nargs="*", metavar="KIND")
a = ap.parse_args()
kinds, hold = a.kinds or ["pll"], a.hold_ms / 1e3
if set(kinds) - set(KINDS) - {"burst"}: ap.error("unknown KIND")
fd = os.open(f"/dev/i2c-{a.bus}", os.O_RDWR)
def wr(reg, val):
    m = Msg(a.addr, 0, 3, struct.pack(">HB", reg, val))
    fcntl.ioctl(fd, 0x0707, Rdwr(ctypes.pointer(m), 1))
def jitter(lo, hi): return 1 if a.exact else random.uniform(lo, hi)
n = 0
while not a.n or n < a.n:
    time.sleep(a.period * jitter(0.7, 1.3))
    k = random.choice(kinds)
    try:
        if k == "burst":   # HOLD_MS of rapid random toggling, like an RF burst: hits packet headers and frame ends
            end = time.monotonic() + hold
            while time.monotonic() < end:
                reg, good, bad = KINDS[random.choice(["pll", "mipi", "lane"])]
                wr(reg, bad); wr(reg, good); time.sleep(random.uniform(0, 0.0005))
        else:
            reg, good, bad = KINDS[k]
            wr(reg, bad)
            try: time.sleep(hold * jitter(0.3, 1.7))
            finally: wr(reg, good)
        n += 1; print(f"{time.monotonic():.3f} {k} #{n}", flush=True)
    except OSError as e:
        print(f"{time.monotonic():.3f} {k}: {e}", flush=True)
        if a.n: raise SystemExit(1)
