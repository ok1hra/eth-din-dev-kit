#!/usr/bin/env python3
"""RS-485 test of two DIN modules running rs485-test.ino, controlled over ethernet.

  ./rs485_test.py 192.168.1.24 192.168.1.25            speed sweep (about 1 minute)
  ./rs485_test.py A B --bauds 115200,500000 --secs 10  longer test of selected speeds
  ./rs485_test.py A B --patterns                       data patterns 55/00/FF at 500k
  ./rs485_test.py A B --margin                         tolerance to baud rate mismatch
  ./rs485_test.py A B --noise                          idle bus noise + garbage when A reboots
  ./rs485_test.py A /dev/ttyUSB0                       self-test of one module, the PC acts as B over USB
                                                       (tests FW and UART only, NOT the RS-485 driver)
"""
import argparse, csv, json, struct, sys, threading, time, urllib.parse, urllib.request

BAUDS = [1200, 2400, 9600, 19200, 38400, 57600, 115200, 230400, 460800, 500000, 921600, 1000000, 2000000]
SPEC_MAX = 500000                    # ADM2587E datasheet maximum
PATS = ["PRBS", "55", "00", "FF"]
OVERHEAD = 10                        # frame bytes around payload


class Module:
    def __init__(self, addr):
        self.addr = addr
        self.name = addr

    def get(self, path, **q):
        url = f"http://{self.addr}{path}?{urllib.parse.urlencode(q)}"
        try:
            with urllib.request.urlopen(url, timeout=8) as r:
                return json.load(r)
        except urllib.error.HTTPError as e:
            sys.exit(f"{url}: {e.read().decode().strip()}")
        except OSError as e:
            sys.exit(f"{url}: {e}")

    def cfg(self, **q): return self.get("/cfg", **q)
    def stats(self): return self.get("/stats")
    def reset(self): self.get("/reset")
    def start(self, kind, **q): self.get("/" + kind, **q)

    def wait(self, limit):
        end = time.time() + limit
        while time.time() < end:
            s = self.stats()
            if not s["busy"]:
                return s
            time.sleep(0.05)
        self.get("/stop")
        sys.exit(f"{self.addr}: test did not finish within {limit:.0f} s")


def crc16(d):
    c = 0xFFFF
    for b in d:
        c ^= b
        for _ in range(8):
            c = (c >> 1) ^ 0xA001 if c & 1 else c >> 1
    return c


def payload(n, pat, seq):
    if pat:
        return bytes([{1: 0x55, 2: 0, 3: 0xFF}[pat]]) * n
    m, x, out = 0xFFFFFFFF, 0, bytearray()
    x = (0x9E3779B9 ^ (seq * 2654435761 & m)) or 1
    for _ in range(n):
        x ^= x << 13 & m; x ^= x >> 17; x ^= x << 5 & m
        out.append(x >> 24)
    return bytes(out)


def frame(kind, pat, seq, n):
    b = kind + bytes([pat]) + struct.pack("<HH", seq, n) + payload(n, pat, seq)
    return b"\xA5\x5A" + b + struct.pack("<H", crc16(b))


class SerialPeer:
    """The PC as the second module, over the USB-UART of the tested module."""
    def __init__(self, port):
        import serial
        self.addr = self.name = port
        self.s = serial.Serial()
        self.s.port, self.s.timeout, self.s.dtr, self.s.rts = port, 0.02, False, False
        self.s.open()
        self.echo, self.busy, self.pong = True, 0, None
        self.flush, self.buf = False, b""
        self.reset()
        threading.Thread(target=self.rx, daemon=True).start()

    def reset(self):
        self.st = dict.fromkeys("bytes ok crc_err bit_err trunc junk lost dup frame_err parity_err break overflow "
                                "tx_sent tx_us ping_ok ping_timeout rtt_min_us rtt_avg_us rtt_max_us".split(), 0)
        self.st["junk_hex"] = ""

    def cfg(self, baud=115200, parity="8N1", echo=1, **_):
        self.s.baudrate, self.s.parity, self.s.stopbits, self.echo = baud, parity[1], int(parity[2]), echo
        time.sleep(0.05); self.s.reset_input_buffer()
        self.flush = True            # rx thread owns buf, let it do the clearing
        while self.flush: time.sleep(0.005)
        self.reset()

    def stats(self): return dict(self.st, busy=self.busy)

    def rx(self):
        while True:
            d = self.s.read(max(1, self.s.in_waiting))
            if self.flush: self.buf, self.flush = b"", False; continue
            self.buf += d
            while len(self.buf) >= 8:
                i = self.buf.find(b"\xA5\x5A")
                if i:
                    n = i if i > 0 else len(self.buf) - 1
                    self.st["junk"] += n; self.buf = self.buf[n:]; continue
                kind, pat, seq, n = self.buf[2:3], self.buf[3], *struct.unpack("<HH", self.buf[4:8])
                if n > 1024 or kind not in b"DPR":
                    self.st["junk"] += 1; self.buf = self.buf[1:]; continue
                if len(self.buf) < n + 10: break
                f, self.buf = self.buf[:n + 10], self.buf[n + 10:]
                if f != frame(kind, pat, seq, n): self.st["crc_err"] += 1; continue
                self.st["ok"] += 1
                if kind == b"P" and self.echo: self.s.write(frame(b"R", pat, seq, n))
                if kind == b"R": self.pong = seq

    def start(self, kind, n=100, len=64, pat=0, timeout=200, **_):
        self.busy = 1
        threading.Thread(target=self.tx, args=(kind, n, len, pat, timeout / 1000), daemon=True).start()

    def tx(self, kind, n, ln, pat, timeout):
        t0 = time.time()
        if kind == "tx":
            self.s.write(b"".join(frame(b"D", pat, i, ln) for i in range(n))); self.s.flush()
            self.st["tx_sent"] = n
        else:
            for i in range(n):
                self.pong = None; self.s.write(frame(b"P", pat, i, ln)); self.s.flush()
                end = time.time() + timeout
                while self.pong != i and time.time() < end: time.sleep(0.0005)
                self.st["tx_sent"] += 1; self.st["ping_ok" if self.pong == i else "ping_timeout"] += 1
        self.st["tx_us"] = int((time.time() - t0) * 1e6); self.busy = 0

    wait = Module.wait


def char_bits(parity): return 10 + (parity[1] != "N") + (parity[2] == "2")


def setup(a, b, baud, parity, baud_b=None):
    a.cfg(baud=baud, parity=parity, echo=1)
    b.cfg(baud=baud_b or baud, parity=parity, echo=1)
    a.reset(); b.reset()             # drop glitches caused by switching the other side


def stream(tx, rx, baud, parity, secs, ln, pat=0):
    """One-way stream, returns result row."""
    per = (ln + OVERHEAD) * char_bits(parity) / baud
    n = min(65535, max(5, round(secs / per)))
    rx.reset()
    tx.start("tx", n=n, len=ln, pat=pat)
    s = tx.wait(n * per * 2 + 10)
    time.sleep(0.1 + 100 / baud)
    r = rx.stats()
    bits = n * (ln + OVERHEAD) * 8
    return dict(sent=n, ok=r["ok"], crc=r["crc_err"], trunc=r["trunc"], junk=r["junk"], bit_err=r["bit_err"],
                frame_err=r["frame_err"], parity_err=r["parity_err"], ovf=r["overflow"], bits=bits,
                kbps=round(n * ln * 8 / max(1, s["tx_us"]) * 1000, 1), good=r["ok"] == n and not r["crc_err"] and not r["junk"])


def ping(m, baud, parity, secs, ln):
    per = 2 * (ln + OVERHEAD) * char_bits(parity) / baud + 0.002
    n = min(65535, max(3, round(secs / per)))
    m.start("ping", n=n, len=ln, timeout=int(per * 1000) + 100)
    s = m.wait(n * (per + 0.2) + 10)
    return dict(sent=n, ok=s["ping_ok"], rtt=s["rtt_avg_us"], rtt_max=s["rtt_max_us"], good=s["ping_ok"] == n)


def show(r): return f"{'OK ' if r['good'] else 'ERR'} {r['ok']:>5}/{r['sent']:<5}"


def errs(tag, r):
    if r["good"]: return ""
    keys = [k for k in ("crc", "bit_err", "trunc", "junk", "frame_err", "parity_err", "ovf") if r.get(k)]
    return f" {tag}[" + " ".join(f"{k}={r[k]}" for k in keys) + "]"


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("a"); p.add_argument("b")
    p.add_argument("--bauds", type=lambda s: [int(x) for x in s.split(",")], default=BAUDS)
    p.add_argument("--parity", default="8N1", choices=["8N1", "8E1", "8O1", "8N2"])
    p.add_argument("--secs", type=float, default=1.0, help="duration of each step (default 1 s)")
    p.add_argument("--len", type=int, help="payload length 0-1024 (default by speed)")
    p.add_argument("--csv", help="write results to a CSV file")
    for f in ("patterns", "margin", "noise"): p.add_argument("--" + f, action="store_true")
    o = p.parse_args()
    a, b = (SerialPeer(x) if x.startswith("/dev/") else Module(x) for x in (o.a, o.b))
    via_usb = any(isinstance(m, SerialPeer) for m in (a, b))
    for m in (a, b):
        if isinstance(m, Module):
            s = m.cfg(force=int(via_usb))
            m.name = s["host"]
            print(f"{s['host']} {s['ip']} fw {s['fw']} uart={s['uart']} vin={s['vin']} V hwid={s['hwid_mv']} mV")
            if not via_usb and s["uart"] != "rs485":
                sys.exit(f"{m.name}: USB is plugged in, RS-485 is disconnected by the HW switch. "
                         "Unplug USB and power the module from PoE/DC.")
    if via_usb: print("SELF-TEST over USB: the RS-485 driver and the bus are NOT tested")
    rows, bad = [], 0
    try:
        if o.margin:
            base = 115200
            print(f"\nB mistuned against A = {base} Bd")
            for pct in (-5, -4, -3, -2, -1, 0, 1, 2, 3, 4, 5):
                setup(a, b, base, o.parity, round(base * (1 + pct / 100)))
                r1 = stream(a, b, base, o.parity, o.secs, 64); r2 = stream(b, a, base, o.parity, o.secs, 64)
                print(f"{pct:+3d} %  A>B {show(r1)}  B>A {show(r2)}")
                rows += [dict(test="margin", pct=pct, dir=d, **r) for d, r in (("A>B", r1), ("B>A", r2))]
        elif o.patterns:
            for baud in ([115200, SPEC_MAX] if o.bauds is BAUDS else o.bauds):
                for i, name in enumerate(PATS):
                    setup(a, b, baud, o.parity)
                    r1 = stream(a, b, baud, o.parity, o.secs, o.len or 256, i)
                    r2 = stream(b, a, baud, o.parity, o.secs, o.len or 256, i)
                    bad += (not r1["good"]) + (not r2["good"])
                    print(f"{baud:>8} {name:4}  A>B {show(r1)}  B>A {show(r2)}{errs('A>B', r1)}{errs('B>A', r2)}")
                    rows += [dict(test=name, baud=baud, dir=d, **r) for d, r in (("A>B", r1), ("B>A", r2))]
        elif o.noise:
            setup(a, b, 115200, o.parity)
            time.sleep(5)
            for m in (a, b):
                s = m.stats(); print(f"idle 5 s   {m.name}: bytes={s['bytes']} break={s['break']} frame_err={s['frame_err']} {s['junk_hex']}")
            for m in (a, b): print(f"DE resistor {m.name}: {m.get('/de')}")
            for x, y in ((a, b), (b, a)):
                for mode in ("sw", "clean", "deep"):
                    y.reset(); x.get("/reboot", mode=mode); time.sleep(5)
                    s = y.stats()
                    print(f"{x.name} reboot {mode:5} -> {y.name}: bytes={s['bytes']} break={s['break']} frame_err={s['frame_err']}")
        else:
            print(f"\n{'baud':>8}  {'A>B':15} {'B>A':15} {'ping A>B>A':15} {'kbit/s':>7} {'RTT avg/max us':>15}")
            for baud in o.bauds:
                ln = o.len if o.len is not None else 16 if baud < 9600 else 64 if baud < 200000 else 256
                setup(a, b, baud, o.parity)
                r1 = stream(a, b, baud, o.parity, o.secs, ln)
                r2 = stream(b, a, baud, o.parity, o.secs, ln)
                r3 = ping(a, baud, o.parity, o.secs, ln)
                ok = r1["good"] and r2["good"] and r3["good"]
                bad += (not ok) and baud <= SPEC_MAX
                note = "  (over ADM2587E spec)" if baud > SPEC_MAX else ""
                print(f"{baud:>8}  {show(r1)} {show(r2)} {show(r3)} {r1['kbps']:>7} {r3['rtt']:>7}/{r3['rtt_max']:<7}"
                      f"{errs('A>B', r1)}{errs('B>A', r2)}{note}", flush=True)
                rows += [dict(test=t, baud=baud, dir=d, **r) for t, d, r in
                         (("stream", "A>B", r1), ("stream", "B>A", r2), ("ping", "A>B>A", r3))]
            bits = sum(r.get("bits", 0) for r in rows if r["baud"] <= SPEC_MAX)
            if not bits: print(f"\nnothing measured up to {SPEC_MAX} Bd, no PASS/FAIL")
            else: print(f"\n{'PASS' if not bad else 'FAIL'} up to {SPEC_MAX} Bd, {bits / 1e6:.1f} Mbit streamed"
                  + (f", BER < {3 / bits:.0e} (95 %)" if bits and not bad else ""))
    finally:
        for m in (a, b):
            if isinstance(m, Module) and not o.noise: m.cfg(baud=115200, parity="8N1", force=0)
    if o.csv and rows:
        with open(o.csv, "w", newline="") as f:
            w = csv.DictWriter(f, sorted({k for r in rows for k in r}, key=lambda k: (k not in ("test", "baud", "dir"), k)))
            w.writeheader(); w.writerows(rows)
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
