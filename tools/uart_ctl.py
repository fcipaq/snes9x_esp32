#!/usr/bin/env python3
"""Remote control for the emulator on the devboard (needs UART_CONTROL in hwcfg.h).

Run it with the ESP-IDF Python (has pyserial), e.g.
  uart_ctl.py log 5                print the output for 5 s
  uart_ctl.py --reset log 5        restart the board first
  uart_ctl.py keys sj              press keys (here: down, A)
  uart_ctl.py hold "right+b:60 :10 a:5"   hold buttons for a number of frames
  uart_ctl.py shot game.png        save the screen as PNG
  uart_ctl.py get roms/snes/x.smc  read a file from the SD card (binary)
  uart_ctl.py prof 5 --elf build/snes9x_p2.elf   profile for 5 s, report per function
  uart_ctl.py cmd "ls"             send a ':' command (ls, rom, save, load, bench, heap, fps ...)
"""
import argparse, os, struct, sys, termios, time, zlib
import serial


class Board:
    def __init__(self, port, echo=False):
        # DTR and RTS stay asserted together: this neither resets the board nor selects the bootloader.
        self.ser = serial.Serial(port, 115200, timeout=0.1)
        attr = termios.tcgetattr(self.ser.fd)
        attr[2] &= ~termios.HUPCL  # no reset when the port is closed
        termios.tcsetattr(self.ser.fd, termios.TCSANOW, attr)
        self.echo, self.buf, self.lines = echo, b"", []

    def reset(self):
        self.ser.dtr = False
        self.ser.rts = True
        time.sleep(0.1)
        self.ser.reset_input_buffer()
        self.ser.rts = False
        self.ser.dtr = False

    def line(self, timeout):
        end = time.time() + timeout
        while b"\n" not in self.buf:
            if time.time() > end:
                return None
            self.buf += self.ser.read(max(1, self.ser.in_waiting))
        raw, self.buf = self.buf.split(b"\n", 1)
        text = raw.decode("utf-8", "replace").rstrip("\r")
        self.lines.append(text)
        if self.echo:
            print(text, flush=True)
        return text

    def log(self, seconds):
        end, out = time.time() + seconds, []
        while time.time() < end:
            text = self.line(max(0.05, end - time.time()))
            if text is not None:
                out.append(text)
        return out

    def expect(self, *prefixes, timeout=5):
        end = time.time() + timeout
        while time.time() < end:
            text = self.line(max(0.05, end - time.time()))
            if text is None:
                continue
            for p in prefixes:
                if text.startswith(p):
                    return text
            if text.startswith("#ERR"):
                raise RuntimeError(text)
        raise TimeoutError(f"no {prefixes}")

    def keys(self, keys):
        self.ser.write(keys.encode())

    def cmd(self, command, timeout=10):
        self.ser.write(f":{command}\n".encode())
        start = len(self.lines)
        self.expect("#OK", timeout=timeout)
        return [l for l in self.lines[start:] if l.startswith("#")]

    def shot(self, path=None):
        """Returns the RGB565 pixels and optionally writes a PNG."""
        self.ser.write(b"p")
        _, w, h, crc = self.expect("#SHOT").split()
        w, h, rows = int(w), int(h), []
        while len(rows) < h:
            text = self.line(5)
            if text is None:
                raise TimeoutError("screenshot")
            if text == "=":
                rows.append(rows[-1])
                continue
            try:
                row = []
                for i in range(0, len(text), 6):
                    row += [int(text[i:i + 4], 16)] * (int(text[i + 4:i + 6], 16) + 1)
            except ValueError:
                continue  # a log line in between
            if len(row) == w:
                rows.append(row)
        self.expect("#END")
        raw = b"".join(struct.pack(f"<{w}H", *r) for r in rows)
        if zlib.crc32(raw) != int(crc, 16):
            raise RuntimeError("screenshot CRC mismatch")
        if path:
            def chunk(t, d):
                return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d))
            data = b"".join(b"\0" + bytes(v for p in r for v in (
                (p >> 11) * 255 // 31, (p >> 5 & 63) * 255 // 63, (p & 31) * 255 // 31)) for r in rows)
            with open(path, "wb") as f:
                f.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
                        + chunk(b"IDAT", zlib.compress(data)) + chunk(b"IEND", b""))
        return rows

    BUTTONS = "a b x y left right up down st sel l r sw".split()

    def hold(self, script, timeout=5):
        """'right+b:60 :10' = hold right+B for 60 frames, then nothing for 10."""
        for part in script.split():
            names, frames = part.split(":")
            mask = sum(1 << self.BUTTONS.index(n) for n in names.split("+") if n)
            self.cmd(f"in {mask:x} {frames}", timeout)

    def _data(self, timeout):
        _, size, crc = self.expect("#DATA", timeout=timeout).split()
        size = int(size)
        end = time.time() + 10 + size / 5000
        while len(self.buf) < size and time.time() < end:
            self.buf += self.ser.read(max(1, self.ser.in_waiting))
        data, self.buf = self.buf[:size], self.buf[size:]
        if zlib.crc32(data) != int(crc, 16):
            raise RuntimeError("data CRC mismatch")
        return data

    def fast(self, on=True):
        """Faster console for big transfers; switch back afterwards."""
        rate = 2000000 if on else 115200
        self.cmd(f"baud {rate}")
        self.ser.baudrate = rate
        time.sleep(0.05)

    def get(self, path):
        self.fast()
        try:
            self.ser.write(f":get {path}\n".encode())
            data = self._data(60)
            self.expect("#OK")
        finally:
            self.fast(False)
        return data

    def profile(self, seconds):
        """Returns the sampled program counters of core 0 and core 1."""
        self.cmd("prof start")
        time.sleep(seconds)
        self.fast()
        try:
            self.ser.write(b":prof stop\n")
            cores = [self._data(10) for _ in range(2)]
            self.expect("#OK")
        finally:
            self.fast(False)
        return [struct.unpack(f"<{len(c) // 4}I", c) for c in cores]


def profile_report(cores, elf, top=40):
    import bisect, collections, subprocess
    syms = []
    for l in subprocess.check_output(["riscv32-esp-elf-nm", "-n", elf], text=True).splitlines():
        p = l.split()
        if len(p) == 3 and p[1] in "tTwW":
            syms.append((int(p[0], 16), p[2]))
    addrs = [s[0] for s in syms]
    for n, c in enumerate(cores):
        print(f"--- core {n}: {len(c)} samples")
        hist = collections.Counter()
        for pc in c:
            i = bisect.bisect_right(addrs, pc) - 1
            where = "flash" if pc >> 28 == 4 and pc < 0x4ff00000 else "ram"
            hist[(syms[i][1] if i >= 0 and pc - addrs[i] < 65536 else hex(pc), where)] += 1
        for (name, where), k in hist.most_common(top):
            print(f"{100 * k / max(1, len(c)):6.2f}% {where:5} {name}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-p", "--port", default="/dev/ttyUSB0")
    ap.add_argument("--reset", action="store_true")
    ap.add_argument("--elf", default="build/snes9x_p2.elf")
    ap.add_argument("--top", type=int, default=40)
    ap.add_argument("--out", help="get: local file name")
    ap.add_argument("action", choices=["log", "keys", "hold", "shot", "get", "prof", "cmd"])
    ap.add_argument("arg")
    a = ap.parse_args()
    b = Board(a.port, echo=a.action in ("log", "keys"))
    if a.reset:
        b.reset()
        if a.action != "log":
            b.log(4)
    if a.action == "log":
        b.log(float(a.arg))
    elif a.action == "keys":
        b.keys(a.arg)
        b.log(1)
    elif a.action == "shot":
        b.shot(a.arg)
    elif a.action == "hold":
        b.hold(a.arg)
    elif a.action == "get":
        with open(a.out or os.path.basename(a.arg), "wb") as f:
            f.write(b.get(a.arg))
    elif a.action == "prof":
        profile_report(b.profile(float(a.arg)), a.elf, a.top)
    else:
        print("\n".join(b.cmd(a.arg)))
