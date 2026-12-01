#!/usr/bin/env python3
"""
Flash a raw .bin into STM32 flash through a Black Magic Probe, without arm-none-eabi-gdb.

Speaks the GDB remote serial protocol directly to the probe's GDB port
(the first CDC-ACM interface, e.g. /dev/ttyACM0 or the by-id "-if00" link):
swdp_scan, attach, vFlashErase/vFlashWrite/vFlashDone, read back and verify,
then reset the target and detach. Python standard library only.

Usage: bmp_flash.py [--port /dev/ttyACM0] [--tpwr] [--addr 0x08000000] [--no-reset] firmware.bin
"""
import argparse
import glob
import os
import select
import sys
import termios
import time

FLASH_BASE = 0x08000000
# MM6108 firmware store regions (ecu_platform/Core/Inc/mm_fw_store.h, flash_mmfw target): only an image lying wholly
# inside one of them may be flashed there, and no other image may reach into them.
STORE_REGIONS = [(0x080CC000, 0x08100000), (0x081CC000, 0x08200000)]


class GdbRemote:
    def __init__(self, port, timeout=10.0):
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY)
        attrs = termios.tcgetattr(self.fd)
        attrs[0] = 0                                  # iflag
        attrs[1] = 0                                  # oflag
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0                                  # lflag (raw)
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        termios.tcflush(self.fd, termios.TCIOFLUSH)
        self.timeout = timeout
        self.buf = b""
        self.packet_size = 1024

    def close(self):
        os.close(self.fd)

    def _read_byte(self, timeout):
        if not self.buf:
            r, _, _ = select.select([self.fd], [], [], timeout)
            if not r:
                raise TimeoutError("no response from probe")
            self.buf = os.read(self.fd, 4096)
            if not self.buf:
                raise IOError("probe port closed")
        b, self.buf = self.buf[:1], self.buf[1:]
        return b

    @staticmethod
    def _escape(data: bytes) -> bytes:
        out = bytearray()
        for c in data:
            if c in (0x23, 0x24, 0x7D, 0x2A):         # # $ } *
                out += bytes((0x7D, c ^ 0x20))
            else:
                out.append(c)
        return bytes(out)

    def _send(self, payload: bytes):
        cs = sum(payload) & 0xFF
        frame = b"$" + payload + b"#" + b"%02x" % cs
        for _ in range(3):
            os.write(self.fd, frame)
            while True:
                c = self._read_byte(self.timeout)
                if c == b"+":
                    return
                if c == b"-":
                    break                              # NAK: resend
        raise IOError("probe NAKed packet repeatedly")

    def _recv(self, timeout=None) -> bytes:
        timeout = self.timeout if timeout is None else timeout
        while self._read_byte(timeout) != b"$":
            pass
        data = bytearray()
        while True:
            c = self._read_byte(timeout)
            if c == b"#":
                break
            if c == b"}":
                data.append(self._read_byte(timeout)[0] ^ 0x20)
            else:
                data += c
        self._read_byte(timeout)
        self._read_byte(timeout)
        os.write(self.fd, b"+")
        return bytes(data)

    def cmd(self, payload, timeout=None) -> bytes:
        if isinstance(payload, str):
            payload = payload.encode()
        self._send(payload)
        return self._recv(timeout)

    def monitor(self, text, timeout=None):
        """qRcmd: returns (console output, final reply)."""
        self._send(b"qRcmd," + text.encode().hex().encode())
        out = ""
        while True:
            r = self._recv(timeout)
            if r.startswith(b"O") and r != b"OK":
                out += bytes.fromhex(r[1:].decode()).decode(errors="replace")
                continue
            return out, r


def find_port():
    ports = sorted(glob.glob("/dev/serial/by-id/*Black_Magic*-if00"))
    if ports:
        return ports[0]
    sys.exit("No Black Magic Probe found; pass --port")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bin")
    ap.add_argument("--port")
    ap.add_argument("--addr", type=lambda s: int(s, 0), default=FLASH_BASE)
    ap.add_argument("--no-reset", action="store_true")
    ap.add_argument("--tpwr", action="store_true",
                    help="power the target from the probe ('monitor tpwr enable') before scanning")
    args = ap.parse_args()

    image = open(args.bin, "rb").read()
    erase_len = (len(image) + 0x1FFF) & ~0x1FFF         # whole 8 KB sectors (H503 and H563): never more than the image
    end = args.addr + erase_len
    for lo, hi in STORE_REGIONS:
        inside = lo <= args.addr and end <= hi
        if args.addr < hi and end > lo and not inside:
            sys.exit(f"refusing: 0x{args.addr:08x}..0x{end:08x} overlaps the firmware store 0x{lo:08x}..0x{hi:08x} "
                     "(app image too large, or wrong --addr)")
    port = args.port or find_port()
    g = GdbRemote(port)
    try:
        sup = g.cmd("qSupported:multiprocess+")
        for item in sup.split(b";"):
            if item.startswith(b"PacketSize="):
                g.packet_size = int(item.split(b"=")[1], 16)

        if args.tpwr:
            out, r = g.monitor("tpwr enable")
            if r != b"OK":
                sys.exit(f"tpwr enable failed: {out.strip()} {r!r}")
            print("Probe target power enabled (3.3 V on VCC)")
            time.sleep(0.5)                                   # let the rail and NRST settle

        out, r = g.monitor("swdp_scan", timeout=15)
        print(out.rstrip())
        if r != b"OK" or "STM32" not in out:
            sys.exit("SWD scan failed (check power, SWD wiring, target).")

        r = g.cmd("vAttach;1")
        if not (r.startswith(b"T") or r.startswith(b"S")):
            sys.exit(f"attach failed: {r!r}")

        print(f"Erasing {erase_len // 1024} KB at 0x{args.addr:08x} ...")
        r = g.cmd(f"vFlashErase:{args.addr:x},{erase_len:x}", timeout=60)
        if r != b"OK":
            sys.exit(f"erase failed: {r!r}")

        # Leave room for the header and worst-case escaping.
        chunk = max(64, (g.packet_size - 32) // 2) & ~0x7
        print(f"Writing {len(image)} bytes ...")
        for off in range(0, len(image), chunk):
            data = image[off:off + chunk]
            hdr = f"vFlashWrite:{args.addr + off:x}:".encode()
            r = g.cmd(hdr + GdbRemote._escape(data), timeout=30)
            if r != b"OK":
                sys.exit(f"write failed at +0x{off:x}: {r!r}")
        r = g.cmd("vFlashDone", timeout=60)
        if r != b"OK":
            sys.exit(f"flash finalise failed: {r!r}")

        print("Verifying ...")
        rd = 256
        for off in range(0, len(image), rd):
            n = min(rd, len(image) - off)
            r = g.cmd(f"m{args.addr + off:x},{n:x}")
            if bytes.fromhex(r.decode()) != image[off:off + n]:
                sys.exit(f"VERIFY FAILED at 0x{args.addr + off:08x}")
        print("Verify OK")

        if not args.no_reset:
            # SYSRESETREQ via AIRCR, then detach; the probe may not answer once the core resets.
            try:
                g.cmd("Me000ed0c,4:0400fa05", timeout=2)
            except (TimeoutError, IOError):
                pass
            try:
                g.cmd("D", timeout=2)
            except (TimeoutError, IOError):
                pass
            print("Target reset; running.")
        else:
            g.cmd("D", timeout=2)
    finally:
        g.close()


if __name__ == "__main__":
    main()
