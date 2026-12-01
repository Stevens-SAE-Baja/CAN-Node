#!/usr/bin/env python3
"""End-to-end UDP test of a Unitree L2 lidar (Python 3.11, stdlib only).

Run from WSL with the WINDOWS interpreter:

    python.exe tools/lidar_test.py                 # steps 1-7 (safe set)
    python.exe tools/lidar_test.py --duration 10   # longer baseline
    python.exe tools/lidar_test.py --set-work-mode # also step 8 (sends mode 0 only)
    python.exe tools/lidar_test.py --reset         # also step 9 (resets lidar)
    python.exe tools/lidar_test.py --json          # machine-readable summary at end
    python3 tools/lidar_test.py --selftest         # offline protocol self-test

Why python.exe and not WSL python: the lidar is on the PC's wired NIC, which
Windows owns (192.168.1.2).  The lidar sends everything to 192.168.1.2:6201,
and WSL2 sits behind a virtual NIC so it can neither bind 192.168.1.2 nor
receive that traffic.  Windows Python binds the real address directly.  The
Windows firewall must allow inbound UDP 6201 for python.exe (Private profile).

Protocol (see unilidar_sdk2/unitree_lidar_sdk/include/unitree_lidar_protocol.h):
  packet = FrameHeader(12) + data + FrameTail(12), little endian, no padding.
  header = 55 AA 05 0A, u32 packet_type, u32 packet_size (whole packet)
  tail   = u32 crc32(data only, zlib), u32 msg_type_check, 2x reserve, 00 FF

Steps: 1 connect, 2 version, 3 stream baseline, 4 data validity, 5 standby,
6 start (always runs after 5), 7 latency, 8 work mode (opt-in), 9 reset (opt-in).
Exit code 0 only if no step FAILed.

Safety: send() only allows a whitelist of (packet_type, cmd_type) pairs.  IP
config (108), MAC config (109), config reset (5) and auto standby (7) are never
sent, and the only work mode ever sent is 0.
"""

import argparse
import collections
import json
import math
import queue
import socket
import statistics
import struct
import sys
import threading
import time
import zlib

# ---------------------------------------------------------------------------
# Protocol constants (unitree_lidar_protocol.h)
# ---------------------------------------------------------------------------
MAGIC = bytes([0x55, 0xAA, 0x05, 0x0A])          # header.h lines 14-17
TAIL = bytes([0x00, 0xFF])                       # lines 19-20
HDR_LEN = 12
TAIL_LEN = 12
MAX_PACKET = 65536

PT_USER_CMD = 100
PT_ACK = 101
PT_POINT = 102
PT_POINT2D = 103
PT_IMU = 104
PT_VERSION = 105
PT_TIMESTAMP = 106
PT_WORK_MODE = 107

CMD_RESET = 1
CMD_STANDBY = 2          # value 0: start, value 1: standby
CMD_VERSION_GET = 3
CMD_LATENCY = 4

ACK_SUCCESS = 1
ACK_NAMES = {1: "SUCCESS", 2: "CRC_ERROR", 3: "HEADER_ERROR", 4: "BLOCK_ERROR",
             5: "WAIT_ERROR"}

# Only these (packet_type, first u32 of data) pairs may ever be sent.
SEND_WHITELIST = {
    (PT_USER_CMD, CMD_RESET),
    (PT_USER_CMD, CMD_STANDBY),
    (PT_USER_CMD, CMD_VERSION_GET),
    (PT_USER_CMD, CMD_LATENCY),
    (PT_WORK_MODE, 0),   # work mode: the data's first u32 IS the mode; only 0
}

POINT_DATA_LEN = 1020    # 16 + 36 + 32 + 32 + 4 + 600 + 300
IMU_DATA_LEN = 56        # 16 + 16 + 12 + 12


# ---------------------------------------------------------------------------
# Packet building / parsing
# ---------------------------------------------------------------------------
def build_packet(ptype, data, msg_type_check=0):
    """Wrap data in FrameHeader + FrameTail. crc32 over data only (verified)."""
    size = HDR_LEN + len(data) + TAIL_LEN
    head = MAGIC + struct.pack("<II", ptype, size)
    tail = struct.pack("<II", zlib.crc32(data) & 0xFFFFFFFF, msg_type_check) + b"\x00\x00" + TAIL
    return head + data + tail


class Parser:
    """Splits a datagram (or byte chunk) into packets, resyncing on the magic.

    feed() treats each call as self-contained (UDP datagram): an incomplete
    trailing packet is dropped and counted as a framing error.
    Counters: packets, crc_errors, framing_errors.
    """

    def __init__(self):
        self.packets = 0
        self.crc_errors = 0
        self.framing_errors = 0

    def feed(self, buf):
        out = []
        pos = 0
        n = len(buf)
        while pos < n:
            i = buf.find(MAGIC, pos)
            if i < 0:
                self.framing_errors += 1   # trailing garbage
                break
            if i > pos:
                self.framing_errors += 1   # garbage before header
            if n - i < HDR_LEN:
                self.framing_errors += 1
                break
            ptype, size = struct.unpack_from("<II", buf, i + 4)
            if size < HDR_LEN + TAIL_LEN or size > MAX_PACKET:
                self.framing_errors += 1
                pos = i + 1                # bogus size: resync after this magic
                continue
            if i + size > n:
                self.framing_errors += 1   # truncated
                pos = i + 1
                continue
            raw = bytes(buf[i:i + size])
            if raw[-2:] != TAIL:
                self.framing_errors += 1
                pos = i + 1
                continue
            data = raw[HDR_LEN:size - TAIL_LEN]
            crc = struct.unpack_from("<I", raw, size - TAIL_LEN)[0]
            if crc != (zlib.crc32(data) & 0xFFFFFFFF):
                self.crc_errors += 1
                pos = i + size
                continue
            self.packets += 1
            out.append((ptype, data, raw))
            pos = i + size
        return out


# ---------------------------------------------------------------------------
# Decoders
# ---------------------------------------------------------------------------
_POINT_FMT = "<IIII" + "II7f" + "8f" + "8f" + "I" + "300H" + "300B"
_POINT_STRUCT = struct.Struct(_POINT_FMT)
assert _POINT_STRUCT.size == POINT_DATA_LEN
_IMU_STRUCT = struct.Struct("<IIII" + "4f3f3f")
assert _IMU_STRUCT.size == IMU_DATA_LEN


def decode_point(data):
    """LidarPointData (protocol.h lines 130-160)."""
    if len(data) != POINT_DATA_LEN:
        raise ValueError("point data length %d" % len(data))
    v = _POINT_STRUCT.unpack(data)
    return {
        "seq": v[0], "payload_size": v[1], "sec": v[2], "nsec": v[3],
        "sys_rotation_period": v[4], "com_rotation_period": v[5],
        "dirty_index": v[6], "packet_lost_up": v[7], "packet_lost_down": v[8],
        "apd_temperature": v[9], "apd_voltage": v[10], "laser_voltage": v[11],
        "imu_temperature": v[12],
        "a_axis_dist": v[13], "b_axis_dist": v[14], "theta_angle_bias": v[15],
        "alpha_angle_bias": v[16], "beta_angle": v[17], "xi_angle": v[18],
        "range_bias": v[19], "range_scale": v[20],
        "com_horizontal_angle_start": v[21], "com_horizontal_angle_step": v[22],
        "scan_period": v[23], "range_min": v[24], "range_max": v[25],
        "angle_min": v[26], "angle_increment": v[27], "time_increment": v[28],
        "point_num": v[29],
        "ranges": v[30:330], "intensities": v[330:630],
    }


def decode_imu(data):
    if len(data) != IMU_DATA_LEN:
        raise ValueError("imu data length %d" % len(data))
    v = _IMU_STRUCT.unpack(data)
    return {"seq": v[0], "payload_size": v[1], "sec": v[2], "nsec": v[3],
            "quat": v[4:8], "gyro": v[8:11], "accel": v[11:14]}


def decode_ack(data):
    if len(data) < 16:
        raise ValueError("ack length %d" % len(data))
    p, c, val, st = struct.unpack_from("<IIII", data)
    return {"packet_type": p, "cmd_type": c, "cmd_value": val, "status": st}


def _cstr(b):
    return b.split(b"\x00", 1)[0].decode("ascii", "replace")


def decode_version(data):
    if len(data) < 40:
        raise ValueError("version length %d" % len(data))
    return {
        "hw": ".".join(str(x) for x in data[0:4]),
        "sw": ".".join(str(x) for x in data[4:8]),
        "name": _cstr(data[8:32]),
        "date": _cstr(data[32:40]),
    }


def decode_timestamp(data):
    sec, nsec = struct.unpack_from("<II", data)
    return {"sec": sec, "nsec": nsec}


def point_xyz(d, range_min=0.0, range_max=100.0):
    """Port of parseFromPacketToPointCloud (unitree_lidar_utilities.h 127-223).

    Returns (points, n_valid) where points = [(x, y, z, range_m, intensity)].
    The SDK uses 32-bit floats; this uses doubles (differences ~1e-6 m).
    """
    # lines 141-148: intermediate trig terms from beta and xi
    sin_beta = math.sin(d["beta_angle"]); cos_beta = math.cos(d["beta_angle"])
    sin_xi = math.sin(d["xi_angle"]); cos_xi = math.cos(d["xi_angle"])
    cos_beta_sin_xi = cos_beta * sin_xi
    sin_beta_cos_xi = sin_beta * cos_xi
    sin_beta_sin_xi = sin_beta * sin_xi
    cos_beta_cos_xi = cos_beta * cos_xi
    # lines 167-170: start angles and per-point steps
    alpha = d["angle_min"] + d["alpha_angle_bias"]
    alpha_step = d["angle_increment"]
    theta = d["com_horizontal_angle_start"] + d["theta_angle_bias"]
    theta_step = d["com_horizontal_angle_step"]
    scale, bias = d["range_scale"], d["range_bias"]
    b_axis, a_axis = d["b_axis_dist"], d["a_axis_dist"]
    pts = []
    ranges, inten = d["ranges"], d["intensities"]
    for j in range(min(d["point_num"], 300)):   # loop at line 180; steps at 180-181
        r_raw = ranges[j]
        a_cur, t_cur = alpha + j * alpha_step, theta + j * theta_step
        if r_raw < 1:                                   # line 184: invalid
            continue
        rf = scale * (r_raw + bias)                     # line 190
        if rf < d["range_min"] or rf > d["range_max"]:  # line 193
            continue
        if rf < range_min or rf > range_max:            # line 199
            continue
        sa, ca = math.sin(a_cur), math.cos(a_cur)       # lines 205-208
        st, ct = math.sin(t_cur), math.cos(t_cur)
        A = (-cos_beta_sin_xi + sin_beta_cos_xi * sa) * rf + b_axis   # line 210
        B = ca * cos_xi * rf                                          # line 211
        C = (sin_beta_sin_xi + cos_beta_cos_xi * sa) * rf             # line 212
        x = ct * A - st * B                                           # line 214
        y = st * A + ct * B                                           # line 215
        z = C + a_axis                                                # line 216
        pts.append((x, y, z, rf, inten[j]))
    return pts, len(pts)


def count_valid(d):
    """Valid-range count per SDK lines 184-196 (no xyz math)."""
    n = 0
    for r in d["ranges"][:min(d["point_num"], 300)]:
        if r < 1:
            continue
        rf = d["range_scale"] * (r + d["range_bias"])
        if d["range_min"] <= rf <= d["range_max"]:
            n += 1
    return n


# ---------------------------------------------------------------------------
# Send whitelist
# ---------------------------------------------------------------------------
def check_whitelist(ptype, data):
    if len(data) < 4:
        raise ValueError("refusing to send: data too short")
    first = struct.unpack_from("<I", data)[0]
    if (ptype, first) not in SEND_WHITELIST:
        raise ValueError("refusing to send packet type %d cmd %d: not whitelisted"
                         % (ptype, first))
    if ptype == PT_USER_CMD:
        if len(data) != 8:
            raise ValueError("user cmd must be 8 data bytes")
        val = struct.unpack_from("<I", data, 4)[0]
        if first == CMD_STANDBY and val not in (0, 1):
            raise ValueError("standby value must be 0 or 1")
    if ptype == PT_WORK_MODE and data != struct.pack("<I", 0):
        raise ValueError("work mode data must be exactly mode 0")


# ---------------------------------------------------------------------------
# Lidar I/O
# ---------------------------------------------------------------------------
class Lidar:
    def __init__(self, local_ip, local_port, lidar_ip, lidar_port):
        self.local = (local_ip, local_port)
        self.lidar = (lidar_ip, lidar_port)
        self.sock = None
        self.parser = Parser()
        self.lock = threading.Lock()
        self.queues = collections.defaultdict(lambda: queue.Queue(maxsize=2000))
        self.counts = collections.Counter()
        self.gaps = collections.Counter()          # seq gaps per type
        self.last_seq = {}
        self.times = {PT_POINT: [], PT_IMU: []}    # monotonic arrival times
        self.last_time = {}
        self.last_point = None
        self.last_imu = None
        self.misc = collections.deque(maxlen=500)  # (t, type, data), non 102/104
        self.sources = collections.Counter()
        self.first_pkt_evt = threading.Event()
        self.capture = None
        self.stop = threading.Event()
        self.thread = None

    # -- lifecycle --
    def open(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
        except OSError:
            pass
        if hasattr(socket, "SIO_UDP_CONNRESET"):    # Windows: ignore ICMP resets
            try:
                s.ioctl(socket.SIO_UDP_CONNRESET, False)
            except (OSError, ValueError):
                pass
        s.bind(self.local)
        s.settimeout(0.2)
        self.sock = s
        self.thread = threading.Thread(target=self._rx, daemon=True)
        self.thread.start()

    def close(self):
        self.stop.set()
        if self.thread:
            self.thread.join(timeout=1.0)
        if self.sock:
            self.sock.close()

    # -- receive thread --
    def _rx(self):
        while not self.stop.is_set():
            try:
                buf, addr = self.sock.recvfrom(65535)
            except socket.timeout:
                continue
            except ConnectionResetError:
                continue
            except OSError:
                if self.stop.is_set():
                    return
                time.sleep(0.05)
                continue
            now = time.monotonic()
            with self.lock:
                pkts = self.parser.feed(buf)
            for ptype, data, raw in pkts:
                self._dispatch(now, addr, ptype, data)

    def _dispatch(self, now, addr, ptype, data):
        decoded = None
        try:
            if ptype == PT_POINT:
                decoded = decode_point(data)
            elif ptype == PT_IMU:
                decoded = decode_imu(data)
        except ValueError:
            with self.lock:
                self.parser.framing_errors += 1
            return
        with self.lock:
            self.counts[ptype] += 1
            self.sources[addr] += 1
            self.last_time[ptype] = now
            self.first_pkt_evt.set()
            if decoded is not None:
                seq = decoded["seq"]
                last = self.last_seq.get(ptype)
                if last is not None:
                    gap = (seq - last - 1) & 0xFFFFFFFF
                    if 0 < gap < 0x80000000:
                        self.gaps[ptype] += gap
                self.last_seq[ptype] = seq
                self.times[ptype].append(now)
                if ptype == PT_POINT:
                    self.last_point = decoded
                else:
                    self.last_imu = decoded
                if self.capture is not None:
                    self.capture[ptype].append(decoded)
            else:
                self.misc.append((now, ptype, data))
        if decoded is None:
            q = self.queues[ptype]
            try:
                q.put_nowait((now, data))
            except queue.Full:
                pass

    # -- stats helpers --
    def snapshot(self):
        with self.lock:
            return {"counts": dict(self.counts), "gaps": dict(self.gaps),
                    "crc": self.parser.crc_errors, "framing": self.parser.framing_errors}

    def rate(self, ptype, t0, t1):
        if t1 <= t0:
            return 0.0
        with self.lock:
            ts = list(self.times.get(ptype, ()))
        n = sum(1 for t in ts if t0 <= t < t1)
        return n / (t1 - t0)

    def count_since(self, ptype, t0):
        with self.lock:
            return sum(1 for t in self.times.get(ptype, ()) if t >= t0)

    def first_since(self, ptype, t0):
        with self.lock:
            for t in self.times.get(ptype, ()):
                if t >= t0:
                    return t
        return None

    def start_capture(self):
        with self.lock:
            self.capture = {PT_POINT: [], PT_IMU: []}

    def end_capture(self):
        with self.lock:
            c, self.capture = self.capture, None
        return c

    def drain(self, *ptypes):
        for p in ptypes:
            q = self.queues[p]
            while True:
                try:
                    q.get_nowait()
                except queue.Empty:
                    break

    # -- sending --
    def send(self, ptype, data):
        check_whitelist(ptype, data)
        self.sock.sendto(build_packet(ptype, data), self.lidar)

    def command(self, ptype, data, also_type=None, tries=3, timeout=1.5, linger=0.5):
        """Send and wait for ACK (and optionally a packet of also_type).

        Retries up to `tries` times when neither arrives within `timeout`.
        Returns (ack_dict_or_None, also_data_or_None, attempts).
        """
        first = struct.unpack_from("<I", data)[0]
        ack = also = None
        attempts = 0
        for attempts in range(1, tries + 1):
            self.drain(PT_ACK)
            if also_type is not None:
                self.drain(also_type)
            self.send(ptype, data)
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                if ack is None:
                    try:
                        _, d = self.queues[PT_ACK].get(timeout=0.05)
                        a = decode_ack(d)
                        if a["packet_type"] == ptype and (
                                ptype == PT_WORK_MODE or a["cmd_type"] == first):
                            ack = a
                    except (queue.Empty, ValueError):
                        pass
                if also_type is not None and also is None:
                    try:
                        _, also = self.queues[also_type].get_nowait()
                    except queue.Empty:
                        pass
                got_all = ack is not None and (also_type is None or also is not None)
                if got_all:
                    return ack, also, attempts
                if (ack is not None or also is not None):
                    deadline = min(deadline, time.monotonic() + linger) \
                        if linger else time.monotonic()
                    # keep polling for the other until linger expires
                    if time.monotonic() >= deadline:
                        break
            if ack is not None or also is not None:
                return ack, also, attempts
        return ack, also, attempts


# ---------------------------------------------------------------------------
# Test runner
# ---------------------------------------------------------------------------
class Runner:
    def __init__(self, lidar, args):
        self.l = lidar
        self.args = args
        self.results = []
        self.ctx = {}

    def record(self, name, status, msg, **data):
        print("[%s] %s: %s" % (status, name, msg), flush=True)
        self.results.append({"step": name, "status": status, "message": msg, "data": data})

    def info(self, msg):
        print("       " + msg, flush=True)

    # step 1
    def s_connect(self):
        name = "1 connect"
        t0 = time.monotonic()
        ok = self.l.first_pkt_evt.wait(5.0)
        if not ok:
            self.record(name, "FAIL", "no valid packet from %s within 5 s (bound %s:%d)" %
                        (self.l.lidar[0], *self.l.local))
            return False
        dt = time.monotonic() - t0
        with self.l.lock:
            src = ", ".join("%s:%d (%d pkts)" % (a[0], a[1], n) for a, n in self.l.sources.items())
        self.record(name, "PASS", "first packet after %.2f s from %s" % (dt, src),
                    first_packet_s=dt, source=src)
        return True

    # step 2
    def s_version(self, name="2 version"):
        ack, ver, att = self.l.command(PT_USER_CMD, struct.pack("<II", CMD_VERSION_GET, 0),
                                       also_type=PT_VERSION, timeout=1.5, linger=1.5)
        data = {"attempts": att}
        if ack:
            self.info("ACK: %s" % ack)
            data["ack"] = ack
        if ver:
            try:
                v = decode_version(ver)
                self.info("hw %s  fw %s  name '%s'  date '%s'" % (v["hw"], v["sw"], v["name"], v["date"]))
                data["version"] = v
            except ValueError as e:
                self.info("version packet undecodable: %s (%s)" % (e, ver.hex()))
        if not ack and not ver:
            self.record(name, "FAIL", "neither ACK nor version packet after %d tries" % att, **data)
            return False
        what = ("ACK status %s" % ACK_NAMES.get(ack["status"], ack["status"]) if ack else "no ACK") + \
               (", version packet" if ver else ", no version packet")
        self.record(name, "PASS", what + " (%d attempt(s))" % att, **data)
        return True

    # step 3
    def s_baseline(self, name="3 stream baseline", keep=True):
        dur = self.args.duration
        s0 = self.l.snapshot()
        t0 = time.monotonic()
        self.l.start_capture()
        time.sleep(dur)
        t1 = time.monotonic()
        cap = self.l.end_capture()
        s1 = self.l.snapshot()
        rp = self.l.rate(PT_POINT, t0, t1)
        ri = self.l.rate(PT_IMU, t0, t1)
        gp = s1["gaps"].get(PT_POINT, 0) - s0["gaps"].get(PT_POINT, 0)
        gi = s1["gaps"].get(PT_IMU, 0) - s0["gaps"].get(PT_IMU, 0)
        crc = s1["crc"] - s0["crc"]
        fr = s1["framing"] - s0["framing"]
        if keep:
            self.ctx["baseline_point_rate"] = rp
            self.ctx["baseline_imu_rate"] = ri
            self.ctx["cap"] = cap
        status = "PASS" if (rp > 0 and ri > 0 and crc == 0) else "FAIL"
        msg = ("points %.1f/s, IMU %.1f/s over %.1f s; seq gaps points=%d imu=%d; "
               "crc errors=%d framing errors=%d" % (rp, ri, t1 - t0, gp, gi, crc, fr))
        self.record(name, status, msg, point_rate=rp, imu_rate=ri, point_gaps=gp, imu_gaps=gi,
                    crc_errors=crc, framing_errors=fr, duration_s=t1 - t0)
        return rp

    # step 4
    def s_validity(self):
        name = "4 data validity"
        cap = self.ctx.get("cap")
        if not cap or (not cap[PT_POINT] and not cap[PT_IMU]):
            self.record(name, "FAIL", "no baseline data captured")
            return
        data = {}
        problems = []
        pk = cap[PT_POINT]
        if pk:
            t0 = time.monotonic()
            allpts = []
            total = 0
            for d in pk:
                pts, _ = point_xyz(d)
                allpts.extend(pts)
                total += min(d["point_num"], 300)
            el = time.monotonic() - t0
            nv = len(allpts)
            frac = nv / total if total else 0.0
            span = self.ctx.get("baseline_span") or self.args.duration
            data["points_per_s"] = nv / span
            data["valid_fraction"] = frac
            self.info("points: %d decoded from %d packets (%.0f valid pts/s over %.1f s, math took %.1f s)" %
                      (nv, len(pk), nv / span, span, el))
            self.info("valid ranges: %.1f%% of %d (within packet range_min/range_max)" % (100 * frac, total))
            if nv:
                rs = [p[3] for p in allpts]
                xs = [p[0] for p in allpts]; ys = [p[1] for p in allpts]; zs = [p[2] for p in allpts]
                data["range_min_m"], data["range_med_m"], data["range_max_m"] = min(rs), statistics.median(rs), max(rs)
                data["bbox"] = {"x": [min(xs), max(xs)], "y": [min(ys), max(ys)], "z": [min(zs), max(zs)]}
                self.info("distance m: min %.3f  median %.3f  max %.3f" % (data["range_min_m"], data["range_med_m"], data["range_max_m"]))
                self.info("bbox m: x[%.2f, %.2f] y[%.2f, %.2f] z[%.2f, %.2f]" %
                          (min(xs), max(xs), min(ys), max(ys), min(zs), max(zs)))
            else:
                problems.append("no valid points")

            def mean(k):
                return statistics.fmean(d[k] for d in pk)
            st = {k: mean(k) for k in ("dirty_index", "packet_lost_up", "packet_lost_down",
                                       "sys_rotation_period", "com_rotation_period",
                                       "apd_temperature", "imu_temperature",
                                       "apd_voltage", "laser_voltage")}
            data["lidar_state_mean"] = st
            self.info("lidar state (mean): dirty_index %.2f, packet_lost up %.3f / down %.3f" %
                      (st["dirty_index"], st["packet_lost_up"], st["packet_lost_down"]))
            self.info("rotation period up %.0f / down %.0f (raw units); temps apd %.1f C, imu %.1f C; "
                      "voltages apd %.2f V, laser %.2f V" %
                      (st["sys_rotation_period"], st["com_rotation_period"], st["apd_temperature"],
                       st["imu_temperature"], st["apd_voltage"], st["laser_voltage"]))
        else:
            problems.append("no point packets")
        im = cap[PT_IMU]
        if im:
            acc = statistics.fmean(math.sqrt(sum(c * c for c in d["accel"])) for d in im)
            qn = statistics.fmean(math.sqrt(sum(c * c for c in d["quat"])) for d in im)
            gy = statistics.fmean(math.sqrt(sum(c * c for c in d["gyro"])) for d in im)
            data.update(accel_mean=acc, quat_norm_mean=qn, gyro_mean=gy)
            self.info("IMU: mean |accel| %.3f m/s^2, quat norm %.4f, mean |gyro| %.4f rad/s (%d samples)" %
                      (acc, qn, gy, len(im)))
            if not (9.0 <= acc <= 10.6):
                problems.append("|accel| %.2f outside 9.0..10.6" % acc)
            if abs(qn - 1.0) > 0.05:
                self.info("WARNING: quaternion norm not ~1")
        else:
            problems.append("no IMU packets")
        self.record(name, "FAIL" if problems else "PASS",
                    "; ".join(problems) if problems else "points and IMU look sane", **data)

    # steps 5/6
    def s_standby(self):
        name = "5 standby"
        self.ctx["standby_sent"] = True
        t_cmd = time.monotonic()
        ack, _, att = self.l.command(PT_USER_CMD, struct.pack("<II", CMD_STANDBY, 1))
        time.sleep(2.0)
        t0 = time.monotonic()
        time.sleep(3.0)
        t1 = time.monotonic()
        rp = self.l.rate(PT_POINT, t0, t1)
        ri = self.l.rate(PT_IMU, t0, t1)
        ackok = ack is not None and ack["status"] == ACK_SUCCESS
        stopped = rp < 5.0
        msg = ("ACK %s (%d attempt(s)); point rate %.1f/s in 3 s window after 2 s spin-down; "
               "IMU %s (%.1f/s)" % (ack["status"] if ack else "none", att, rp,
                                    "keeps streaming" if ri > 5 else "stopped", ri))
        self.record(name, "PASS" if (ackok and stopped) else "FAIL", msg,
                    ack=ack, point_rate=rp, imu_rate=ri, imu_continues=ri > 5)

    def s_start(self):
        name = "6 start"
        if not self.ctx.get("standby_sent"):
            self.record(name, "SKIP", "standby was never sent")
            return
        base = self.ctx.get("baseline_point_rate") or 0.0
        t_send = time.monotonic()
        ack, _, att = self.l.command(PT_USER_CMD, struct.pack("<II", CMD_STANDBY, 0))
        t_first = None
        t_rate = None
        deadline = t_send + 15.0
        while time.monotonic() < deadline:
            now = time.monotonic()
            if t_first is None:
                f = self.l.first_since(PT_POINT, t_send)
                if f is not None:
                    t_first = f - t_send
            if t_first is not None and base > 0:
                if self.l.rate(PT_POINT, now - 1.0, now) >= 0.9 * base:
                    t_rate = now - t_send
                    break
            elif t_first is not None and base == 0:
                break
            time.sleep(0.1)
        data = dict(ack=ack, resume_s=t_first, rate_recovered_s=t_rate, attempts=att)
        if t_first is None:
            self.record(name, "FAIL", "ACK %s; point packets did NOT resume within 15 s" %
                        (ack["status"] if ack else "none"), **data)
            return
        rec = ("rate back >=90%% of baseline (%.0f/s) after %.2f s" % (base, t_rate)) if t_rate is not None \
            else "rate NOT back above 90%% of baseline (%.0f/s) within 15 s" % base
        self.record(name, "PASS", "ACK %s; points resumed after %.2f s; %s" %
                    (ack["status"] if ack else "none (!)", t_first, rec), **data)

    # step 7
    def s_latency(self):
        name = "7 latency"
        t_send = time.monotonic()
        ack, _, att = self.l.command(PT_USER_CMD, struct.pack("<II", CMD_LATENCY, 0))
        time.sleep(1.5)
        with self.l.lock:
            extra = [(t, p, d) for (t, p, d) in self.l.misc if t >= t_send and p != PT_ACK]
        self.info("ACK: %s" % (ack,))
        out = []
        for t, p, d in extra[:10]:
            if p == PT_TIMESTAMP and len(d) >= 8:
                desc = str(decode_timestamp(d))
            else:
                desc = d[:64].hex()
            self.info("packet type %d, %d data bytes, +%.3f s: %s" % (p, len(d), t - t_send, desc))
            out.append({"type": p, "len": len(d), "hex": d[:64].hex()})
        self.record(name, "PASS", "ACK %s; %d other packet(s) (informational)" %
                    (ack["status"] if ack else "none", len(extra)), ack=ack, packets=out)

    # step 8
    def s_workmode(self):
        name = "8 work mode"
        now = time.monotonic()
        rp = self.l.rate(PT_POINT, now - 2.0, now)
        ri = self.l.rate(PT_IMU, now - 2.0, now)
        n2d = self.l.snapshot()["counts"].get(PT_POINT2D, 0)
        if rp <= 0 or ri <= 0 or n2d:
            self.record(name, "SKIP", "no evidence of 3D+IMU+Ethernet mode "
                        "(3D points %.1f/s, IMU %.1f/s, 2D packets seen %d)" % (rp, ri, n2d))
            return
        data = struct.pack("<I", 0)        # hard-coded: standard FOV, 3D, IMU on, Ethernet
        ack, _, att = self.l.command(PT_WORK_MODE, data)
        ok = ack is not None and ack["status"] == ACK_SUCCESS
        self.record(name, "PASS" if ok else "FAIL",
                    "sent mode 0; ACK %s (%d attempt(s)); not reset (use --reset to apply)" %
                    (ack["status"] if ack else "none", att), ack=ack)

    # step 9
    def s_reset(self):
        name = "9 reset"
        base = self.ctx.get("baseline_point_rate") or 0.0
        t_send = time.monotonic()
        ack, _, att = self.l.command(PT_USER_CMD, struct.pack("<II", CMD_RESET, 0), tries=3)
        stopped_at = back_at = None
        deadline = t_send + 60.0
        last_seen = lambda: max([t for k in (PT_POINT, PT_IMU)
                                 for t in [self.l.last_time.get(k, 0)]] or [0])
        while time.monotonic() < deadline:
            now = time.monotonic()
            if stopped_at is None:
                if now - last_seen() > 0.5:
                    stopped_at = last_seen() - t_send
                elif now - t_send > 10.0:
                    break            # stream never paused
            else:
                if last_seen() > t_send + stopped_at + 0.5:
                    back_at = last_seen() - t_send
                    break
            time.sleep(0.1)
        data = dict(ack=ack, stopped_s=stopped_at, back_s=back_at)
        acked = ack is not None
        if stopped_at is None:
            self.record(name, "PASS" if acked else "FAIL",
                        "ACK %s; stream never paused >0.5 s in 10 s (reset had no visible gap)" %
                        (ack["status"] if ack else "none"), **data)
        elif back_at is None:
            self.record(name, "FAIL", "stream stopped at +%.1f s and did not come back within 60 s" % stopped_at, **data)
            return
        else:
            self.record(name, "PASS", "ACK %s; stream stopped after %.1f s, back after %.1f s" %
                        (ack["status"] if ack else "none", stopped_at, back_at), **data)
        # rotation check
        t_ref = time.monotonic()
        if self.l.first_since(PT_POINT, t_ref) is None:
            t_w = time.monotonic()
            while time.monotonic() - t_w < 15.0 and self.l.first_since(PT_POINT, t_w) is None:
                time.sleep(0.1)
            if self.l.first_since(PT_POINT, t_w) is None:
                self.info("no point packets 15 s after reset; sending start")
                self.l.command(PT_USER_CMD, struct.pack("<II", CMD_STANDBY, 0))
                t_w = time.monotonic()
                while time.monotonic() - t_w < 15.0 and self.l.first_since(PT_POINT, t_w) is None:
                    time.sleep(0.1)
                if self.l.first_since(PT_POINT, t_w) is None:
                    self.record("9a rotation", "FAIL", "no point packets even after start")
                    return
                self.record("9a rotation", "PASS", "points resumed after explicit start")
        time.sleep(2.0)
        self.s_version("9b version after reset")
        self.s_baseline("9c baseline after reset", keep=False)


def run_tests(args):
    lidar = Lidar(args.local_ip, args.local_port, args.lidar_ip, args.lidar_port)
    try:
        lidar.open()
    except OSError as e:
        print("[FAIL] 1 connect: cannot bind %s:%d: %s" % (args.local_ip, args.local_port, e))
        return [{"step": "1 connect", "status": "FAIL", "message": str(e), "data": {}}]
    r = Runner(lidar, args)
    try:
        if not r.s_connect():
            return r.results

        def guarded(fn, label, *a):
            try:
                return fn(*a)
            except Exception as e:           # a bug must not kill the safety sequence
                r.record(label, "FAIL", "exception: %r" % (e,))

        guarded(r.s_version, "2 version")
        t0 = time.monotonic()
        guarded(r.s_baseline, "3 stream baseline")
        r.ctx["baseline_span"] = time.monotonic() - t0
        guarded(r.s_validity, "4 data validity")
        try:
            guarded(r.s_standby, "5 standby")
        finally:
            guarded(r.s_start, "6 start")
        guarded(r.s_latency, "7 latency")
        if args.set_work_mode:
            guarded(r.s_workmode, "8 work mode")
        else:
            r.record("8 work mode", "SKIP", "not requested (--set-work-mode)")
        if args.reset:
            guarded(r.s_reset, "9 reset")
        else:
            r.record("9 reset", "SKIP", "not requested (--reset)")
    finally:
        lidar.close()
    return r.results


# ---------------------------------------------------------------------------
# Self-test (no sockets)
# ---------------------------------------------------------------------------
def _synthetic_point(seq=7):
    ranges = [0] * 300
    ranges[0] = 1000      # raw mm
    ranges[1] = 0         # invalid
    ranges[2] = 60000     # out of range_max
    inten = [0] * 300
    inten[0] = 123
    # DataInfo, state, param, line info
    body = struct.pack("<IIII", seq, POINT_DATA_LEN, 11, 22)
    body += struct.pack("<II7f", 100, 200, 1.5, 0.1, 0.2, 30.0, 12.0, 24.0, 35.0)
    # a_axis, b_axis, theta_bias, alpha_bias, beta, xi, range_bias, range_scale
    body += struct.pack("<8f", 0.05, 0.02, 0.1, 0.2, 0.3, 0.4, 5.0, 0.002)
    # theta_start, theta_step, scan_period, range_min, range_max, angle_min, angle_inc, time_inc
    body += struct.pack("<8f", 0.5, 0.01, 0.1, 0.1, 30.0, 0.25, 0.02, 1e-4)
    body += struct.pack("<I", 3)
    body += struct.pack("<300H", *ranges) + struct.pack("<300B", *inten)
    assert len(body) == POINT_DATA_LEN
    return body


def _hand_point():
    """Hand computation of point 0 of _synthetic_point per SDK lines 190-216."""
    f = lambda x: struct.unpack("<f", struct.pack("<f", x))[0]   # float32 quantize inputs
    a_axis, b_axis = f(0.05), f(0.02)
    theta_bias, alpha_bias, beta, xi = f(0.1), f(0.2), f(0.3), f(0.4)
    rbias, rscale = f(5.0), f(0.002)
    r = rscale * (1000 + rbias)                     # = 2.01 m
    alpha = f(0.25) + alpha_bias                    # 0.45
    theta = f(0.5) + theta_bias                     # 0.6
    A = (-math.cos(beta) * math.sin(xi) + math.sin(beta) * math.cos(xi) * math.sin(alpha)) * r + b_axis
    B = math.cos(alpha) * math.cos(xi) * r
    C = (math.sin(beta) * math.sin(xi) + math.cos(beta) * math.cos(xi) * math.sin(alpha)) * r
    return (math.cos(theta) * A - math.sin(theta) * B,
            math.sin(theta) * A + math.cos(theta) * B,
            C + a_axis, r)


def selftest():
    fails = []

    def check(label, cond, extra=""):
        print("  %-46s %s %s" % (label, "ok" if cond else "FAIL", extra))
        if not cond:
            fails.append(label)

    print("selftest:")
    # sizes
    pp = build_packet(PT_POINT, _synthetic_point(), msg_type_check=210)
    check("point packet size 1044", len(pp) == 1044, str(len(pp)))
    imu_data = struct.pack("<IIII", 5, IMU_DATA_LEN, 1, 2) + struct.pack("<4f", 0.0, 0.0, 0.0, 1.0) + \
        struct.pack("<3f", 0.01, -0.02, 0.03) + struct.pack("<3f", 0.2, 0.3, 9.6)
    ip = build_packet(PT_IMU, imu_data)
    check("IMU packet size 80", len(ip) == 80, str(len(ip)))
    ap = build_packet(PT_ACK, struct.pack("<IIII", PT_USER_CMD, CMD_STANDBY, 1, ACK_SUCCESS))
    vdata = bytes([1, 1, 1, 1, 2, 3, 3, 0]) + b"L2-test".ljust(24, b"\x00") + b"20241031" + bytes(40)
    vp = build_packet(PT_VERSION, vdata)
    check("version data 80 B", len(vdata) == 80)
    check("header magic/crc layout", pp[:4] == MAGIC and pp[-2:] == TAIL and
          struct.unpack_from("<I", pp, len(pp) - 12)[0] == zlib.crc32(pp[12:-12]))

    # parser: clean, corrupted crc, garbage prefix, two packets in one datagram
    p = Parser()
    out = p.feed(pp)
    check("parse point packet", len(out) == 1 and out[0][0] == PT_POINT and out[0][2] == pp)
    bad = bytearray(ip)
    bad[20] ^= 0xFF
    out = p.feed(bytes(bad))
    check("corrupt CRC rejected + counted", out == [] and p.crc_errors == 1)
    out = p.feed(b"\x01\x02\x55\xAA\x00" + ap + vp)
    check("garbage before header, 2 packets", [o[0] for o in out] == [PT_ACK, PT_VERSION] and p.framing_errors >= 1,
          "framing_errors=%d" % p.framing_errors)
    out = p.feed(ip[:-5])
    check("truncated packet dropped", out == [])
    out = p.feed(ip + bytes(bad) + ip)
    check("good/bad/good in one datagram", len(out) == 2 and p.crc_errors == 2)

    # decoders
    d = decode_point(pp[12:-12])
    check("point header fields", d["seq"] == 7 and d["point_num"] == 3 and d["ranges"][0] == 1000
          and d["intensities"][0] == 123 and abs(d["dirty_index"] - 1.5) < 1e-6)
    m = decode_imu(imu_data)
    check("IMU fields", m["seq"] == 5 and abs(m["accel"][2] - 9.6) < 1e-5 and m["quat"][3] == 1.0)
    a = decode_ack(ap[12:-12])
    check("ACK fields", a == {"packet_type": 100, "cmd_type": 2, "cmd_value": 1, "status": 1})
    v = decode_version(vdata)
    check("version fields", v == {"hw": "1.1.1.1", "sw": "2.3.3.0", "name": "L2-test", "date": "20241031"}, str(v))

    # xyz math against hand-computed point
    pts, nv = point_xyz(d)
    hx, hy, hz, hr = _hand_point()
    check("valid count (invalid + out-of-range dropped)", nv == 1 and count_valid(d) == 1, "nv=%d" % nv)
    x, y, z, r, it = pts[0]
    err = max(abs(x - hx), abs(y - hy), abs(z - hz), abs(r - hr))
    check("xyz matches hand calc (<1e-5 m)", err < 1e-5,
          "got (%.5f, %.5f, %.5f) r=%.4f, hand (%.5f, %.5f, %.5f)  err=%.2e" % (x, y, z, r, hx, hy, hz, err))
    check("intensity carried", it == 123)

    # whitelist
    def refused(pt, data):
        try:
            check_whitelist(pt, data)
            return False
        except ValueError:
            return True
    ok_pairs = [(PT_USER_CMD, struct.pack("<II", c, 0)) for c in (1, 2, 3, 4)] + \
               [(PT_WORK_MODE, struct.pack("<I", 0))]
    check("whitelist allows 100/{1,2,3,4}, 107 mode 0",
          not any(refused(pt, dd) for pt, dd in ok_pairs))
    check("whitelist refuses cmd 5, 7, 6", all(refused(PT_USER_CMD, struct.pack("<II", c, 0)) for c in (5, 6, 7)))
    check("whitelist refuses 108/109", refused(108, struct.pack("<I", 0)) and refused(109, bytes(8)))
    check("whitelist refuses work mode 8 and standby value 2",
          refused(PT_WORK_MODE, struct.pack("<I", 8)) and refused(PT_USER_CMD, struct.pack("<II", 2, 2)))

    if fails:
        print("SELFTEST FAILED: %s" % ", ".join(fails))
        return 1
    print("SELFTEST PASSED")
    return 0


# ---------------------------------------------------------------------------
def main(argv=None):
    ap = argparse.ArgumentParser(description="Unitree L2 lidar UDP end-to-end test")
    ap.add_argument("--lidar-ip", default="192.168.1.62")
    ap.add_argument("--lidar-port", type=int, default=6101)
    ap.add_argument("--local-ip", default="192.168.1.2")
    ap.add_argument("--local-port", type=int, default=6201)
    ap.add_argument("--duration", type=float, default=5.0, help="baseline seconds (default 5)")
    ap.add_argument("--set-work-mode", action="store_true",
                    help="step 8: send work mode 0 (the only value ever sent)")
    ap.add_argument("--reset", action="store_true", help="step 9: reset the lidar and wait for it")
    ap.add_argument("--json", action="store_true", help="print JSON summary at the end")
    ap.add_argument("--selftest", action="store_true", help="offline protocol self-test, no sockets")
    args = ap.parse_args(argv)

    if args.selftest:
        return selftest()
    results = run_tests(args)
    print("\n=== summary ===")
    for r in results:
        print("%-5s %s" % (r["status"], r["step"]))
    nfail = sum(1 for r in results if r["status"] == "FAIL")
    print("%d FAIL, %d PASS, %d SKIP" % (nfail, sum(r["status"] == "PASS" for r in results),
                                        sum(r["status"] == "SKIP" for r in results)))
    if args.json:
        print(json.dumps({"results": results, "failed": nfail}, indent=2, default=str))
    return 1 if nfail else 0


if __name__ == "__main__":
    sys.exit(main())
