#!/usr/bin/env python3
"""Remote vehicle telemetry dashboard (base-station PC, Python 3 stdlib only).

Talks ONLY to the base ECU over UDP (port 4210): `vehicle` (cached vehicle
telemetry) and `status` (base ECU status). Keeps a history ring and a GPS
trail, logs a CSV and serves tools/telemetry_dash.html. Read-only: no commands
are forwarded to the boards.

    python3 tools/telemetry_dash.py --sim        # no hardware
    python3 tools/telemetry_dash.py              # base ECU at 192.168.1.50
"""
import argparse
import csv
import json
import math
import os
import queue
import random
import socket
import sys
import threading
import time
from collections import deque
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

HERE = os.path.dirname(os.path.abspath(__file__))
HTML_PATH = os.path.join(HERE, "telemetry_dash.html")
# History: two rings. `hist` is the long one (1 h) and is decimated to HIST_LONG_HZ (2 Hz -> 7200 samples; failed
# polls are always kept so the red "no reply" ticks stay exact); `hist_hi` keeps every sample (up to 20 Hz) for only
# HIST_HI_SECONDS, which feeds the g-g trail and short motion charts. Worst case 3600 s * 2 Hz + 60 s * 20 Hz plus
# lost polls stays under HISTORY_CAP / HIST_HI_CAP.
HISTORY_SECONDS = 3600
HISTORY_CAP = 20000
HIST_LONG_HZ = 2.0
HIST_HI_SECONDS = 60
HIST_HI_CAP = 1500
MAX_STREAM_CLIENTS = 16
STREAM_QUEUE = 64
STREAM_KEEPALIVE_S = 15
TRAIL_CAP = 20000
NEVER = 4294967295
STALE_MS = 3000      # vehicle data older than this -> "stale"
DOWN_MS = 3000       # no datagram from base for this long -> "down"
CSV_COLS = ["t_iso", "t_ms", "pc_ok", "base_age_ms", "rtt_ms", "lost", "rssi", "node",
            "fix", "sats", "hdop", "lat", "lon", "alt_m", "speed_mps", "course_deg",
            "utc", "note",
            "imu_state", "roll_deg", "pitch_deg", "yaw_deg", "lin_x", "lin_y", "lin_z",
            "lin_pk", "gyr_z_dps", "rv_acc", "h_acc_m", "fix_health",
            "wlan_rx_pps", "wlan_tx_pps", "wlan_tx_fail_pps", "wlan_rx_Bps", "wlan_tx_Bps"]
G = 9.80665
SIM_POLL_S = 0.1     # simulated base ECU poll period (matches BASE_POLL_MS=100)
GPS_STALE_MS = 3000  # GPS fix/frame older than this -> fix health "stale"
V_ACC_K = 1.5        # rough vertical/horizontal accuracy ratio

# Whitelist: the only commands this tool ever sends to the base ECU.
SAFE_CMDS = frozenset(["vehicle", "status"])


def num(v):
    return v if isinstance(v, (int, float)) and not isinstance(v, bool) else None


def dget(d, k):
    return d.get(k) if isinstance(d, dict) else None


def gps_health(g, extra_ms=0):
    """"good" / "stale" / "none" for a raw node 'gps' object.

    A node whose GPS is unplugged keeps reporting the last fix flag while the
    sentences are missing, so fix_age_ms / age_ms (plus extra_ms, the time the
    cached vehicle object has been sitting around) are the reliable signal."""
    if not isinstance(g, dict):
        return "none"
    q, fa, ga = num(g.get("q")), num(g.get("fix_age_ms")), num(g.get("age_ms"))
    if g.get("fix") != 1 or (q is not None and q <= 0) or fa == NEVER:
        return "none"
    if (fa or 0) + extra_ms >= GPS_STALE_MS or (ga or 0) + extra_ms >= GPS_STALE_MS:
        return "stale"
    return "good"


def gps_acc(g, uere):
    """Estimated (h_acc_m 1-sigma, h_acc95_m, v_acc_m) from HDOP x UERE; Nones if no valid HDOP.

    Rough: the MTK3339 reports no error ellipse. 95% ~ 2 sigma, vertical ~ 1.5 x horizontal."""
    hd = num(g.get("hdop")) if isinstance(g, dict) else None
    if hd is None or hd <= 0 or hd >= 9900:
        return None, None, None
    h = hd / 100.0 * uere
    return h, 2.0 * h, V_ACC_K * h


# ---------------------------------------------------------------- simulator

class SimSystem:
    """Simulates the base ECU (and the vehicle behind it)."""

    A, B = 250.0, 150.0                    # loop semi-axes, metres
    LAT0, LON0 = 40.7462, -74.0245

    def __init__(self):
        self.lock = threading.Lock()
        self.t0 = time.time()
        self.last = self.t0
        self.theta = 0.0
        self.v = 8.0
        self.rssi = -62.0
        self.alt = 34.4
        self.no_fix_until = 0.0
        self.next_nofix = self.t0 + random.uniform(25, 45)
        self.last_fix = self.t0
        # GPS quality simulation: slow HDOP wander + spikes, correlated sats, dropouts
        self.hdop, self.sats = 1.2, 9
        self.next_spike, self.spike_until = self.t0 + random.uniform(15, 30), 0.0
        self.gps_drop_until = 0.0
        self.next_gps_drop = self.t0 + random.uniform(40, 70)
        self.gps_pos = (0, 0, 0)
        self.lat, self.lon = self.LAT0 + self.B / 111320.0 * 0, self.LON0
        self.crs = 0.0
        # bridge (base ECU poll of vehicle)
        self.next_tick = self.t0 + SIM_POLL_S
        self.cache = None
        self.cache_t = None
        self.rtt = 0
        self.polls = self.replies = self.lost = self.consec = 0
        self.step = 0
        # simulated radio packet counters (cumulative) driven by wandering rates
        self.b_rx = self.b_tx = self.b_fail = self.b_eth = 0.0
        self.b_rxB = self.b_txB = self.b_txok = 0.0
        self.b_rate_rx, self.b_rate_tx = 40.0, 32.0
        self.b_burst_until, self.b_next_burst = 0.0, self.t0 + random.uniform(10, 25)
        self.b_last = self.t0
        # IMU simulation (node 0 rides the loop, node 2 sits still)
        self.imu_pk = deque()              # (t, |lin| m/s^2) for the 1 s peak
        self.imu_drop = {0: 0.0, 2: 0.0}   # node -> time until which the IMU shows "init"
        self.imu_next_drop = {0: self.t0 + random.uniform(30, 60), 2: self.t0 + random.uniform(20, 50)}
        self.imu_yaw2 = random.uniform(0, 360)
        self.vdot = 0.0
        self.kappa = 0.0

    def _advance(self, now):
        dt = max(0.0, min(2.0, now - self.last))
        self.last = now
        t = now - self.t0
        self.v = 10.0 + 5.0 * math.sin(t / 17.0) * math.cos(t / 41.0)   # 5..15 m/s
        a, b, th = self.A, self.B, self.theta
        speed_th = math.hypot(a * math.sin(th), b * math.cos(th))
        self.theta = (th + self.v * dt / speed_th) % (2 * math.pi)
        th = self.theta
        x, y = a * math.cos(th), b * math.sin(th)
        dx, dy = -a * math.sin(th), b * math.cos(th)
        self.crs = (math.degrees(math.atan2(dx, dy)) + 360.0) % 360.0
        self.lat = self.LAT0 + y / 111320.0
        self.lon = self.LON0 + x / (111320.0 * math.cos(math.radians(self.LAT0)))
        self.vdot = 5.0 * (math.cos(t / 17.0) * math.cos(t / 41.0) / 17.0
                           - math.sin(t / 17.0) * math.sin(t / 41.0) / 41.0)
        self.kappa = a * b / speed_th ** 3          # path curvature, 1/m
        self.rssi += random.gauss(0, 1.4) + (-68 - self.rssi) * 0.03
        self.rssi = max(-100.0, min(-48.0, self.rssi))
        self.alt = 34.4 + 1.5 * math.sin(t / 23.0) + random.gauss(0, 0.05)
        if now >= self.next_spike and now >= self.spike_until:
            self.spike_until = now + random.uniform(2, 5)
            self.next_spike = self.spike_until + random.uniform(20, 50)
        h = 1.65 + 0.95 * math.sin(t / 45.0 + 1.0) + random.gauss(0, 0.04)
        if now < self.spike_until:
            h = max(h, random.uniform(2.6, 3.0))
        self.hdop = max(0.7, min(3.0, h))
        self.sats = int(round(max(4.0, min(12.0, 12.0 - (self.hdop - 0.7) / 2.3 * 8.0 + random.gauss(0, 0.5)))))
        if now >= self.next_gps_drop and now >= self.gps_drop_until and now >= self.no_fix_until:
            self.gps_drop_until = now + random.uniform(6, 12)
            self.next_gps_drop = self.gps_drop_until + random.uniform(50, 100)
        if now >= self.next_nofix and now >= self.no_fix_until:
            self.no_fix_until = now + random.uniform(4, 9)
            self.next_nofix = self.no_fix_until + random.uniform(40, 90)

    @staticmethod
    def _quat(roll, pitch, yaw):
        """Q14 [i, j, k, real] from roll/pitch/yaw radians (ZYX)."""
        cr, sr = math.cos(roll / 2), math.sin(roll / 2)
        cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
        cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
        w = cr * cp * cy + sr * sp * sy
        x = sr * cp * cy - cr * sp * sy
        y = cr * sp * cy + sr * cp * sy
        z = cr * cp * sy - sr * sp * cy
        return [int(round(c * 16384)) for c in (x, y, z, w)]

    def _imu(self, nid, now):
        """IMU object for a node (see the vehicle telem JSON)."""
        t = now - self.t0
        if now >= self.imu_next_drop[nid] and now >= self.imu_drop[nid]:
            self.imu_drop[nid] = now + random.uniform(2, 5)
            self.imu_next_drop[nid] = self.imu_drop[nid] + random.uniform(40, 90)
        age = random.randint(5, 45)
        base = {"age_ms": age, "resets": 0, "i2c_err": 0, "hz": 50}
        if now < self.imu_drop[nid]:
            base.update({"state": 1, "acc": [0, 0, 0], "lin": [0, 0, 0], "gyr": [0, 0, 0],
                         "q": [0, 0, 0, 16384], "rpy": [0, 0, 0], "acc_q": 0, "gyr_q": 0,
                         "rv_q": 0, "hdg_acc": 18000, "lin_pk": 0})
            return base
        n = lambda s: random.gauss(0, s)
        if nid == 0:
            ay = self.v * self.v * self.kappa          # lateral, + = left (loop is CCW)
            ax = self.vdot
            gz = math.degrees(self.v * self.kappa)     # deg/s, + = left turn
            lin = [ax + n(0.05), ay + n(0.05), n(0.08)]
            roll = -0.5 * ay + 1.5 * math.sin(t / 7.0) + n(0.05)
            pitch = -0.8 * ax + 1.0 * math.sin(t / 11.0) + n(0.05)
            yaw = (self.crs + n(0.3)) % 360.0
            gyr = [n(0.4) + 0.3 * pitch, n(0.4) - 0.3 * roll, gz + n(0.3)]
        else:
            lin = [n(0.03), n(0.03), n(0.04)]
            roll, pitch = 0.4 + n(0.02), -0.7 + n(0.02)
            self.imu_yaw2 = (self.imu_yaw2 + 0.01) % 360.0
            yaw = self.imu_yaw2
            gyr = [n(0.1), n(0.1), n(0.1)]
        mag = math.sqrt(sum(c * c for c in lin))
        self.imu_pk.append((now, nid, mag))
        while self.imu_pk and self.imu_pk[0][0] < now - 1.0:
            self.imu_pk.popleft()
        pk = max([m for (_t, i, m) in self.imu_pk if i == nid] or [0.0])
        r, p = math.radians(roll), math.radians(pitch)
        grav = [-G * math.sin(p), G * math.sin(r) * math.cos(p), G * math.cos(r) * math.cos(p)]
        acc = [lin[i] + grav[i] for i in range(3)]
        base.update({"state": 2,
                     "acc": [int(round(c * 100)) for c in acc],
                     "lin": [int(round(c * 100)) for c in lin],
                     "gyr": [int(round(c * 10)) for c in gyr],
                     "q": self._quat(r, p, -math.radians(yaw)),
                     "rpy": [int(round(roll * 100)), int(round(pitch * 100)), int(round(yaw * 100)) % 36000],
                     "acc_q": 3, "gyr_q": 3, "rv_q": 3 if random.random() > 0.1 else 2,
                     "hdg_acc": int(random.randint(900, 1600) if nid == 0 else random.randint(300, 700)),
                     "lin_pk": int(round(pk * 100))})
        return base

    def _vehicle(self, now):
        fix = 0 if now < self.no_fix_until else 1
        drop = fix and now < self.gps_drop_until     # GPS "unplugged": fix flag stays 1, data freezes
        if fix and not drop:
            self.last_fix = now
            self.gps_pos = (int(round(self.lat * 1e7)), int(round(self.lon * 1e7)), int(round(self.alt * 100)))
        utc = datetime.now(timezone.utc)
        ms_day = ((utc.hour * 60 + utc.minute) * 60 + utc.second) * 1000 + utc.microsecond // 1000
        gps = {"age_ms": int((now - self.last_fix) * 1000) if drop else random.randint(40, 400),
               "fix": fix, "q": (2 if self.hdop < 1.0 else 1) if fix else 0,
               "sats": self.sats if fix else random.randint(0, 3),
               "hdop": int(round(self.hdop * 100)) if fix else 9999,
               "lat": self.gps_pos[0] if drop else int(round(self.lat * 1e7)),
               "lon": self.gps_pos[1] if drop else int(round(self.lon * 1e7)),
               "alt_cm": self.gps_pos[2] if drop else int(round(self.alt * 100)),
               "spd_cmps": int(round(self.v * 100)) if fix and not drop else 0,
               "crs": int(round(self.crs * 100)),
               "fix_age_ms": int((now - self.last_fix) * 1000) if (drop or not fix) else random.randint(80, 450),
               "utc_ms": ms_day, "date": utc.year * 10000 + utc.month * 100 + utc.day}
        if self.last_fix == self.t0 and not fix:
            gps["fix_age_ms"] = NEVER
        up = int((now - self.t0) * 1000) + 123456
        return {"ok": 1, "role": "STA", "uptime_ms": up, "link_up": 1,
                "rssi": None if random.random() < 0.005 else int(round(self.rssi)),
                "can": {"init": 0, "bus_off": 0, "tec": 0, "rec": 0, "rx": self.step * 7},
                "nodes": [
                    {"id": 0, "online": 1, "age_ms": random.randint(40, 400), "uptime_ms": up - 20000,
                     "caps": 3, "ver": 1, "gps": gps, "imu": self._imu(0, now)},
                    {"id": 2, "online": 1, "age_ms": random.randint(20, 900), "uptime_ms": up - 5000,
                     "caps": 2, "ver": 1, "gps": None, "imu": self._imu(2, now)}]}

    def _ticks(self, now):
        while self.next_tick <= now:
            self.polls += 1
            if random.random() < 0.06:
                self.lost += 1
                self.consec += 1
            else:
                self.replies += 1
                self.consec = 0
                self.step += 1
                self.cache = self._vehicle(now)
                self.cache_t = self.next_tick
                self.rtt = random.randint(14, 45)
            self.next_tick += SIM_POLL_S

    def _bridge_counters(self, now):
        dt = max(0.0, min(now - self.b_last, 5.0))
        self.b_last = now
        # slow mean-reverting wander
        self.b_rate_rx = min(60.0, max(20.0, self.b_rate_rx + random.gauss(0, 2.0) + (40.0 - self.b_rate_rx) * 0.1))
        self.b_rate_tx = min(50.0, max(15.0, self.b_rate_tx + random.gauss(0, 2.0) + (32.0 - self.b_rate_tx) * 0.1))
        if now >= self.b_next_burst:
            self.b_burst_until = now + random.uniform(1.0, 3.0)
            self.b_next_burst = now + random.uniform(15, 40)
        burst = 1.8 if now < self.b_burst_until else 1.0
        self.b_rx += dt * self.b_rate_rx * burst
        self.b_tx += dt * self.b_rate_tx * burst
        self.b_eth += dt * random.uniform(5, 15)
        # radio TX includes the base station's own poll traffic (small requests), so more packets than bridged ones
        txok = dt * (self.b_rate_tx * burst + random.uniform(4, 8))
        self.b_txok += txok
        # vehicle JSON replies are large (rx mean ~300-700 B); tx is mostly small requests/ACK-sized frames
        self.b_rxB += dt * self.b_rate_rx * burst * random.uniform(300, 700)
        self.b_txB += txok * random.uniform(60, 150)
        if random.random() < 0.08:
            self.b_fail += random.randint(1, 4)
        m = 1 << 32
        return {"wlan_rx": int(self.b_rx) % m, "wlan_tx": int(self.b_tx) % m,
                "wlan_tx_ok": int(self.b_txok) % m, "wlan_tx_fail": int(self.b_fail) % m,
                "eth_rx": int(self.b_eth) % m, "wlan_rx_bytes": int(self.b_rxB) % m,
                "wlan_tx_bytes": int(self.b_txB) % m}

    def handle(self, cmd):
        """Return (reply_text_or_None, simulated_latency_s)."""
        with self.lock:
            if random.random() < 0.02:
                return None, 0
            now = time.time()
            lat = 0.003 + random.random() * 0.01
            if cmd == "vehicle":
                self._advance(now)
                self._ticks(now)
                have = self.cache is not None
                out = {"ok": 1, "have": int(have),
                       "age_ms": int((now - self.cache_t) * 1000) if have else 0,
                       "rtt_ms": self.rtt, "polls": self.polls, "replies": self.replies,
                       "lost": self.lost, "consec_lost": self.consec,
                       "vehicle": self.cache}
                return json.dumps(out), lat
            if cmd == "status":
                return json.dumps({
                    "ok": 1, "role": "AP", "ip": "192.168.1.50",
                    "uptime_ms": int((now - self.t0) * 1000) + 500000, "step": 7,
                    "link_up": 1, "sta_state": 0, "rssi": None,
                    "bssid": "0c:bf:74:12:34:56", "ap_stas": 1,
                    "chan": {"op_class": 66, "s1g": 5, "pri_bw": 1, "pri_idx": 0},
                    "rc": [{"bw": 2, "mcs": 4, "sgi": 1, "sent": self.polls * 3, "ok": self.polls * 3 - self.lost}],
                    "bridge": self._bridge_counters(now),
                    "heap_free": 52000 - random.randint(0, 200), "fatal": 0,
                    "poll": {"polls": self.polls, "replies": self.replies, "lost": self.lost,
                             "rtt_last": self.rtt,
                             "age_ms": int((now - self.cache_t) * 1000) if self.cache is not None else None}}), lat
            return json.dumps({"ok": 0, "err": "unknown"}), lat


# ---------------------------------------------------------------- base link

class BaseLink:
    def __init__(self, ip, port, timeout_s, sim=None):
        self.ip, self.port, self.timeout, self.sim = ip, port, timeout_s, sim

    def query(self, cmd):
        """-> (dict or None, rtt_ms or None). Never raises."""
        if cmd not in SAFE_CMDS:
            return None, None
        t0 = time.perf_counter()
        try:
            if self.sim:
                txt, lat = self.sim.handle(cmd)
                if txt is None:
                    time.sleep(self.timeout)
                    return None, None
                time.sleep(lat)
                obj = json.loads(txt)
            else:
                s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                try:
                    s.settimeout(self.timeout)
                    s.connect((self.ip, self.port))
                    s.send(cmd.encode("ascii"))
                    data = s.recv(8192)
                finally:
                    s.close()
                obj = json.loads(data.decode("utf-8", "replace"))
        except Exception:      # OSError, ValueError, anything: never crash a poller
            return None, None
        if not isinstance(obj, dict):
            return None, None
        return obj, (time.perf_counter() - t0) * 1000.0


# ---------------------------------------------------------------- dashboard core

def gps_fields(g):
    """Normalise a vehicle node 'gps' object to engineering units (None if absent)."""
    if not isinstance(g, dict):
        return None
    lat, lon = num(g.get("lat")), num(g.get("lon"))
    alt, spd, crs, hdop = num(g.get("alt_cm")), num(g.get("spd_cmps")), num(g.get("crs")), num(g.get("hdop"))
    return {"fix": 1 if g.get("fix") == 1 else 0,
            "sats": num(g.get("sats")),
            "hdop": None if hdop is None else hdop / 100.0,
            "lat": None if lat is None else lat / 1e7,
            "lon": None if lon is None else lon / 1e7,
            "alt": None if alt is None else alt / 100.0,
            "spd": None if spd is None else spd / 100.0,
            "crs": None if crs is None else crs / 100.0}


def _vec(v, k):
    if isinstance(v, list) and len(v) == 3 and all(num(c) is not None for c in v):
        return [c * k for c in v]
    return None


def imu_fields(i):
    """Normalise a vehicle node 'imu' object to engineering units (None if absent).

    Motion values are only filled in while state == 2 (running)."""
    if not isinstance(i, dict):
        return None
    st = num(i.get("state"))
    f = {"state": None if st is None else int(st), "age_ms": num(i.get("age_ms")),
         "roll": None, "pitch": None, "yaw": None, "acc": None, "lin": None, "gyr": None,
         "am": None, "lpk": None, "rvq": None, "hdg_acc": None}
    if f["state"] != 2:
        return f
    rpy = _vec(i.get("rpy"), 0.01)
    if rpy:
        f["roll"], f["pitch"], f["yaw"] = rpy
    f["acc"], f["lin"], f["gyr"] = _vec(i.get("acc"), 0.01), _vec(i.get("lin"), 0.01), _vec(i.get("gyr"), 0.1)
    if f["acc"]:
        f["am"] = math.sqrt(sum(c * c for c in f["acc"]))
    lpk, rvq, ha = num(i.get("lin_pk")), num(i.get("rv_q")), num(i.get("hdg_acc"))
    f["lpk"] = None if lpk is None else lpk / 100.0
    f["rvq"] = rvq
    f["hdg_acc"] = None if ha is None else ha / 100.0
    return f


def utc_text(g):
    ms, date = num(g.get("utc_ms")), num(g.get("date"))
    if ms is None or ms < 0 or ms >= 86400000:
        return ""
    t = "%02d:%02d:%02d.%03d" % (ms // 3600000, ms // 60000 % 60, ms // 1000 % 60, ms % 1000)
    if date and date > 19000101:
        d = int(date)
        return "%04d-%02d-%02dT%sZ" % (d // 10000, d // 100 % 100, d % 100, t)
    return t


class Dash:
    def __init__(self, args, link):
        self.args, self.link = args, link
        self.hist = deque()
        self.hist_hi = deque()
        self.last_long_t = 0
        self.last_log_t = 0
        self.last_key = None
        self.sse_lock = threading.Lock()
        self.sse_clients = []
        self.sse_last = None      # last event payload (bytes) for new clients
        self.sse_seq = 0
        self.marks = []
        self.hlock = threading.Lock()
        self.stop = threading.Event()
        self.csv_lock = threading.Lock()
        self.csv_f = self.csv_w = None
        self.log_path = None
        # latest data
        self.base_status = None
        self.status_ms = None
        self.tput = None          # latest radio rates {"t","rx","tx","fail","rxb","txb"} (pkts/s, B/s; rxb/txb may be None)
        self._tput_prev = None    # (monotonic s, rx, tx, fail, rxB, txB) of previous status sample (bytes may be None)
        self.bridge = None        # last datagram minus "vehicle"
        self.bridge_rx_ms = None  # PC time of that datagram
        self.veh = None
        self.veh_rx_ms = None     # PC time of last datagram that carried a vehicle object
        self.last_rx_ms = None    # last datagram of any kind from base
        self.cnt = {"vehicle_sent": 0, "vehicle_ok": 0, "status_sent": 0, "status_ok": 0}
        # trails: node -> {"pts": list, "dropped": int}
        self.trails = {}
        self.errs = 0
        if not args.no_log:
            self.log_path = os.path.abspath(args.log or time.strftime("telemetry_%Y%m%d_%H%M%S.csv"))
            new = not os.path.exists(self.log_path) or os.path.getsize(self.log_path) == 0
            self.csv_f = open(self.log_path, "a", newline="", encoding="utf-8")
            self.csv_w = csv.writer(self.csv_f)
            if new:
                self.csv_w.writerow(CSV_COLS)
                self.csv_f.flush()

    # ---- csv
    def write_rows(self, rows):
        if not self.csv_w:
            return
        with self.csv_lock:
            try:
                self.csv_w.writerows(rows)
                self.csv_f.flush()
            except (OSError, ValueError):
                pass

    @staticmethod
    def _iso(t_ms):
        return datetime.fromtimestamp(t_ms / 1000.0).isoformat(timespec="milliseconds")

    def csv_rows(self, t_ms, s, nodes):
        def r(v, d):
            return "" if v is None else round(v, d)
        head = [self._iso(t_ms), t_ms, s["ok"], r(s.get("age"), 0), r(s.get("rtt"), 0),
                "" if s.get("lost") is None else s["lost"], "" if s.get("rssi") is None else s["rssi"]]
        tail = [r(s.get("prx"), 1), r(s.get("ptx"), 1), r(s.get("pfail"), 1), r(s.get("brx"), 0), r(s.get("btx"), 0)]
        if not nodes:
            return [head + [""] * (len(CSV_COLS) - len(head) - len(tail)) + tail]
        rows = []
        for nid, raw, f, im in nodes:
            if f:
                g = [f["fix"], "" if f["sats"] is None else int(f["sats"]),
                     r(f["hdop"], 2), r(f["lat"], 7), r(f["lon"], 7), r(f["alt"], 2),
                     r(f["spd"], 2), r(f["crs"], 2), utc_text(raw)]
            else:
                g = [""] * 9
            if im:
                lin = im["lin"] or [None] * 3
                m = ["" if im["state"] is None else im["state"], r(im["roll"], 2), r(im["pitch"], 2),
                     r(im["yaw"], 2), r(lin[0], 2), r(lin[1], 2), r(lin[2], 2), r(im["lpk"], 2),
                     r(im["gyr"][2] if im["gyr"] else None, 1), "" if im["rvq"] is None else im["rvq"]]
            else:
                m = [""] * 10
            if f:
                ha = gps_acc(raw, self.args.uere)[0]
                acc = [r(ha, 2) if gps_health(raw) != "none" else "", gps_health(raw)]
            else:
                acc = ["", ""]
            rows.append(head + [nid] + g + [""] + m + acc + tail)
        return rows

    # ---- polling
    def poll_vehicle(self):
        t_ms = int(time.time() * 1000)
        obj, _prtt = self.link.query("vehicle")
        self.cnt["vehicle_sent"] += 1
        s = {"t": t_ms, "ok": 0, "have": 0, "age": None, "rtt": None, "lost": None,
             "polls": None, "replies": None, "rssi": None, "gps": [], "imu": [],
             "prx": None, "ptx": None, "pfail": None, "brx": None, "btx": None}
        with self.hlock:
            tp = self.tput
        if tp is not None and t_ms - tp["t"] <= 3000:
            s["prx"], s["ptx"], s["pfail"] = tp["rx"], tp["tx"], tp["fail"]
            s["brx"], s["btx"] = tp.get("rxb"), tp.get("txb")
        gps_nodes = []
        if obj is not None:
            self.cnt["vehicle_ok"] += 1
            s["ok"] = 1
            s["have"] = 1 if obj.get("have") in (1, True) else 0
            s["age"], s["rtt"] = num(obj.get("age_ms")), num(obj.get("rtt_ms"))
            s["lost"], s["polls"] = num(obj.get("lost")), num(obj.get("polls"))
            s["replies"] = num(obj.get("replies"))
            veh = obj.get("vehicle")
            veh = veh if isinstance(veh, dict) else None
            with self.hlock:
                self.last_rx_ms = t_ms
                self.bridge = {k: v for k, v in obj.items() if k != "vehicle"}
                self.bridge_rx_ms = t_ms
                if veh is not None and s["have"]:
                    self.veh, self.veh_rx_ms = veh, t_ms
            if veh is not None and s["have"]:
                s["rssi"] = num(veh.get("rssi"))
                nodes = veh.get("nodes")
                for n in nodes if isinstance(nodes, list) else []:
                    f = gps_fields(dget(n, "gps"))
                    im = imu_fields(dget(n, "imu"))
                    nid = num(dget(n, "id"))
                    if (f is None and im is None) or nid is None:
                        continue
                    nid = int(nid)
                    gps_nodes.append((nid, n.get("gps"), f, im))
                    if f is not None:
                        health = gps_health(n.get("gps"))
                        ha = gps_acc(n.get("gps"), self.args.uere)[0] if health != "none" else None
                        s["gps"].append({"n": nid, "fix": f["fix"], "sats": f["sats"], "lat": f["lat"],
                                         "lon": f["lon"], "alt": f["alt"], "spd": f["spd"],
                                         "hdop": f["hdop"], "h_acc_m": None if ha is None else round(ha, 2),
                                         "fix_health": health})
                        self.add_trail(nid, f, health)
                    if im is not None:
                        s["imu"].append(self.imu_sample(nid, im))
        fresh = False
        if s["ok"] and s["have"]:
            # new base data only when the base's reply counter / vehicle uptime moved (a cache re-read is not news)
            vup = num(dget(self.veh, "uptime_ms"))
            key = (s["replies"], vup)
            fresh = key != self.last_key
            self.last_key = key
        with self.hlock:
            cut = t_ms - HISTORY_SECONDS * 1000
            self.hist_hi.append(s)
            hcut = t_ms - HIST_HI_SECONDS * 1000
            while self.hist_hi and (self.hist_hi[0]["t"] < hcut or len(self.hist_hi) > HIST_HI_CAP):
                self.hist_hi.popleft()
            if not s["ok"] or t_ms - self.last_long_t >= 900.0 / HIST_LONG_HZ:
                self.hist.append(s)
                self.last_long_t = t_ms
            while self.hist and self.hist[0]["t"] < cut:
                self.hist.popleft()
            self.marks = [m for m in self.marks if m["t"] >= cut]
        if self.csv_w and t_ms - self.last_log_t >= 900.0 / self.args.log_hz:
            self.last_log_t = t_ms
            self.write_rows(self.csv_rows(t_ms, s, gps_nodes))
        if fresh:
            self.publish(s)

    # ---- server-sent events
    def publish(self, s):
        """Push one event to every stream client; never blocks (bounded queues, drop oldest)."""
        ev = self.state()
        ev.pop("base_status", None)
        ev.pop("stats", None)
        ev["s"] = s
        with self.sse_lock:
            self.sse_seq += 1
            data = ("id: %d\ndata: %s\n\n" % (self.sse_seq, json.dumps(ev, separators=(",", ":")))).encode()
            self.sse_last = data
            for q in self.sse_clients:
                try:
                    q.put_nowait(data)
                except queue.Full:
                    try:
                        q.get_nowait()
                        q.put_nowait(data)
                    except (queue.Empty, queue.Full):
                        pass

    def sse_add(self):
        """-> (queue, first_event_bytes_or_None), or None when the client cap is reached."""
        with self.sse_lock:
            if len(self.sse_clients) >= MAX_STREAM_CLIENTS:
                return None
            q = queue.Queue(maxsize=STREAM_QUEUE)
            self.sse_clients.append(q)
            return q, self.sse_last

    def sse_remove(self, q):
        with self.sse_lock:
            if q in self.sse_clients:
                self.sse_clients.remove(q)

    @staticmethod
    def imu_sample(nid, im):
        """Compact per-node IMU history entry (deg, m/s^2, deg/s); lx/ly also feed the g-g trail."""
        def q(v):
            return None if v is None else round(v, 3)
        lin = im["lin"] or [None] * 3
        return {"n": nid, "st": im["state"], "roll": q(im["roll"]), "pitch": q(im["pitch"]), "yaw": q(im["yaw"]),
                "lx": q(lin[0]), "ly": q(lin[1]), "lz": q(lin[2]), "lpk": q(im["lpk"]),
                "gz": q(im["gyr"][2]) if im["gyr"] else None, "am": q(im["am"])}

    def add_trail(self, nid, f, health):
        if health != "good" or f["fix"] != 1 or f["lat"] is None or f["lon"] is None:
            return
        if f["lat"] == 0 and f["lon"] == 0:
            return
        p = [round(f["lat"], 7), round(f["lon"], 7)]
        with self.hlock:
            tr = self.trails.setdefault(nid, {"pts": [], "dropped": 0})
            if tr["pts"] and tr["pts"][-1] == p:
                return
            tr["pts"].append(p)
            if len(tr["pts"]) > TRAIL_CAP:
                over = len(tr["pts"]) - TRAIL_CAP
                del tr["pts"][:over]
                tr["dropped"] += over

    def poll_status(self):
        obj, _ = self.link.query("status")
        self.cnt["status_sent"] += 1
        if obj is not None:
            self.cnt["status_ok"] += 1
            now = int(time.time() * 1000)
            with self.hlock:
                self.base_status, self.status_ms, self.last_rx_ms = obj, now, now
            self._update_tput(obj, now)

    def _update_tput(self, obj, now_ms):
        """Radio rates from the base ECU's bridge counters. Packet TX uses wlan_tx_ok (all radio TX) and falls back
        to wlan_tx (bridged-from-Ethernet only) on older firmware. Byte counters are optional: when absent the byte
        rates are None and packet rates are unaffected. A negative delta in ANY counter (reset or uint32 wrap) rebases
        all counters and skips that sample (one gap in the charts, no bogus spike); dt > 5 s is also skipped."""
        br = obj.get("bridge")
        if not isinstance(br, dict):
            return
        txk = "wlan_tx_ok" if num(br.get("wlan_tx_ok")) is not None else "wlan_tx"
        pk = [num(br.get(k)) for k in ("wlan_rx", txk, "wlan_tx_fail")]
        if any(v is None for v in pk):
            return
        by = [num(br.get(k)) for k in ("wlan_rx_bytes", "wlan_tx_bytes")]
        if any(v is None for v in by):
            by = [None, None]
        cur = pk + by
        mono = time.monotonic()
        prev, self._tput_prev = self._tput_prev, (mono, *cur)
        if prev is None:
            return
        dt = mono - prev[0]
        if dt <= 0 or dt > 5:
            return
        deltas = [None if c is None or p is None else c - p for c, p in zip(cur, prev[1:])]
        if any(d is not None and d < 0 for d in deltas):
            return                # counter reset/wrap: rebase only
        rx, tx, fail, rxb, txb = (None if d is None else round(d / dt, 1) for d in deltas)
        with self.hlock:
            self.tput = {"t": now_ms, "rx": rx, "tx": tx, "fail": fail, "rxb": rxb, "txb": txb}

    def _loop(self, fn, period):
        nxt = time.monotonic()
        while not self.stop.is_set():
            try:
                fn()
            except Exception as e:     # never let the poll thread die
                self.errs += 1
                if self.errs <= 5:
                    print("poll error: %r" % (e,), file=sys.stderr)
            nxt += period
            delay = nxt - time.monotonic()
            if delay < 0:
                nxt = time.monotonic()
            else:
                self.stop.wait(delay)

    def start(self):
        ths = [threading.Thread(target=self._loop, args=(self.poll_vehicle, 1.0 / self.args.hz), daemon=True),
               threading.Thread(target=self._loop, args=(self.poll_status, 1.0), daemon=True)]
        for t in ths:
            t.start()
        return ths

    # ---- api
    def state(self):
        now = int(time.time() * 1000)
        with self.hlock:
            bridge = dict(self.bridge) if self.bridge else None
            bridge_rx = self.bridge_rx_ms
            veh, veh_rx = self.veh, self.veh_rx_ms
            last_rx = self.last_rx_ms
            st, st_ms = self.base_status, self.status_ms
            n = len(self.hist)
            recent = []
            for s in reversed(self.hist_hi):
                if s["t"] < now - 60000:
                    break
                if s["polls"] is not None:
                    recent.append(s)
            recent.reverse()
            tl = {str(k): len(v["pts"]) + v["dropped"] for k, v in self.trails.items()}
        rx_age = None if last_rx is None else now - last_rx
        # vehicle age as seen now = age reported by base + time since that datagram arrived
        veh_age = None
        if bridge and bridge.get("have") in (1, True) and num(bridge.get("age_ms")) is not None:
            veh_age = int(bridge["age_ms"] + now - bridge_rx)
        if rx_age is None or rx_age > DOWN_MS:
            link = "down"
        elif veh is None or veh_age is None or veh_age > STALE_MS:
            link = "stale"
        else:
            link = "ok"
        loss_all = loss_60 = None
        if bridge and num(bridge.get("polls")) and num(bridge.get("lost")) is not None:
            loss_all = 100.0 * bridge["lost"] / bridge["polls"]
        if len(recent) >= 2:
            dp = recent[-1]["polls"] - recent[0]["polls"]
            dl = (recent[-1]["lost"] or 0) - (recent[0]["lost"] or 0)
            if dp > 0:
                loss_60 = max(0.0, min(100.0, 100.0 * dl / dp))
        if bridge is not None:
            bridge.update({"age_ms": veh_age if veh_age is not None else bridge.get("age_ms"),
                           "loss_pct": loss_all, "loss_pct_60s": loss_60,
                           "rx_age_ms": None if bridge_rx is None else now - bridge_rx})
        return {"now": now, "link": link, "uere": self.args.uere,
                "pc": {"last_rx_ms": last_rx, "rx_age_ms": rx_age},
                "base_status": None if st is None else dict(st, age_ms=now - st_ms),
                "bridge": bridge,
                "vehicle": self.decorate(veh, veh_age or 0),
                "vehicle_t_ms": None if veh_age is None or veh is None else now - veh_age,
                "poll": dict(self.cnt),
                "stats": {"samples": n, "trail_points": tl, "log": self.log_path,
                          "sim": bool(self.args.sim)}}

    def decorate(self, veh, extra_ms):
        """Copy of the vehicle object with estimated accuracy + fix health added to each node's gps."""
        if not isinstance(veh, dict) or not isinstance(veh.get("nodes"), list):
            return veh
        nodes = []
        for n in veh["nodes"]:
            g = dget(n, "gps")
            if isinstance(g, dict):
                health = gps_health(g, extra_ms)
                h, h95, v = gps_acc(g, self.args.uere) if health != "none" else (None, None, None)
                fa = num(g.get("fix_age_ms"))
                n = dict(n, gps=dict(g, h_acc_m=h, h_acc95_m=h95, v_acc_m=v, fix_health=health,
                                     fix_age_now_ms=None if fa is None or fa == NEVER else fa + extra_ms))
            nodes.append(n)
        return dict(veh, nodes=nodes)

    def history(self, since, hi=False):
        with self.hlock:
            out = [s for s in (self.hist_hi if hi else self.hist) if s["t"] > since]
            marks = list(self.marks)
        return {"now": int(time.time() * 1000), "samples": out[-HISTORY_CAP:], "marks": marks,
                "hz": None if hi else HIST_LONG_HZ}

    def trail(self, node, frm):
        with self.hlock:
            tr = self.trails.get(node) or {"pts": [], "dropped": 0}
            start = max(frm, tr["dropped"])
            pts = tr["pts"][start - tr["dropped"]:]
            total = tr["dropped"] + len(tr["pts"])
            nodes = sorted(self.trails.keys())
        return {"node": node, "nodes": nodes, "start": start, "total": total, "points": pts}

    def add_mark(self, note):
        t_ms = int(time.time() * 1000)
        with self.hlock:
            self.marks.append({"t": t_ms, "note": note})
        row = [self._iso(t_ms), t_ms] + [""] * 15 + [note]
        self.write_rows([row + [""] * (len(CSV_COLS) - len(row))])


# ---------------------------------------------------------------- http

def make_handler(dash):
    class H(BaseHTTPRequestHandler):
        server_version = "telemetry_dash"

        def log_message(self, *a):
            pass

        def _send(self, code, body, ctype="application/json"):
            if not isinstance(body, bytes):
                body = json.dumps(body).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _body(self):
            try:
                n = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                return None
            if n <= 0 or n > 4096:
                return None
            try:
                obj = json.loads(self.rfile.read(n).decode("utf-8"))
            except (ValueError, UnicodeDecodeError):
                return None
            return obj if isinstance(obj, dict) else None

        def _stream(self):
            got = dash.sse_add()
            if got is None:
                return self._send(503, {"ok": False, "err": "too many stream clients"})
            q, first = got
            try:
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-cache, no-store")
                self.send_header("X-Accel-Buffering", "no")
                self.send_header("Connection", "close")
                self.end_headers()
                self.close_connection = True
                self.wfile.write(b"retry: 1000\n\n" + (first or b""))
                self.wfile.flush()
                while not dash.stop.is_set():
                    try:
                        data = q.get(timeout=STREAM_KEEPALIVE_S)
                    except queue.Empty:
                        data = b": keepalive\n\n"
                    self.wfile.write(data)
                    self.wfile.flush()
            except (OSError, ValueError):
                pass                       # client went away
            finally:
                dash.sse_remove(q)

        def do_GET(self):
            u = urlparse(self.path)
            q = parse_qs(u.query)
            try:
                if u.path in ("/", "/index.html"):
                    try:
                        with open(HTML_PATH, "rb") as f:
                            self._send(200, f.read(), "text/html; charset=utf-8")
                    except OSError:
                        self._send(500, b"telemetry_dash.html not found", "text/plain")
                elif u.path == "/api/state":
                    self._send(200, dash.state())
                elif u.path == "/api/history":
                    try:
                        since = int(q.get("since", ["0"])[0])
                    except ValueError:
                        return self._send(400, {"ok": False, "err": "bad since"})
                    self._send(200, dash.history(since, q.get("hi", ["0"])[0] == "1"))
                elif u.path == "/api/stream":
                    self._stream()
                elif u.path == "/api/trail":
                    try:
                        node = int(q.get("node", ["0"])[0])
                        frm = max(0, int(q.get("from", ["0"])[0]))
                    except ValueError:
                        return self._send(400, {"ok": False, "err": "bad node/from"})
                    self._send(200, dash.trail(node, frm))
                else:
                    self._send(404, {"ok": False, "err": "not found"})
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_POST(self):
            u = urlparse(self.path)
            b = self._body()
            if b is None:
                return self._send(400, {"ok": False, "err": "bad json body"})
            if u.path == "/api/mark":
                note = b.get("note", "")
                if not isinstance(note, str):
                    return self._send(400, {"ok": False, "err": "bad note"})
                note = "".join(c for c in note if c.isprintable())[:120].strip()
                dash.add_mark(note or "mark")
                self._send(200, {"ok": True})
            else:
                self._send(404, {"ok": False, "err": "not found"})
    return H


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--base", default="192.168.1.50")
    ap.add_argument("--udp-port", type=int, default=4210)
    ap.add_argument("--http-port", type=int, default=8081)
    ap.add_argument("--bind", default="127.0.0.1")
    ap.add_argument("--hz", type=float, default=10.0,
                    help="vehicle poll rate (base ECU refreshes its cache every BASE_POLL_MS; polling faster "
                         "than that only re-reads the cache, the stream only emits on new data)")
    ap.add_argument("--log-hz", type=float, default=2.0, help="CSV logging rate (marks are always logged)")
    ap.add_argument("--timeout-ms", type=int, default=400)
    ap.add_argument("--log", default=None, help="CSV path (default telemetry_<ts>.csv in cwd)")
    ap.add_argument("--no-log", action="store_true")
    ap.add_argument("--uere", type=float, default=2.5,
                    help="1-sigma user equivalent range error in metres; horizontal accuracy "
                         "estimate = HDOP x UERE (default 2.5)")
    ap.add_argument("--sim", action="store_true", help="fake the base ECU and vehicle")
    args = ap.parse_args()
    if not 0.1 <= args.hz <= 20:
        ap.error("--hz must be 0.1..20")
    if not 0.05 <= args.log_hz <= 20:
        ap.error("--log-hz must be 0.05..20")
    if not 0 < args.uere <= 100:
        ap.error("--uere must be > 0 and <= 100")

    link = BaseLink(args.base, args.udp_port, args.timeout_ms / 1000.0,
                    SimSystem() if args.sim else None)
    dash = Dash(args, link)
    ths = dash.start()
    srv = ThreadingHTTPServer((args.bind, args.http_port), make_handler(dash))
    srv.daemon_threads = True
    shown = "localhost" if args.bind in ("127.0.0.1", "0.0.0.0") else args.bind
    print("Telemetry dashboard: http://%s:%d/%s" % (shown, args.http_port, "  (SIMULATED)" if args.sim else ""))
    print("Log: %s" % (dash.log_path or "disabled"))
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\nstopping")
    finally:
        dash.stop.set()
        srv.server_close()
        for t in ths:
            t.join(timeout=2)
        if dash.csv_f:
            dash.csv_f.close()


if __name__ == "__main__":
    main()
