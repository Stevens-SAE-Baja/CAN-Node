#!/usr/bin/env python3
"""Over-the-air firmware update of the STM32H563 ECUs (vehicle_ecu, base_station): see ecu_platform/Core/Inc/ota.h
for the UDP protocol (port 4211) and the README for the workflow.

  ota.py keygen [--key keys/ota_signing_key.pem] [--pub keys/ota_signing_pub.pem] [--force]
  ota.py sign   <fw.bin> --key K [--target vehicle|base|can_node] [--version V] [-o fw.ota]
  ota.py info   <ip> [--node N]
  ota.py push   <ip> <fw.ota | fw.bin --key K> [--target ..] [--window 6] [--no-commit] [--no-confirm] [--node N]
  ota.py confirm <ip>
  ota.py abort  <ip> [--node N]

--node N (0..15) addresses CAN node N through the vehicle ECU (UDP target 1 + N): the ECU relays the update over CAN.
The image must be signed `--target can_node` (manifest format 2 carries the image CRC-32 the node needs).

Needs only the stdlib, plus `cryptography` for keygen / sign (a signed .ota can be pushed without it).
Datagrams: 8-byte header (op, target, session, seq) + payload, little endian; request/reply, retried on timeout.
"""
import argparse
import hashlib
import os
import select
import socket
import struct
import subprocess
import sys
import time
import zlib

OTA_PORT = 4211
MANIFEST_MAGIC = 0x4D41544F
MANIFEST_LEN = 144
BODY_LEN = 80
MAX_WRITE = 1024
UNIT = 256
SLOT_SIZE = 816 * 1024
TARGETS = {"vehicle": 1, "base": 2, "can_node": 3, "can": 3}
NODE_IMAGE_MIN, NODE_IMAGE_MAX = 64, 65536
T_NODE = 3
TARGET_NAMES = {1: "VEHICLE_ECU", 2: "BASE_STATION", 3: "CAN_NODE"}
FWINFO_MAGIC = b"ECUFWINF"

OP_INFO, OP_BEGIN, OP_WRITE, OP_STATUS, OP_VERIFY, OP_COMMIT, OP_CONFIRM, OP_ABORT = range(1, 9)
ST = {0: "OK", 1: "QUEUED", 2: "BUSY", 3: "BAD_REQUEST", 4: "BAD_STATE", 5: "BAD_SESSION", 6: "NOT_SUPPORTED",
      7: "BAD_MANIFEST", 8: "WRONG_TARGET", 9: "TOO_BIG", 10: "DATA_MISMATCH", 11: "BAD_RANGE", 12: "RESEND"}
ST_OK, ST_QUEUED, ST_BUSY, ST_RESEND = 0, 1, 2, 12
STATES = {0: "IDLE", 1: "ERASING", 2: "READY", 3: "VERIFYING", 4: "VERIFIED", 5: "COMMITTING", 6: "ERROR", 7: "DONE"}
S_IDLE, S_ERASING, S_READY, S_VERIFYING, S_VERIFIED, S_COMMITTING, S_ERROR, S_DONE = range(8)
ERRORS = {0: "none", 1: "signature invalid", 2: "firmware built without a public key", 3: "not executing from bank 1 window",
          4: "erase bank-select self-test failed", 5: "flash erase failed", 6: "erased range not blank",
          7: "flash program failed", 8: "read-back mismatch", 9: "SHA-256 of flash != manifest hash",
          10: "implausible vector table", 11: "mbedTLS failure (retry VERIFY)", 12: "option byte write failed",
          13: "node not on the CAN bus / not answering", 14: "node is in TRIAL boot state (it confirms itself 10 s after "
          "booting; retry then)", 15: "node refused BEGIN", 16: "node stopped answering / kept failing the block CRC",
          17: "node lost the session or is out of sync (start again)", 18: "node flash erase / program failure",
          19: "node rejected COMMIT", 20: "node did not come back running the new image", 21: "CRC-32 of the relayed "
          "image != manifest", 22: "CAN transmit stuck (bus off / no node acknowledging)"}
BOOT = {0: "CONFIRMED", 1: "TRIAL", 2: "ROLLED_BACK"}
NODE_ST = {0: "OK", 1: "BAD_STATE", 2: "BAD_ARG", 3: "ERASE_FAIL", 4: "PROG_FAIL", 5: "CRC_FAIL", 6: "IMAGE_INVALID",
           7: "BUSY", 8: "BAD_OP"}
AGE_NEVER = 0xFFFFFFFF


class OtaError(Exception):
    pass


# ---------------------------------------------------------------- manifest / keys

def find_fwinfo(image):
    """(target, version) from the struct ota_fwinfo the firmware embeds, or None."""
    i = image.find(FWINFO_MAGIC)
    while i >= 0:
        if i + 48 <= len(image):
            fmt, target = struct.unpack_from("<II", image, i + 8)
            if fmt == 1 and target in TARGET_NAMES:
                ver = image[i + 16:i + 48].split(b"\0")[0].decode("ascii", "replace")
                return target, ver
        i = image.find(FWINFO_MAGIC, i + 1)
    return None


def git_describe():
    here = os.path.dirname(os.path.abspath(__file__))
    try:
        d = subprocess.run(["git", "-C", here, "describe", "--always", "--dirty"], capture_output=True, text=True,
                           check=True).stdout.strip()
    except Exception:
        d = "nogit"
    return "%s %s" % (d[:17], time.strftime("%Y%m%d-%H%M", time.gmtime()))


def build_manifest(image, target, version, key_path):
    """Manifest format 1 (ECU images, flags 0) or format 2 (CAN node images, flags = zlib CRC-32 of the image)."""
    from cryptography.hazmat.primitives import hashes, serialization
    from cryptography.hazmat.primitives.asymmetric import ec
    from cryptography.hazmat.primitives.asymmetric.utils import decode_dss_signature
    vb = version.encode("ascii")
    if len(vb) > 31:
        raise OtaError("version longer than 31 characters: %r" % version)
    if target == T_NODE:
        if not NODE_IMAGE_MIN <= len(image) <= NODE_IMAGE_MAX:
            raise OtaError("CAN node image size %d outside %d..%d" % (len(image), NODE_IMAGE_MIN, NODE_IMAGE_MAX))
        fmt, flags = 2, zlib.crc32(image) & 0xFFFFFFFF
    else:
        if not image or len(image) > SLOT_SIZE:
            raise OtaError("image size %d outside 1..%d" % (len(image), SLOT_SIZE))
        fmt, flags = 1, 0
    body = struct.pack("<IHHII", MANIFEST_MAGIC, fmt, target, len(image), flags) + hashlib.sha256(image).digest() + \
        vb.ljust(32, b"\0")
    assert len(body) == BODY_LEN
    with open(key_path, "rb") as f:
        key = serialization.load_pem_private_key(f.read(), password=None)
    r, s = decode_dss_signature(key.sign(body, ec.ECDSA(hashes.SHA256())))
    return body + r.to_bytes(32, "big") + s.to_bytes(32, "big")


def parse_manifest(m):
    magic, fmt, target, size, flags = struct.unpack_from("<IHHII", m, 0)
    if magic != MANIFEST_MAGIC or fmt not in (1, 2) or len(m) != MANIFEST_LEN or (fmt == 2) != (target == T_NODE):
        raise OtaError("not a valid manifest")
    return {"target": target, "size": size, "sha256": m[16:48], "version": m[48:80].split(b"\0")[0].decode(),
            "crc": flags if fmt == 2 else None}


def sign_image(binpath, key, target_name, version, force_version=False):
    image = open(binpath, "rb").read()
    info = find_fwinfo(image)
    target = TARGETS[target_name] if target_name else None
    if info:
        if target is not None and target != info[0]:
            raise OtaError("--target %s but the image is built for %s" % (target_name, TARGET_NAMES[info[0]]))
        target = info[0]
        if version and version != info[1] and not force_version:
            raise OtaError("--version %r differs from the version embedded in the image (%r); the board's rollback "
                           "guard keys on the embedded one (use --force-version to override)" % (version, info[1]))
        version = version or info[1]
    else:
        if target is None:
            raise OtaError("no ECUFWINF block in the image: give --target")
        version = version or git_describe()
        if target != T_NODE:                               # the CAN node image carries no version block
            print("warning: image has no embedded version block; manifest version %r" % version, file=sys.stderr)
    return build_manifest(image, target, version, key) + image


def load_ota(path, key=None, target=None, version=None):
    data = open(path, "rb").read()
    if path.endswith(".bin"):
        if not key:
            raise OtaError("a .bin needs --key (or sign it first)")
        data = sign_image(path, key, target, version)
    return data[:MANIFEST_LEN], data[MANIFEST_LEN:]


# ---------------------------------------------------------------- transport

class Link:
    def __init__(self, ip, port=OTA_PORT, timeout=1.0, retries=6, target=0):
        self.addr = (ip, port)
        self.timeout, self.retries, self.target = timeout, retries, target
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("", 0))
        self.seq = int.from_bytes(os.urandom(3), "little")
        self.session = 0

    def _hdr(self, op, session, seq):
        return struct.pack("<BBHI", op, self.target, session, seq)

    def next_seq(self):
        self.seq = (self.seq + 1) & 0xFFFFFFFF
        return self.seq

    def send(self, op, payload=b"", session=None, seq=None):
        seq = self.next_seq() if seq is None else seq
        self.sock.sendto(self._hdr(op, self.session if session is None else session, seq) + payload, self.addr)
        return seq

    @staticmethod
    def parse(data):
        if len(data) < 8:
            return None
        op, status, session, seq = struct.unpack_from("<BBHI", data, 0)
        return op & 0x7F, status, session, seq, data[8:]

    def call(self, op, payload=b"", session=None, retries=None, timeout=None):
        """One request with retries; returns (status, session, payload)."""
        timeout = self.timeout if timeout is None else timeout
        for _ in range(retries or self.retries):
            seq = self.send(op, payload, session)
            end = time.time() + timeout
            while True:
                left = end - time.time()
                if left <= 0:
                    break
                r, _, _ = select.select([self.sock], [], [], left)
                if not r:
                    break
                rep = self.parse(self.sock.recv(2048))
                if rep and rep[3] == seq and rep[0] == op:
                    return rep[1], rep[2], rep[4]
        raise OtaError("no reply from %s:%d to op %d" % (self.addr[0], self.addr[1], op))


def decode_block(p):
    state, err, qfree, boot, contig, done, size = struct.unpack_from("<BBBBIII", p, 0)
    return {"state": state, "error": err, "queue_free": qfree, "boot": boot, "contig": contig, "done": done, "size": size}


def decode_info(p):
    (proto, target, boot, trial, swap, state, bksel, flags, slot, maxw, uptime, remain) = struct.unpack_from(
        "<8BIIII", p, 0)
    return {"proto": proto, "target": target, "boot": boot, "trial": trial, "swap": swap, "state": state,
            "bksel": bksel, "key": bool(flags & 1), "swap_failed": bool(flags & 2), "slot": slot, "max_write": maxw, "uptime_ms": uptime,
            "trial_remaining_ms": remain, "version": p[24:56].split(b"\0")[0].decode("ascii", "replace")}


def decode_node_info(p):
    (proto, target, boot, trial, swap, state, nproto, flags, maxi, maxw, uptime, err, nst, _r, crc, size, qage,
     bage) = struct.unpack_from("<8BIIIBBHIIII", p, 0)
    return {"proto": proto, "target": target, "boot": boot, "trial": trial, "swap": swap, "state": state,
            "node_proto": nproto, "key": bool(flags & 1), "valid": bool(flags & 2), "online": bool(flags & 4),
            "session": bool(flags & 8), "max_image": maxi, "max_write": maxw, "uptime_ms": uptime, "error": err,
            "node_status": nst, "crc": crc, "size": size, "query_age_ms": qage, "bus_age_ms": bage}


def get_info(link):
    st, _, p = link.call(OP_INFO, session=0)
    if st != ST_OK:
        raise OtaError("INFO: %s" % ("not supported (this ECU cannot relay to CAN nodes)" if st == 6 else ST.get(st, st)))
    if link.target:
        return decode_node_info(p)
    return decode_info(p)


def get_node_info(link, max_age_ms=2500, wait=8.0):
    """INFO of a node, waiting until the ECU's cached QUERY data is fresh (the ECU refreshes it in the background)."""
    end = time.time() + wait
    while True:
        i = get_info(link)
        if i["valid"] and i["query_age_ms"] <= max_age_ms:
            return i
        if time.time() >= end:
            if not i["valid"]:
                raise OtaError("node %d does not answer (on the bus: %s)" % (link.target - 1, "yes" if i["online"] else "no"))
            return i
        time.sleep(0.3)


def print_node_info(i, node):
    print("target       CAN_NODE %d" % node)
    print("on the bus   %s (last frame %s ago, uptime %.1f s)" % ("yes" if i["online"] else "NO",
          "never" if i["bus_age_ms"] == AGE_NEVER else "%.1f s" % (i["bus_age_ms"] / 1000.0), i["uptime_ms"] / 1000.0))
    if not i["valid"]:
        print("node data    not answered yet")
        return
    print("image        crc32 %08x, %d bytes" % (i["crc"], i["size"]))
    print("boot state   %s (trial count %d)" % (BOOT.get(i["boot"], i["boot"]), i["trial"]))
    print("swap bit     %d" % i["swap"])
    print("session      %s" % ("open on the node" if i["session"] else "none"))
    print("relay state  %s%s" % (STATES.get(i["state"], i["state"]),
          " (error: %s)" % ERRORS.get(i["error"], i["error"]) if i["error"] else ""))
    print("ECU key      %s" % ("present" if i["key"] else "MISSING (firmware built without ECU_OTA_PUBKEY)"))
    print("query age    %.1f s" % (i["query_age_ms"] / 1000.0))


def print_info(i, node=None):
    if node is not None:
        return print_node_info(i, node)
    print("target       %s" % TARGET_NAMES.get(i["target"], i["target"]))
    print("version      %s" % i["version"])
    print("boot state   %s (trial count %d%s)" % (BOOT.get(i["boot"], i["boot"]), i["trial"],
          ", %.0f s left to CONFIRM" % (i["trial_remaining_ms"] / 1000.0) if i["boot"] == 1 else ""))
    print("swap bit     %d" % i["swap"])
    print("ota state    %s" % STATES.get(i["state"], i["state"]))
    print("bksel mode   %s" % {0: "not tested yet", 1: "physical", 2: "logical"}.get(i["bksel"], i["bksel"]))
    print("public key   %s" % ("present" if i["key"] else "MISSING (firmware built without ECU_OTA_PUBKEY)"))
    print("uptime       %.1f s" % (i["uptime_ms"] / 1000.0))


def status(link, session=0):
    st, sess, p = link.call(OP_STATUS, session=session)
    if st == 5:
        raise OtaError("no such session on the board")
    return decode_block(p), sess


# ---------------------------------------------------------------- push

def wait_state(link, session, want, what, timeout=120.0, poll=0.3):
    end = time.time() + timeout
    while time.time() < end:
        b, _ = status(link, session)
        if b["state"] == S_ERROR:
            raise OtaError("%s failed: %s" % (what, ERRORS.get(b["error"], b["error"])))
        if b["state"] in want:
            return b
        time.sleep(poll)
    raise OtaError("%s: timed out" % what)


def begin(link, manifest):
    for _ in range(40):
        st, sess, p = link.call(OP_BEGIN, manifest, session=0)
        if st == ST_BUSY:
            time.sleep(0.3)
            continue
        if st != ST_OK:
            raise OtaError("BEGIN refused: %s%s" % (ST.get(st, st),
                           " (running image is in TRIAL: `ota.py confirm` first)" if st == 4 and not link.target else
                           " (another OTA session is open: `ota.py abort`)" if st == 4 else ""))
        link.session = sess
        return decode_block(p)
    raise OtaError("BEGIN: board busy")


def send_chunks(link, image, todo, window, log, stall=20.0):
    """Sliding window over chunk offsets in `todo` (a set); returns the offsets the board QUEUED / already had."""
    pending = {}                                   # seq -> (offset, sent_at)
    tries = {}
    queue = sorted(todo)
    done = set()
    last_progress = time.time()
    retry_at = {}
    t0, sent_bytes = time.time(), 0
    while queue or pending:
        now = time.time()
        while queue and len(pending) < window:
            off = queue[0]
            if retry_at.get(off, 0) > now:
                break
            queue.pop(0)
            seq = link.send(OP_WRITE, struct.pack("<I", off) + image[off:off + MAX_WRITE])
            pending[seq] = (off, now)
        rlist, _, _ = select.select([link.sock], [], [], 0.05)
        if rlist:
            rep = link.parse(link.sock.recv(2048))
            if rep and rep[0] == OP_WRITE and rep[3] in pending:
                off, _ = pending.pop(rep[3])
                last_progress = time.time()
                if rep[1] in (ST_OK, ST_QUEUED):
                    done.add(off)
                    sent_bytes += min(MAX_WRITE, len(image) - off)
                    log("\r  %5.1f%%  %5.1f kB/s " % (min(100.0, 100.0 * len(done) * MAX_WRITE / len(image)),
                                                     sent_bytes / 1024.0 / max(time.time() - t0, 1e-3)))
                elif rep[1] in (ST_BUSY, ST_RESEND):   # RESEND (CAN node): an earlier datagram was lost, it is re-sent on timeout
                    queue.insert(0, off)
                    retry_at[off] = time.time() + (0.03 if rep[1] == ST_BUSY else 0.1)
                else:
                    if link.target and rep[1] == 4 and len(rep[4]) >= 16:      # node session failed: say why
                        raise OtaError("relay failed: %s" % node_err(decode_block(rep[4])))
                    raise OtaError("WRITE at %d: %s" % (off, ST.get(rep[1], rep[1])))
        now = time.time()
        for seq in [s for s, (_, t) in pending.items() if now - t > link.timeout]:
            off, _ = pending.pop(seq)
            tries[off] = tries.get(off, 0) + 1
            if tries[off] >= 12:
                raise OtaError("WRITE at %d: no reply after %d tries" % (off, tries[off]))
            queue.append(off)
            queue.sort()
        if time.time() - last_progress > stall:
            raise OtaError("no progress for %.0f s" % stall)
    log("\n")
    return done



def node_err(b):
    """Text for an ERROR status block of a node session."""
    txt = ERRORS.get(b["error"], b["error"])
    if b["boot"]:                                           # byte 3 of a node status block: the node's last CAN status
        txt += " (node status %s)" % NODE_ST.get(b["boot"], b["boot"])
    return txt


def wait_node_state(link, session, want, what, timeout=60.0, poll=0.2):
    end = time.time() + timeout
    while time.time() < end:
        b, _ = status(link, session)
        if b["state"] == S_ERROR:
            raise OtaError("%s failed: %s" % (what, node_err(b)))
        if b["state"] in want:
            return b
        time.sleep(poll)
    raise OtaError("%s: timed out" % what)


def push_node(link, manifest, image, commit=True, window=3, log=lambda s: None, settle_wait=90.0):
    """Update a CAN node through the vehicle ECU (link.target = 1 + node). The ECU only takes contiguous WRITEs
    (RESEND otherwise) and has 3 write slots, so the window is capped at 3."""
    m = parse_manifest(manifest)
    node = link.target - 1
    if m["target"] != T_NODE:
        raise OtaError("image is for %s, not for a CAN node" % TARGET_NAMES.get(m["target"]))
    info = get_node_info(link)
    if info["target"] != T_NODE:
        raise OtaError("the ECU did not answer as a node relay (target %d)" % info["target"])
    if not info["key"]:
        raise OtaError("the vehicle ECU's firmware has no public key: it cannot verify a node image")
    if not info["online"]:
        raise OtaError("node %d is not on the CAN bus" % node)
    if info["boot"] == 1:
        raise OtaError("node %d is in TRIAL: it confirms itself 10 s after booting, retry then" % node)
    log("node %d runs crc32 %08x (%d bytes), pushing %s (crc32 %08x, %d bytes)\n" %
        (node, info["crc"], info["size"], m["version"], m["crc"], m["size"]))
    chunks = list(range(0, len(image), MAX_WRITE))
    window = max(1, min(window, 3))
    session, done = None, set()
    for attempt in range(6):
        try:
            b = begin(link, manifest)
            if session != link.session:
                session, done = link.session, set()
            log("session %04x, state %s\n" % (session, STATES[b["state"]]))
            wait_node_state(link, session, (S_READY, S_VERIFYING, S_VERIFIED), "node BEGIN (erase)", timeout=30.0)
            b, _ = status(link, session)
            if b["state"] == S_READY:
                done |= {o for o in chunks if min(o + MAX_WRITE, len(image)) <= b["contig"]}
                while True:
                    todo = set(chunks) - done
                    if todo:
                        done |= send_chunks(link, image, todo, window, log)
                    b, _ = status(link, session)
                    if b["state"] == S_ERROR:
                        raise OtaError("relay failed: %s" % node_err(b))
                    if b["done"] >= len(image):
                        break
                    if not todo and b["contig"] < len(image):      # the ECU lost chunks we think it has: resend from contig
                        done -= {o for o in chunks if o + MAX_WRITE > b["contig"]}
                    time.sleep(0.05)
                st, _, _ = link.call(OP_VERIFY, session=session)
                if st != ST_OK:
                    raise OtaError("VERIFY refused: %s" % ST.get(st, st))
            log("verifying on the ECU (SHA-256, CRC-32, signature)...\n")
            wait_node_state(link, session, (S_VERIFIED,), "verify", timeout=30.0)
            break
        except OtaError as e:
            if "no reply" in str(e) or "no progress" in str(e):
                log("\nlink problem (%s), reconnecting\n" % e)
                time.sleep(2)
                continue
            raise
    else:
        raise OtaError("giving up after repeated link failures")
    if not commit:
        log("verified; not committing (--no-commit); `ota.py abort` drops the session\n")
        return
    st, _, _ = link.call(OP_COMMIT, session=session)
    if st != ST_OK:
        raise OtaError("COMMIT refused: %s" % ST.get(st, st))
    log("committed, waiting for node %d to reboot into the new image...\n" % node)
    wait_node_state(link, session, (S_DONE,), "commit", timeout=45.0, poll=0.5)
    log("node runs the new image, waiting for it to confirm itself (about 10 s after boot)...\n")
    end = time.time() + settle_wait
    last = None
    while time.time() < end:
        try:
            i = get_node_info(link, max_age_ms=2500, wait=5.0)
        except OtaError:
            time.sleep(0.5)
            continue
        cur = (i["crc"], i["boot"])
        if cur != last:
            log("  node: crc32 %08x, boot state %s\n" % (i["crc"], BOOT.get(i["boot"], i["boot"])))
            last = cur
        if i["crc"] == m["crc"] and i["boot"] == 0:
            log("node %d confirmed the new image\n" % node)
            return
        if i["boot"] == 2:
            raise OtaError("node %d rolled back to its previous image" % node)
        time.sleep(1.0)
    raise OtaError("node %d did not confirm the new image within %.0f s" % (node, settle_wait))


def push(link, manifest, image, commit=True, confirm=True, window=6, log=lambda s: None, reconnect_wait=90.0):
    if link.target:
        return push_node(link, manifest, image, commit, window, log)
    m = parse_manifest(manifest)
    if m["target"] == T_NODE:
        raise OtaError("a CAN node image needs --node N (the vehicle ECU relays it)")
    info = get_info(link)
    if info["target"] != m["target"]:
        raise OtaError("image is for %s, the board is %s" % (TARGET_NAMES.get(m["target"]), TARGET_NAMES.get(info["target"])))
    if not info["key"]:
        raise OtaError("the board's firmware has no public key: it can only be updated by probe")
    if info["boot"] == 1:
        raise OtaError("the board is in TRIAL (%s): `ota.py confirm` or wait for the rollback first" % info["version"])
    log("board runs %s, pushing %s (%d bytes)\n" % (info["version"], m["version"], m["size"]))
    chunks = list(range(0, len(image), MAX_WRITE))
    session = None
    done = set()
    for attempt in range(6):
        try:
            b = begin(link, manifest)
            if session != link.session:                    # new session (first time, or the board lost it): start over
                session, done = link.session, set()
            log("session %04x, state %s\n" % (session, STATES[b["state"]]))
            wait_state(link, session, (S_READY, S_VERIFYING, S_VERIFIED), "erase")
            b, _ = status(link, session)
            if b["state"] == S_READY:
                done |= {o for o in chunks if min(o + MAX_WRITE, len(image)) <= b["contig"]}
                while True:
                    todo = set(chunks) - done
                    if not todo:
                        b, _ = status(link, session)
                        if b["done"] >= len(image):
                            break
                        # queued chunks still being programmed; if the queue is idle, something was lost: resend from contig
                        if b["queue_free"] == 4 and b["done"] < len(image):
                            todo = {o for o in chunks if o + MAX_WRITE > b["contig"]}
                            done -= todo
                        else:
                            time.sleep(0.1)
                            continue
                    done |= send_chunks(link, image, todo, window, log)
                st, _, p = link.call(OP_VERIFY, session=session)
                if st not in (ST_OK,):
                    raise OtaError("VERIFY refused: %s" % ST.get(st, st))
            log("verifying (SHA-256 + signature)...\n")
            wait_state(link, session, (S_VERIFIED,), "verify", timeout=180.0)
            break
        except OtaError as e:
            if "no reply" in str(e) or "no progress" in str(e):
                log("\nlink problem (%s), reconnecting\n" % e)
                time.sleep(2)
                continue
            raise
    else:
        raise OtaError("giving up after repeated link failures")
    if not commit:
        log("verified; not committing (--no-commit)\n")
        return
    st, _, _ = link.call(OP_COMMIT, session=session)
    if st != ST_OK:
        raise OtaError("COMMIT refused: %s" % ST.get(st, st))
    log("committed, waiting for the board to restart...\n")
    t_commit = time.time()
    time.sleep(1.5)
    end = time.time() + reconnect_wait
    new = None
    while time.time() < end:
        try:
            new = decode_info(link.call(OP_INFO, session=0, retries=1, timeout=1.0)[2])
            if new["uptime_ms"] < 60000 and (new["version"] == m["version"] or new["boot"] == 1 or
                                             (new["version"] == info["version"] and new["swap"] == info["swap"] and
                                              new["uptime_ms"] / 1000.0 < time.time() - t_commit + 1.0)):
                break
        except OtaError:
            pass
        new = None
        time.sleep(0.5)
    if new is None:
        raise OtaError("the board did not come back within %.0f s (it will roll back by itself)" % reconnect_wait)
    log("board is up: %s, boot state %s\n" % (new["version"], BOOT[new["boot"]]))
    if new["version"] == info["version"] and new["version"] != m["version"] and new["swap"] == info["swap"]:
        raise OtaError("board restarted on the old image: bank swap did not happen (it stays on the old firmware)%s" %
                       (" [board reports the swap launch failed]" if new.get("swap_failed") else ""))
    if new["version"] != m["version"]:
        raise OtaError("board runs %r, expected %r: not confirming" % (new["version"], m["version"]))
    if confirm:
        st, _, p = link.call(OP_CONFIRM, session=0)
        if st != ST_OK or p[0] != 0:
            raise OtaError("CONFIRM failed")
        log("confirmed\n")
    else:
        log("left in TRIAL: `ota.py confirm %s` within %.0f s, or it rolls back\n" % (link.addr[0], new["trial_remaining_ms"] / 1000.0))


# ---------------------------------------------------------------- commands

def cmd_keygen(a):
    from cryptography.hazmat.primitives import serialization
    from cryptography.hazmat.primitives.asymmetric import ec
    for p in (a.key, a.pub):
        if os.path.exists(p) and not a.force:
            raise OtaError("%s exists (use --force to overwrite)" % p)
        os.makedirs(os.path.dirname(os.path.abspath(p)), exist_ok=True)
    k = ec.generate_private_key(ec.SECP256R1())
    fd = os.open(a.key, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, "wb") as f:
        f.write(k.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8,
                                serialization.NoEncryption()))
    with open(a.pub, "wb") as f:
        f.write(k.public_key().public_bytes(serialization.Encoding.PEM, serialization.PublicFormat.SubjectPublicKeyInfo))
    print("private key %s (keep it secret, never commit it)\npublic key  %s (embedded by -DECU_OTA_PUBKEY)" % (a.key, a.pub))


def cmd_sign(a):
    out = a.output or os.path.splitext(a.firmware)[0] + ".ota"
    data = sign_image(a.firmware, a.key, a.target, a.version, a.force_version)
    open(out, "wb").write(data)
    m = parse_manifest(data[:MANIFEST_LEN])
    print("%s: %s, %d bytes, version %s, sha256 %s%s" % (out, TARGET_NAMES[m["target"]], m["size"], m["version"],
                                                           m["sha256"].hex()[:16],
                                                           ", crc32 %08x" % m["crc"] if m["crc"] is not None else ""))


def link_for(a):
    node = getattr(a, "node", None)
    if node is not None and not 0 <= node <= 15:
        raise OtaError("--node must be 0..15")
    return Link(a.ip, a.port, a.timeout, target=0 if node is None else 1 + node)


def cmd_info(a):
    link = link_for(a)
    if link.target:
        print_info(get_node_info(link), a.node)
    else:
        print_info(get_info(link))


def cmd_push(a):
    manifest, image = load_ota(a.file, a.key, a.target, a.version)
    link = link_for(a)
    if link.target == 0 and parse_manifest(manifest)["target"] == T_NODE:
        raise OtaError("a CAN node image needs --node N (the vehicle ECU relays it)")
    if link.target and parse_manifest(manifest)["target"] != T_NODE:
        raise OtaError("--node is for CAN node images (sign with --target can_node)")
    push(link, manifest, image, not a.no_commit, not a.no_confirm, a.window, lambda s: (sys.stdout.write(s), sys.stdout.flush()))


def cmd_confirm(a):
    link = link_for(a)
    if link.target:
        raise OtaError("CAN nodes confirm themselves 10 s after booting; nothing to do")
    st, _, p = link.call(OP_CONFIRM, session=0)
    print("boot state %s, trial count %d" % (BOOT.get(p[0], p[0]), p[1]) if st == ST_OK else ST.get(st, st))


def cmd_abort(a):
    link = link_for(a)
    st, _, p = link.call(OP_ABORT, session=0)
    print("abort: %s" % ST.get(st, st))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)

    def net(p):
        p.add_argument("ip")
        p.add_argument("--port", type=int, default=OTA_PORT)
        p.add_argument("--timeout", type=float, default=1.0, help="per-request timeout, s (default 1.0)")
        p.add_argument("--node", type=int, help="CAN node id 0..15 (through the vehicle ECU)")

    p = sub.add_parser("keygen")
    p.add_argument("--key", default="keys/ota_signing_key.pem")
    p.add_argument("--pub", default="keys/ota_signing_pub.pem")
    p.add_argument("--force", action="store_true")
    p.set_defaults(fn=cmd_keygen)
    p = sub.add_parser("sign")
    p.add_argument("firmware")
    p.add_argument("--key", required=True)
    p.add_argument("--target", choices=sorted(TARGETS))
    p.add_argument("--version")
    p.add_argument("--force-version", action="store_true")
    p.add_argument("-o", "--output")
    p.set_defaults(fn=cmd_sign)
    p = sub.add_parser("info")
    net(p)
    p.set_defaults(fn=cmd_info)
    p = sub.add_parser("push")
    net(p)
    p.add_argument("file")
    p.add_argument("--key")
    p.add_argument("--target", choices=sorted(TARGETS))
    p.add_argument("--version")
    p.add_argument("--window", type=int, default=6, help="writes in flight (default 6; at most 3 for CAN nodes)")
    p.add_argument("--no-commit", action="store_true", help="stop after VERIFY")
    p.add_argument("--no-confirm", action="store_true", help="do not CONFIRM after the restart")
    p.set_defaults(fn=cmd_push)
    p = sub.add_parser("confirm")
    net(p)
    p.set_defaults(fn=cmd_confirm)
    p = sub.add_parser("abort")
    net(p)
    p.set_defaults(fn=cmd_abort)
    a = ap.parse_args()
    try:
        a.fn(a)
    except OtaError as e:
        print("error: %s" % e, file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
