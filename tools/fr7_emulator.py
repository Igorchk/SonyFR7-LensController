#!/usr/bin/env python3
"""Sony ILME-FR7 camera emulator: plays the VISCA master toward a lens controller.

Connect a USB-to-RS232 adapter (true +/-V levels, 38400 8N1) to OUR controller's
RJ-45 jack (see tools/README.md for the wiring). NEVER connect this emulator to
the real FR7: the camera is already a master, and two masters would fight.

It replays the DG section 7 sequences and checks every reply against the
sony-fr7-lens-controller skill. It also measures each reply against the
10 ms deadline, measured from the end of our packet to the first reply byte.

Examples
    # desktop self-test against the simulator (no hardware)
    python tools/lens_sim.py --pty                       # prints /dev/ttysNNN
    python tools/fr7_emulator.py --port /dev/ttysNNN --scenario full

    # real controller on a USB-RS232 adapter
    python tools/fr7_emulator.py --port /dev/tty.usbserial-XXXX --scenario startup init
    python tools/fr7_emulator.py --port ... --scenario full --log docs/captures/emu.jsonl

    # measure the adapter's own USB latency (jumper DB9 pin 2 to pin 3 first)
    python tools/fr7_emulator.py --port ... --calibrate-loopback

Scenarios (run in the order given):
    startup      DG 7.1.1/7.1.2: poll STATUS until the controller answers; Network Change
    interface    Address Set, IF_Clear (bcast + addressed), CAM_VersionInq
    init         DG 7.1.1/7.1.4: INITIALIZE handshake, ends at Wide, then camera DIRECT
    standby      DG 7.1.3: controller must still be initialized; DIRECT only
    speed        DG 7.2.1: standard / variable p0-7 / high-res speed zoom + stops
    direct       DG 7.3.1: DIRECT and DIRECT-HRS to several targets
    preset_off   DG 7.3.2: preset recall, Zoom Sync OFF (DIRECT-HRS and DIRECT)
    preset_on    DG 7.4.2: preset recall, Zoom Sync ON (DIRECT-MOVE-TIME, arrival time)
    cancel       DG 7.4.3: Cancel of absolute position control; Cancel on an idle socket
    overtake     DG 7.5.2.1/7.5.2.2: DIRECT over DIRECT, DIRECT over speed zoom
    exclusivity  DG 4.7 matrix spot checks (41 Not Executable cases)
    settings     OPERATION MODE / REVERSE / INDICATION / ADJUSTMENT + inquiries
    errors       syntax / length errors, foreign header, ERROR CODE inquiry
    poll         steady polling loop (STATUS + ZOOM POSITION) for --duration seconds
    full         all of the above except standby, in a sensible order
"""

from __future__ import annotations

import argparse
import json
import queue
import statistics
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from visca import codec as V  # noqa: E402

BYTE_TIME_MS = 10 / V.BAUD * 1000          # 1 start + 8 data + 1 stop = 0.26 ms
NO_REPLY_TIMEOUT_S = 0.25                  # after this a reply counts as missing, not late


# ===========================================================================
# transport
# ===========================================================================

@dataclass
class RxFrame:
    t_first: float          # perf_counter() when the chunk holding the first byte arrived
    t_end: float            # ... holding the FF
    raw: bytes
    overflow: bool = False


class Link:
    """Serial port + background reader that frames incoming bytes on FF."""

    def __init__(self, port: str, baud: int = V.BAUD, log_path: str | None = None):
        import serial  # pyserial
        self.ser = serial.Serial(port=port, baudrate=baud, bytesize=8, parity="N", stopbits=1,
                                 timeout=0.002, xonxoff=False, rtscts=False, dsrdtr=False)
        self.ser.reset_input_buffer()
        self.rx: queue.Queue[RxFrame] = queue.Queue()
        self.t0 = time.perf_counter()
        self._stop = threading.Event()
        self._log = open(log_path, "a", encoding="utf-8") if log_path else None
        self._log_lock = threading.Lock()
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()

    def ms(self, t: float) -> float:
        return (t - self.t0) * 1000

    def log(self, record: dict) -> None:
        if self._log:
            with self._log_lock:
                self._log.write(json.dumps(record) + "\n")
                self._log.flush()

    def _reader(self) -> None:
        framer = V.Framer()
        t_first = None
        while not self._stop.is_set():
            try:
                data = self.ser.read(self.ser.in_waiting or 1)
            except Exception:  # port closed
                break
            if not data:
                continue
            now = time.perf_counter()
            for frame, overflow in framer.feed(data):
                tf = t_first if t_first is not None else now   # later frames in a chunk start 'now'
                self.rx.put(RxFrame(tf, now, frame, overflow))
                self.log({"t_ms": round(self.ms(tf), 3), "dir": "ctl", "hex": V.hexs(frame)})
                t_first = None
            if framer.pending() and t_first is None:
                t_first = now                                   # a partial frame started in this chunk

    def send(self, pkt: bytes) -> float:
        """Write a packet; return perf_counter() after the OS reports it drained."""
        t_start = time.perf_counter()
        self.ser.write(pkt)
        self.ser.flush()
        t_sent = time.perf_counter()
        self.log({"t_ms": round(self.ms(t_start), 3), "dir": "cam", "hex": V.hexs(pkt)})
        return t_sent

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=0.5)
        self.ser.close()
        if self._log:
            self._log.close()


# ===========================================================================
# reporting
# ===========================================================================

GREEN, RED, YELLOW, DIM, RESET = "\033[32m", "\033[31m", "\033[33m", "\033[2m", "\033[0m"


class Report:
    def __init__(self, color: bool = True, verbose: bool = False):
        self.checks: list[tuple[str, str, bool, str]] = []   # scenario, name, ok, detail
        self.scenario = "-"
        self.color = color
        self.verbose = verbose
        self.warnings: list[str] = []

    def _c(self, code: str, text: str) -> str:
        return f"{code}{text}{RESET}" if self.color else text

    def section(self, name: str, title: str) -> None:
        self.scenario = name
        print(f"\n=== {name}: {title}")

    def check(self, name: str, ok: bool, detail: str = "") -> bool:
        self.checks.append((self.scenario, name, ok, detail))
        tag = self._c(GREEN, "PASS") if ok else self._c(RED, "FAIL")
        print(f"  [{tag}] {name}" + (f"  {self._c(DIM, detail)}" if detail else ""))
        return ok

    def info(self, text: str) -> None:
        print(f"         {text}")

    def warn(self, text: str) -> None:
        self.warnings.append(f"{self.scenario}: {text}")
        print(f"  [{self._c(YELLOW, 'WARN')}] {text}")

    def failures(self) -> list[tuple[str, str, bool, str]]:
        return [c for c in self.checks if not c[2]]


@dataclass
class Exchange:
    request: V.Command
    replies: list[V.Reply] = field(default_factory=list)
    latency_ms: float | None = None          # first required reply, corrected for adapter overhead
    completion_latency_ms: float | None = None
    socket: int | None = None
    error: V.Reply | None = None

    @property
    def acked(self) -> bool:
        return self.socket is not None and self.error is None

    @property
    def data(self) -> bytes:
        for r in self.replies:
            if r.kind == "inquiry":
                return r.data
        return b""


class DeadlineStats:
    def __init__(self, deadline_ms: float):
        self.deadline_ms = deadline_ms
        self.samples: list[tuple[str, float]] = []
        self.missing: list[str] = []

    def add(self, name: str, latency: float | None) -> None:
        if latency is None:
            self.missing.append(name)
        else:
            self.samples.append((name, latency))

    def violations(self) -> list[tuple[str, float]]:
        return [(n, l) for n, l in self.samples if l > self.deadline_ms]

    def summary(self) -> str:
        if not self.samples:
            return "no replies measured"
        vals = sorted(l for _, l in self.samples)
        p99 = vals[min(len(vals) - 1, int(len(vals) * 0.99))]
        return (f"{len(vals)} replies: min {vals[0]:.2f} / median {statistics.median(vals):.2f} / "
                f"p99 {p99:.2f} / max {vals[-1]:.2f} ms; "
                f"{len(self.violations())} over {self.deadline_ms:g} ms; {len(self.missing)} missing")


# ===========================================================================
# camera model
# ===========================================================================

class Camera:
    """The FR7 side of the link: sends one request at a time, as the DG requires."""

    def __init__(self, link: Link, report: Report, args):
        self.link = link
        self.r = report
        self.deadline_ms = args.deadline_ms
        self.overhead_ms = args.adapter_overhead_ms
        self.poll_s = args.poll_ms / 1000
        self.pos_tol = args.pos_tol
        self.stats = DeadlineStats(args.deadline_ms)
        self.outstanding: dict[int, tuple[str, float]] = {}   # socket -> (command, t_ack)
        self.completed: dict[int, float] = {}                 # socket -> t_completion (unclaimed)
        self.network_changes: list[float] = []
        self.unexpected: list[str] = []
        self.verbose = args.verbose

    # ------------------------------------------------------------ low level
    def _handle_async(self, f: RxFrame) -> bool:
        """Consume frames that are not a direct reply. Return True if consumed."""
        rep = V.decode_reply(f.raw)
        if rep.kind == "network_change":
            self.network_changes.append(f.t_first)
            self.r.info(f"<< Network Change 90 38 FF at {self.link.ms(f.t_first):.1f} ms")
            return True
        if rep.kind == "completion" and rep.socket in self.outstanding:
            name, _ = self.outstanding.pop(rep.socket)
            self.completed[rep.socket] = f.t_first
            if self.verbose:
                self.r.info(f"<< Completion socket {rep.socket} ({name})")
            return True
        return False

    def drain(self, wait_s: float = 0.0) -> None:
        """Process any asynchronous frames that arrive within wait_s."""
        end = time.perf_counter() + wait_s
        while True:
            timeout = max(0.0, end - time.perf_counter())
            try:
                f = self.link.rx.get(timeout=timeout) if timeout else self.link.rx.get_nowait()
            except queue.Empty:
                return
            if not self._handle_async(f):
                self.unexpected.append(V.hexs(f.raw))
                self.r.warn(f"unexpected frame {V.hexs(f.raw)}")

    def _latency(self, t_sent: float, f: RxFrame) -> float:
        # A fast device can answer before flush() returns, so clamp at 0.
        return max(0.0, (f.t_first - t_sent) * 1000 - self.overhead_ms)

    def transact(self, pkt: bytes, expect_reply: bool = True) -> Exchange:
        """Send one packet and collect its required response (ACK/Completion/error/inquiry)."""
        self.drain()
        cmd = V.decode_command(pkt)
        ex = Exchange(cmd)
        t_sent = self.link.send(pkt)
        if self.verbose:
            self.r.info(f">> {V.hexs(pkt):<48} {cmd.describe()}")
        if not expect_reply:
            self.drain(0.08)
            return ex

        deadline = t_sent + NO_REPLY_TIMEOUT_S
        want_completion = False
        while time.perf_counter() < deadline:
            try:
                f = self.link.rx.get(timeout=max(0.0, deadline - time.perf_counter()))
            except queue.Empty:
                break
            rep = V.decode_reply(f.raw)
            # Completions of *other* outstanding sockets and Network Change are async.
            if not (want_completion and rep.kind == "completion" and rep.socket == ex.socket):
                if rep.kind in ("network_change",) or (rep.kind == "completion" and rep.socket in self.outstanding
                                                        and rep.socket != ex.socket):
                    self._handle_async(f)
                    continue
            ex.replies.append(rep)
            if self.verbose:
                self.r.info(f"<< {V.hexs(f.raw):<48} {rep.describe(cmd)}  (+{self._latency(t_sent, f):.2f} ms)")
            if ex.latency_ms is None:
                ex.latency_ms = self._latency(t_sent, f)
            if rep.kind == "error":
                ex.error, ex.socket = rep, rep.socket
                break
            if rep.kind == "ack":
                ex.socket = rep.socket
                if cmd.kind == V.INSTANT:
                    want_completion = True
                    continue
                self.outstanding[rep.socket] = (cmd.name, f.t_first)
                break
            if rep.kind == "completion" and want_completion and rep.socket == ex.socket:
                ex.completion_latency_ms = self._latency(t_sent, f)
                break
            # inquiry reply, IF_Clear reply (90 50 FF), Address Set / broadcast echo
            break

        self.stats.add(cmd.name, ex.latency_ms)
        if ex.latency_ms is None:
            self.r.check(f"{cmd.name}: reply received", False, f"no reply within {NO_REPLY_TIMEOUT_S * 1000:.0f} ms to {V.hexs(pkt)}")
        elif ex.latency_ms > self.deadline_ms:
            self.r.check(f"{cmd.name}: reply within {self.deadline_ms:g} ms", False, f"{ex.latency_ms:.2f} ms")
        if want_completion and ex.completion_latency_ms is None and ex.error is None:
            self.r.check(f"{cmd.name}: immediate Completion after ACK", False, "no Completion followed the ACK")
        elif ex.completion_latency_ms is not None and ex.completion_latency_ms > self.deadline_ms:
            self.r.check(f"{cmd.name}: Completion within {self.deadline_ms:g} ms", False,
                         f"{ex.completion_latency_ms:.2f} ms")
        return ex

    # ------------------------------------------------------------ helpers
    def status(self) -> dict | None:
        ex = self.transact(V.inq_status())
        try:
            return V.decode_status(ex.data)
        except ValueError:
            return None

    def position(self) -> int | None:
        ex = self.transact(V.inq_zoom_position())
        try:
            return V.from_nibbles(ex.data) if len(ex.data) == 4 else None
        except ValueError:
            return None

    def error_code(self) -> int | None:
        ex = self.transact(V.inq_error_code())
        try:
            return V.from_nibbles(ex.data) if len(ex.data) == 4 else None
        except ValueError:
            return None

    def poll_once(self) -> tuple[dict | None, int | None]:
        """One camera polling cycle (DG 5.2): STATUS, then ZOOM POSITION."""
        st = self.status()
        pos = self.position()
        if st and st["p"] == 1:                  # DG 5.3: camera asks for the error code
            self.error_code()
        return st, pos

    def wait_completion(self, socket: int, timeout_s: float, poll: bool = True):
        """Poll like the camera until `socket` completes. Returns (t_completion, trace)."""
        trace = []
        end = time.perf_counter() + timeout_s
        while time.perf_counter() < end:
            if socket in self.completed:
                return self.completed.pop(socket), trace
            if poll:
                st, pos = self.poll_once()
                trace.append((time.perf_counter(), st, pos))
            self.drain(self.poll_s)
        return None, trace

    def settle(self, timeout_s: float = 2.0) -> tuple[dict | None, int | None]:
        """Poll until s == 0 (motor stopped)."""
        end = time.perf_counter() + timeout_s
        st, pos = self.poll_once()
        while st and st["s"] == 1 and time.perf_counter() < end:
            self.drain(self.poll_s)
            st, pos = self.poll_once()
        return st, pos

    def move_to(self, pos: int, timeout_s: float, label: str = "") -> bool:
        """DIRECT to pos, wait for Completion, verify the final position."""
        ex = self.transact(V.direct(pos))
        if not ex.acked:
            return self.r.check(f"DIRECT {pos:04X}h{label} accepted", False, ex.replies[0].describe() if ex.replies else "no reply")
        t_done, _ = self.wait_completion(ex.socket, timeout_s)
        if t_done is None:
            return self.r.check(f"DIRECT {pos:04X}h{label} completes", False, f"no Completion within {timeout_s:g} s")
        final = self.position()
        return self.r.check(f"DIRECT {pos:04X}h{label} arrives", final is not None and abs(final - pos) <= self.pos_tol,
                            f"final {final:04X}h" if final is not None else "no position")


# ===========================================================================
# scenarios
# ===========================================================================

def need_ready(cam: Camera, r: Report) -> bool:
    st = cam.status()
    ok = bool(st) and st["q"] == 3 and st["p"] == 0
    if not ok:
        r.check("precondition: controller initialized (q=3, p=0)", False,
                V.describe_status(st) if st else "no status; run 'init' first")
    return ok


def sc_startup(cam: Camera, r: Report, a) -> None:
    r.section("startup", "DG 7.1.1/7.1.2 - poll OPTION UNIT STATUS until the controller answers")
    t_end = time.perf_counter() + a.startup_wait_s
    silent = 0
    st = None
    while time.perf_counter() < t_end:
        ex = _quiet_poll(cam)
        if ex.data:
            st = V.decode_status(ex.data)
            break
        silent += 1
        if silent == 1:
            r.info("no reply yet - normal while the controller is unpowered (DG 7.1.1). Still polling...")
        cam.drain(cam.poll_s)
    if not r.check("controller answers STATUS", st is not None,
                   f"after {silent} unanswered polls" if st else f"silent for {a.startup_wait_s:g} s"):
        return
    r.info("status: " + V.describe_status(st))
    pos = cam.position()
    r.check("ZOOM POSITION answered", pos is not None, f"{pos:04X}h" if pos is not None else "")
    if st["q"] in (0, 1):
        r.check("uninitialized/failed controller reports 0000h", pos == 0, f"{pos:04X}h" if pos is not None else "")
    r.check("status reserved nibbles r,t are 0", st["r"] == 0 and st["t"] == 0)
    cam.drain(0.2)
    if cam.network_changes:
        r.info(f"saw {len(cam.network_changes)} Network Change message(s)")
    else:
        r.info("no Network Change seen (expected if the controller booted before this run)")


def _quiet_poll(cam: Camera) -> Exchange:
    """STATUS poll that tolerates silence (does not record a failed check)."""
    cam.drain()
    pkt = V.inq_status()
    t_sent = cam.link.send(pkt)
    ex = Exchange(V.decode_command(pkt))
    end = t_sent + NO_REPLY_TIMEOUT_S
    while time.perf_counter() < end:
        try:
            f = cam.link.rx.get(timeout=max(0.0, end - time.perf_counter()))
        except queue.Empty:
            break
        if cam._handle_async(f):
            continue
        rep = V.decode_reply(f.raw)
        ex.replies.append(rep)
        ex.latency_ms = cam._latency(t_sent, f)
        cam.stats.add("INQ_STATUS", ex.latency_ms)
        break
    return ex


def sc_interface(cam: Camera, r: Report, a) -> None:
    r.section("interface", "Address Set, IF_Clear, CAM_VersionInq (answered, never required)")
    ex = cam.transact(V.address_set())
    r.check("Address Set -> 88 30 02 FF", bool(ex.replies) and ex.replies[0].raw == bytes([0x88, 0x30, 0x02, 0xFF]),
            V.hexs(ex.replies[0].raw) if ex.replies else "no reply")
    ex = cam.transact(V.if_clear_broadcast())
    r.check("IF_Clear (broadcast) echoed", bool(ex.replies) and ex.replies[0].raw == V.if_clear_broadcast(),
            V.hexs(ex.replies[0].raw) if ex.replies else "no reply")
    ex = cam.transact(V.if_clear())
    r.check("IF_Clear (addressed) -> 90 50 FF", bool(ex.replies) and ex.replies[0].raw == bytes([0x90, 0x50, 0xFF]),
            V.hexs(ex.replies[0].raw) if ex.replies else "no reply")
    ex = cam.transact(V.version_inq())
    ok = len(ex.data) == 7
    r.check("CAM_VersionInq returns 7 data bytes", ok, V.hexs(ex.data))
    if ok:
        r.info(V.describe_inquiry_data(ex.data, V.decode_command(V.version_inq())))
        r.check("max sockets = 02", ex.data[6] == 0x02)


def sc_init(cam: Camera, r: Report, a) -> None:
    r.section("init", "DG 7.1 - OPTION UNIT INITIALIZE handshake, park at Wide, camera DIRECT")
    st = cam.status()
    if st is None:
        r.check("controller answers STATUS", False)
        return
    r.info("before: " + V.describe_status(st))
    if st["s"] == 1:
        r.info("motor moving -> ZOOM STOP first (DG 5.4)")
        cam.transact(V.zoom_stop())
        cam.settle()
    ex = cam.transact(V.option_unit_initialize())
    if not r.check("INITIALIZE acknowledged", ex.acked, ex.replies[0].describe() if ex.replies else "no reply"):
        return
    t_ack = time.perf_counter()
    t_done, trace = cam.wait_completion(ex.socket, a.init_timeout_s)
    states = [s for _, s, _ in trace if s]
    r.check("status showed initializing (q=2, s=1) while running",
            any(s["q"] == 2 and s["s"] == 1 for s in states) or (t_done is not None and t_done - t_ack < cam.poll_s * 2),
            f"{len(states)} polls")
    if not r.check("INITIALIZE Completion received", t_done is not None,
                   f"after {t_done - t_ack:.2f} s" if t_done else f"none within {a.init_timeout_s:g} s"):
        st = cam.status()
        if st:
            r.info("now: " + V.describe_status(st))
        return
    st, pos = cam.poll_once()
    r.check("initialized OK: q=3 p=0 s=0 u=0", bool(st) and (st["q"], st["p"], st["s"], st["u"]) == (3, 0, 0, 0),
            V.describe_status(st) if st else "")
    r.check("parked at Wide: ZOOM POSITION = 0000h", pos == 0, f"{pos:04X}h" if pos is not None else "")
    code = cam.error_code()
    r.check("ERROR CODE = 0000h", code == 0, f"{code:04X}h" if code is not None else "")
    r.info(f"camera restores zoom: DIRECT to initial position {a.initial_pos:04X}h (DG 7.1)")
    cam.move_to(a.initial_pos, a.move_timeout_s, " (initial position)")


def sc_standby(cam: Camera, r: Report, a) -> None:
    r.section("standby", "DG 7.1.3 - camera leaves standby: controller must still be initialized")
    st = cam.status()
    r.check("still initialized (q=3) - no re-init needed", bool(st) and st["q"] == 3,
            V.describe_status(st) if st else "no status")
    if st and st["q"] == 3:
        cam.move_to(a.initial_pos, a.move_timeout_s, " (initial position)")


SPEED_TESTS = [
    ("STANDARD tele", lambda: V.zoom_standard(True), True, V.zoom_stop),
    ("STANDARD wide", lambda: V.zoom_standard(False), False, V.zoom_stop),
    *[(f"VARIABLE tele p={p}", (lambda p=p: V.zoom_variable(True, p)), True, V.zoom_stop) for p in (0, 3, 7)],
    *[(f"VARIABLE wide p={p}", (lambda p=p: V.zoom_variable(False, p)), False, V.zoom_stop) for p in (0, 3, 7)],
    *[(f"HRS tele {s:04X}h", (lambda s=s: V.zoom_hrs(True, s)), True, V.zoom_hrs_stop) for s in (0x0400, 0x3FFF, 0x7FFE)],
    *[(f"HRS wide {s:04X}h", (lambda s=s: V.zoom_hrs(False, s)), False, V.zoom_hrs_stop) for s in (0x0400, 0x3FFF, 0x7FFE)],
]


def sc_speed(cam: Camera, r: Report, a) -> None:
    r.section("speed", "DG 7.2.1 - Tele/Wide speed zoom: ACK+Completion at once, motor keeps running")
    if not need_ready(cam, r):
        return
    rates: dict[str, float] = {}
    for label, build, tele, stop in SPEED_TESTS:
        cam.move_to(0x2000, a.move_timeout_s, " (re-center)")
        p0 = cam.position()
        t0 = time.perf_counter()
        ex = cam.transact(build())
        if not r.check(f"{label}: ACK + immediate Completion", ex.acked and ex.completion_latency_ms is not None,
                       ex.replies[0].describe() if ex.replies else "no reply"):
            continue
        time.sleep(a.move_ms / 1000)
        st, p1 = cam.poll_once()
        t1 = time.perf_counter()
        r.check(f"{label}: status s=1 while moving", bool(st) and st["s"] == 1, V.describe_status(st) if st else "")
        moved = (p1 - p0) if (p0 is not None and p1 is not None) else 0
        r.check(f"{label}: position moves {'up' if tele else 'down'}", moved > 0 if tele else moved < 0,
                f"{p0:04X}h -> {p1:04X}h" if p0 is not None and p1 is not None else "")
        rates[label] = abs(moved) / max(t1 - t0, 1e-6)
        ex = cam.transact(stop())
        r.check(f"{label}: stop ACK + Completion", ex.acked and ex.completion_latency_ms is not None)
        st, _ = cam.settle()
        r.check(f"{label}: s=0 after stop", bool(st) and st["s"] == 0)
        a_, b_, c_ = cam.position(), cam.position(), cam.position()
        r.check(f"{label}: position steady when stopped", a_ == b_ == c_, f"{a_}, {b_}, {c_}")
    for d in ("tele", "wide"):
        v = [rates.get(f"VARIABLE {d} p={p}") for p in (0, 3, 7)]
        if all(x is not None for x in v):
            r.check(f"VARIABLE {d}: speed rises with p (0 < 3 < 7)", v[0] < v[1] < v[2],
                    " / ".join(f"{x:.0f}" for x in v) + " units/s")


def sc_direct(cam: Camera, r: Report, a) -> None:
    r.section("direct", "DG 7.3.1 - absolute position control (DIRECT, DIRECT-HRS)")
    if not need_ready(cam, r):
        return
    for target in (0x1000, 0x3000, 0x0000, 0x4000, 0x2000):
        if cam.move_to(target, a.move_timeout_s):
            p1, p2 = cam.position(), cam.position()
            r.check(f"position stays {target:04X}h after arrival", p1 == p2, f"{p1}, {p2}")
    for speed, target in ((0x1000, 0x0800), (0x7FFE, 0x3800)):
        _direct_hrs(cam, r, a, speed, target)


def _direct_hrs(cam: Camera, r: Report, a, speed: int, target: int, label: str = "DIRECT-HRS") -> float | None:
    ex = cam.transact(V.direct_hrs(speed, target))
    if not r.check(f"{label} {speed:04X}h -> {target:04X}h accepted", ex.acked,
                   ex.replies[0].describe() if ex.replies else "no reply"):
        return None
    t0 = time.perf_counter()
    t_done, _ = cam.wait_completion(ex.socket, a.move_timeout_s)
    if not r.check(f"{label} {speed:04X}h -> {target:04X}h completes", t_done is not None):
        return None
    pos = cam.position()
    r.check(f"{label} -> {target:04X}h arrives", pos is not None and abs(pos - target) <= cam.pos_tol,
            f"{pos:04X}h in {t_done - t0:.2f} s" if pos is not None else "")
    return t_done - t0


def sc_preset_off(cam: Camera, r: Report, a) -> None:
    r.section("preset_off", "DG 7.3.2 - preset recall with Zoom Sync OFF (DIRECT-HRS / DIRECT)")
    if not need_ready(cam, r):
        return
    cam.move_to(0x0000, a.move_timeout_s, " (preset A)")
    slow = _direct_hrs(cam, r, a, 0x1000, 0x3000, "preset B via DIRECT-HRS slow")
    cam.move_to(0x0000, a.move_timeout_s, " (preset A)")
    fast = _direct_hrs(cam, r, a, 0x7FFE, 0x3000, "preset B via DIRECT-HRS fast")
    if slow and fast:
        r.check("higher HRS speed arrives sooner", fast < slow, f"{fast:.2f} s vs {slow:.2f} s")
    cam.move_to(0x1800, a.move_timeout_s, " (preset C via DIRECT)")


def sc_preset_on(cam: Camera, r: Report, a) -> None:
    r.section("preset_on", "DG 7.4.2 - preset recall with Zoom Sync ON (DIRECT-MOVE-TIME)")
    if not need_ready(cam, r):
        return
    for start, target, t10 in ((0x0000, 0x3000, a.move_time_10ms), (0x3000, 0x1000, a.move_time_10ms // 2)):
        cam.move_to(start, a.move_timeout_s, " (start)")
        ex = cam.transact(V.direct_move_time(t10, target))
        if not r.check(f"MOVE TIME {t10 * 10} ms -> {target:04X}h accepted", ex.acked,
                       ex.replies[0].describe() if ex.replies else "no reply"):
            continue
        _, t_ack = cam.outstanding.get(ex.socket, ("", time.perf_counter()))
        t_done, trace = cam.wait_completion(ex.socket, t10 / 100 + a.move_timeout_s)
        if not r.check(f"MOVE TIME -> {target:04X}h completes", t_done is not None):
            continue
        actual = t_done - t_ack
        want = t10 / 100
        tol = max(0.15 * want, 0.25)
        r.check(f"MOVE TIME arrival time {want:.2f} s +/- {tol:.2f} s", abs(actual - want) <= tol, f"took {actual:.2f} s")
        pos = cam.position()
        r.check(f"MOVE TIME -> {target:04X}h arrives", pos is not None and abs(pos - target) <= cam.pos_tol,
                f"{pos:04X}h" if pos is not None else "")
        if len(trace) >= 3:
            ps = [p for _, _, p in trace if p is not None]
            mono = all(b >= a_ for a_, b in zip(ps, ps[1:])) if target > start else all(b <= a_ for a_, b in zip(ps, ps[1:]))
            r.check("position continuous/monotonic during the move", mono, f"{len(ps)} samples")
    ex = cam.transact(V.direct_move_time(0, 0x2000))
    if r.check("MOVE TIME 0 (as fast as allowed) accepted", ex.acked, ex.replies[0].describe() if ex.replies else ""):
        t_done, _ = cam.wait_completion(ex.socket, a.move_timeout_s)
        r.check("MOVE TIME 0 completes", t_done is not None)


def sc_cancel(cam: Camera, r: Report, a) -> None:
    r.section("cancel", "DG 7.4.3 - Cancel of absolute position control")
    if not need_ready(cam, r):
        return
    for build, label in ((lambda: V.direct(0x4000), "DIRECT"),
                         (lambda: V.direct_hrs(0x2000, 0x4000), "DIRECT-HRS"),
                         (lambda: V.direct_move_time(300, 0x4000), "MOVE TIME")):
        cam.move_to(0x0000, a.move_timeout_s, " (start)")
        ex = cam.transact(build())
        if not r.check(f"{label} accepted", ex.acked):
            continue
        z = ex.socket
        time.sleep(a.cancel_after_ms / 1000)
        cx = cam.transact(V.cancel(z))
        ok = cx.error is not None and cx.error.code == V.ERR_CANCELED and cx.error.socket == z
        r.check(f"Cancel socket {z} -> 90 6{z} 04 FF", ok, cx.replies[0].describe() if cx.replies else "no reply")
        cam.drain(1.0)                      # socket z stays 'outstanding' so a stray Completion is caught
        r.check(f"no Completion for canceled socket {z}", z not in cam.completed)
        cam.outstanding.pop(z, None)
        cam.completed.pop(z, None)
        st, p1 = cam.poll_once()
        r.check("motor stopped after Cancel (s=0)", bool(st) and st["s"] == 0)
        p2 = cam.position()
        r.check("stopped short of the target", p1 is not None and p1 < 0x4000 - cam.pos_tol and p1 == p2,
                f"{p1:04X}h" if p1 is not None else "")
    cx = cam.transact(V.cancel(2))
    ok = cx.error is not None and cx.error.code == V.ERR_NO_SOCKET
    r.check("Cancel on an idle socket -> 90 6z 05 FF", ok, cx.replies[0].describe() if cx.replies else "no reply")


def sc_overtake(cam: Camera, r: Report, a) -> None:
    r.section("overtake", "DG 7.5.2 - DIRECT over DIRECT; DIRECT over speed zoom")
    if not need_ready(cam, r):
        return
    cam.move_to(0x0000, a.move_timeout_s, " (start)")
    ex1 = cam.transact(V.direct(0x4000))
    if not r.check("DIRECT #1 accepted", ex1.acked):
        return
    time.sleep(a.cancel_after_ms / 1000)
    ex2 = cam.transact(V.direct(0x1000))
    r.check("DIRECT #2 ACKed on the other socket", ex2.acked and ex2.socket != ex1.socket,
            f"#1 socket {ex1.socket}, #2 socket {ex2.socket}")
    cam.drain(0.3)
    r.check("DIRECT #1 socket closed with Completion (DG 7.5.2.1)", ex1.socket in cam.completed,
            "no Completion for #1 within 300 ms")
    cam.completed.pop(ex1.socket, None)
    if ex2.acked:
        t_done, _ = cam.wait_completion(ex2.socket, a.move_timeout_s)
        r.check("DIRECT #2 completes", t_done is not None)
        pos = cam.position()
        r.check("ends at DIRECT #2 target 1000h", pos is not None and abs(pos - 0x1000) <= cam.pos_tol,
                f"{pos:04X}h" if pos is not None else "")
    # 7.5.2.2: speed zoom, then DIRECT reuses socket 1
    ex = cam.transact(V.zoom_variable(True, 2))
    r.check("speed zoom accepted", ex.acked)
    time.sleep(a.move_ms / 1000)
    exd = cam.transact(V.direct(0x0800))
    r.check("DIRECT over running speed zoom accepted (DG 7.5.2.2)", exd.acked,
            exd.replies[0].describe() if exd.replies else "")
    if exd.acked:
        r.check("DIRECT uses socket 1 (speed zoom already completed)", exd.socket == 1, f"socket {exd.socket}")
        t_done, _ = cam.wait_completion(exd.socket, a.move_timeout_s)
        pos = cam.position()
        r.check("arrives at 0800h", t_done is not None and pos is not None and abs(pos - 0x0800) <= cam.pos_tol,
                f"{pos:04X}h" if pos is not None else "")


def _expect_41(cam: Camera, r: Report, pkt: bytes, label: str) -> None:
    ex = cam.transact(pkt)
    ok = ex.error is not None and ex.error.code == V.ERR_NOT_EXECUTABLE
    r.check(f"{label} -> 41 not executable", ok, ex.replies[0].describe() if ex.replies else "no reply")
    if ex.acked:      # accepted by mistake: keep bookkeeping sane
        cam.outstanding.pop(ex.socket, None)


def sc_exclusivity(cam: Camera, r: Report, a) -> None:
    r.section("exclusivity", "DG 4.7 - command exclusive relationship spot checks")
    if not need_ready(cam, r):
        return
    # running DIRECT
    cam.move_to(0x0000, a.move_timeout_s, " (start)")
    ex = cam.transact(V.direct_hrs(0x0800, 0x4000))        # slow, so it is still running
    if r.check("slow DIRECT-HRS started", ex.acked):
        _expect_41(cam, r, V.zoom_hrs(True, 0x2000), "HRS zoom during DIRECT")
        _expect_41(cam, r, V.zoom_variable(False, 3), "VARIABLE zoom during DIRECT")
        _expect_41(cam, r, V.zoom_standard(True), "STANDARD zoom during DIRECT")
        _expect_41(cam, r, V.direct_move_time(100, 0x1000), "MOVE TIME during DIRECT")
        _expect_41(cam, r, V.option_unit_initialize(), "INITIALIZE during DIRECT")
        sx = cam.transact(V.set_operation_mode(0))
        r.check("OPERATION MODE during DIRECT -> executable", sx.acked and sx.completion_latency_ms is not None)
        cx = cam.transact(V.cancel(ex.socket))
        cam.outstanding.pop(ex.socket, None)
        r.check("Cancel the running DIRECT-HRS", cx.error is not None and cx.error.code == V.ERR_CANCELED)
        cam.settle()
    # running MOVE TIME
    cam.move_to(0x0000, a.move_timeout_s, " (start)")
    ex = cam.transact(V.direct_move_time(300, 0x4000))
    if r.check("MOVE TIME 3 s started", ex.acked):
        _expect_41(cam, r, V.direct(0x1000), "DIRECT during MOVE TIME")
        _expect_41(cam, r, V.direct_hrs(0x4000, 0x1000), "DIRECT-HRS during MOVE TIME")
        _expect_41(cam, r, V.direct_move_time(100, 0x1000), "MOVE TIME during MOVE TIME")
        cx = cam.transact(V.cancel(ex.socket))
        cam.outstanding.pop(ex.socket, None)
        r.check("Cancel the running MOVE TIME", cx.error is not None and cx.error.code == V.ERR_CANCELED)
        cam.settle()
    # running speed zoom
    cam.move_to(0x0000, a.move_timeout_s, " (start)")
    sx = cam.transact(V.zoom_variable(True, 1))
    if r.check("slow speed zoom started", sx.acked):
        _expect_41(cam, r, V.option_unit_initialize(), "INITIALIZE during speed zoom")
        mx = cam.transact(V.direct_move_time(100, 0x1000))
        r.check("MOVE TIME over speed zoom -> accepted (Y*)", mx.acked, mx.replies[0].describe() if mx.replies else "")
        if mx.acked:
            t_done, _ = cam.wait_completion(mx.socket, a.move_timeout_s)
            r.check("MOVE TIME completes", t_done is not None)
        else:
            cam.transact(V.zoom_stop())
    cam.settle()


def sc_settings(cam: Camera, r: Report, a) -> None:
    r.section("settings", "OPERATION MODE / REVERSE / INDICATION / ADJUSTMENT")

    def inq(pkt):
        ex = cam.transact(pkt)
        try:
            return V.from_nibbles(ex.data) if ex.data else None
        except ValueError:
            return None

    mode0, rev0, led0, adj0 = (inq(V.inq_operation_mode()), inq(V.inq_reverse()),
                               inq(V.inq_indication()), inq(V.inq_adjustment()))
    r.info(f"current: mode={mode0} reverse={rev0} indication={led0} adjustment={adj0}")
    r.check("all setting inquiries answered", None not in (mode0, rev0, led0, adj0))
    r.check("REVERSE value is 2 (On) or 3 (Off)", rev0 in (2, 3))
    r.check("INDICATION value is 2 (On) or 3 (Off)", led0 in (2, 3))

    ex = cam.transact(V.set_operation_mode(0))
    r.check("set OPERATION MODE 0 (mandatory) -> ACK + Completion", ex.acked and ex.completion_latency_ms is not None)
    r.check("OPERATION MODE reads back 0", inq(V.inq_operation_mode()) == 0)
    ex = cam.transact(V.set_operation_mode(15))
    if ex.acked:
        r.info("mode 15 is supported by this controller")
    else:
        r.check("unsupported mode 15 -> syntax error", ex.error is not None and ex.error.code == V.ERR_SYNTAX,
                ex.replies[0].describe() if ex.replies else "")
    if mode0 is not None:
        cam.transact(V.set_operation_mode(mode0))

    if rev0 in (2, 3):
        ex = cam.transact(V.set_reverse(rev0))            # same value only: a change may invalidate calibration
        r.check(f"set REVERSE {rev0} (unchanged) -> ACK + Completion", ex.acked)
    ex = cam.transact(V.set_reverse(0))
    r.check("REVERSE 0 -> syntax error", ex.error is not None and ex.error.code == V.ERR_SYNTAX)

    for val in (3, 2):
        ex = cam.transact(V.set_indication(val))
        r.check(f"set INDICATION {val} -> ACK + Completion", ex.acked)
        r.check(f"INDICATION reads back {val}", inq(V.inq_indication()) == val)
    if led0 in (2, 3):
        cam.transact(V.set_indication(led0))
    ex = cam.transact(V.set_indication(5))
    r.check("INDICATION 5 -> syntax error", ex.error is not None and ex.error.code == V.ERR_SYNTAX)

    if adj0 is not None:
        ex = cam.transact(V.set_adjustment(adj0))
        r.check(f"set ADJUSTMENT {adj0:04X}h (unchanged) -> ACK + Completion", ex.acked)
        r.check("ADJUSTMENT reads back", inq(V.inq_adjustment()) == adj0)


def sc_errors(cam: Camera, r: Report, a) -> None:
    r.section("errors", "malformed packets -> syntax / length errors; controller stays responsive")
    cases = [
        ("unknown command 81 01 04 99 FF", bytes([0x81, 0x01, 0x04, 0x99, 0xFF]), V.ERR_SYNTAX),
        ("DIRECT with a non-nibble byte", bytes([0x81, 0x01, 0x04, 0x47, 0x01, 0x10, 0x00, 0x00, 0xFF]), V.ERR_SYNTAX),
        ("DIRECT to 4001h (> Tele)", bytes([0x81, 0x01, 0x04, 0x47, 0x04, 0x00, 0x00, 0x01, 0xFF]), V.ERR_SYNTAX),
        ("HRS speed 7FFFh (> 7FFEh)", bytes([0x81, 0x01, 0x7E, 0x04, 0x17, 0x02, 0x07, 0x0F, 0x0F, 0x0F, 0xFF]), V.ERR_SYNTAX),
        ("VARIABLE speed p=8", bytes([0x81, 0x01, 0x04, 0x07, 0x28, 0xFF]), V.ERR_SYNTAX),
        ("DIRECT with 3 position nibbles", bytes([0x81, 0x01, 0x04, 0x47, 0x01, 0x00, 0x00, 0xFF]), V.ERR_SYNTAX),
        ("unknown inquiry 81 09 7E 04 99 FF", bytes([0x81, 0x09, 0x7E, 0x04, 0x99, 0xFF]), V.ERR_SYNTAX),
        ("20-byte packet (> 16)", bytes([0x81] + [0x01] * 18 + [0xFF]), V.ERR_LENGTH),
    ]
    for label, pkt, code in cases:
        ex = cam.transact(pkt)
        r.check(f"{label} -> error {code:02X}", ex.error is not None and ex.error.code == code,
                ex.replies[0].describe() if ex.replies else "no reply")
    ex = cam.transact(bytes([0x82, 0x09, 0x04, 0x47, 0xFF]), expect_reply=False)
    r.check("packet for address 2 (82 ..) is ignored", not cam.unexpected, ", ".join(cam.unexpected))
    cam.unexpected.clear()
    st = cam.status()
    r.check("still answering STATUS after the error burst", st is not None)
    code = cam.error_code()
    r.check("ERROR CODE inquiry answered", code is not None, f"{code:04X}h" if code is not None else "")
    if st and st["p"] == 0:
        r.check("no anomaly -> ERROR CODE 0000h", code == 0)


def sc_poll(cam: Camera, r: Report, a) -> None:
    r.section("poll", f"steady polling for {a.duration_s:g} s every {a.poll_ms:g} ms (DG 5.2)")
    n0 = len(cam.stats.samples)
    end = time.perf_counter() + a.duration_s
    bad = 0
    last_pos = None
    jitter = 0
    while time.perf_counter() < end:
        st, pos = cam.poll_once()
        if st is None or pos is None:
            bad += 1
        elif st["s"] == 0 and last_pos is not None and pos != last_pos:
            jitter += 1
        last_pos = pos
        cam.drain(cam.poll_s)
    n = len(cam.stats.samples) - n0
    r.check("every poll answered", bad == 0, f"{n} replies, {bad} bad cycles")
    r.check("position constant while stopped", jitter == 0, f"{jitter} changes while s=0")


SCENARIOS = {
    "startup": sc_startup, "interface": sc_interface, "init": sc_init, "standby": sc_standby,
    "speed": sc_speed, "direct": sc_direct, "preset_off": sc_preset_off, "preset_on": sc_preset_on,
    "cancel": sc_cancel, "overtake": sc_overtake, "exclusivity": sc_exclusivity,
    "settings": sc_settings, "errors": sc_errors, "poll": sc_poll,
}
FULL = ["startup", "interface", "init", "speed", "direct", "preset_off", "preset_on",
        "cancel", "overtake", "exclusivity", "settings", "errors", "poll"]


# ===========================================================================
# loopback calibration
# ===========================================================================

def calibrate_loopback(port: str, count: int = 50) -> int:
    """With DB9 pin 2 jumpered to pin 3, measure write->echo time of a 3-byte packet."""
    link = Link(port)
    pkt = bytes([0x90, 0x41, 0xFF])
    samples = []
    try:
        for _ in range(count):
            t_sent = link.send(pkt)
            try:
                f = link.rx.get(timeout=0.5)
            except queue.Empty:
                print("no echo - is DB9 pin 2 (RXD) jumpered to pin 3 (TXD)?")
                return 2
            samples.append((f.t_first - t_sent) * 1000)
            time.sleep(0.01)
    finally:
        link.close()
    samples.sort()
    med = statistics.median(samples)
    print(f"loopback write->echo: min {samples[0]:.2f}  median {med:.2f}  max {samples[-1]:.2f} ms  ({count} samples)")
    print(f"suggested: --adapter-overhead-ms {max(0.0, med):.1f}")
    print("Note: this is USB/driver latency, not controller latency. FTDI adapters default to a 16 ms\n"
          "latency timer - see tools/README.md for how to lower it.")
    return 0


# ===========================================================================
# main
# ===========================================================================

def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True, help="serial device of the USB-RS232 adapter (or a pty path)")
    ap.add_argument("--scenario", nargs="+", default=["full"], choices=[*SCENARIOS, "full"])
    ap.add_argument("--deadline-ms", type=float, default=10.0, help="reply deadline (DG 4.2.3), default 10")
    ap.add_argument("--adapter-overhead-ms", type=float, default=0.0,
                    help="USB adapter latency to subtract (from --calibrate-loopback)")
    ap.add_argument("--poll-ms", type=float, default=100.0, help="camera polling interval (unknown on a real FR7; default 100)")
    ap.add_argument("--pos-tol", type=lambda s: int(s, 0), default=0x20, help="position tolerance in counts (default 0x20)")
    ap.add_argument("--initial-pos", type=lambda s: int(s, 0), default=0x1000, help="camera's DIRECT after init (default 0x1000)")
    ap.add_argument("--startup-wait-s", type=float, default=30.0, help="how long 'startup' polls a silent controller")
    ap.add_argument("--init-timeout-s", type=float, default=60.0)
    ap.add_argument("--move-timeout-s", type=float, default=20.0)
    ap.add_argument("--move-ms", type=float, default=300.0, help="how long speed-zoom tests run before stopping")
    ap.add_argument("--move-time-10ms", type=int, default=320, help="DIRECT-MOVE-TIME duration (units of 10 ms)")
    ap.add_argument("--cancel-after-ms", type=float, default=150.0, help="delay before Cancel / overtake")
    ap.add_argument("--duration-s", type=float, default=5.0, help="length of the 'poll' scenario")
    ap.add_argument("--log", help="append every packet as JSONL to this file")
    ap.add_argument("--no-color", action="store_true")
    ap.add_argument("-v", "--verbose", action="store_true", help="print every packet")
    ap.add_argument("--calibrate-loopback", action="store_true", help="measure adapter latency (TX jumpered to RX)")
    a = ap.parse_args()

    if a.calibrate_loopback:
        return calibrate_loopback(a.port)

    names = FULL if "full" in a.scenario else a.scenario
    report = Report(color=not a.no_color and sys.stdout.isatty(), verbose=a.verbose)
    link = Link(a.port, log_path=a.log)
    cam = Camera(link, report, a)
    print(f"FR7 camera emulator on {a.port} @ {V.BAUD} 8N1; deadline {a.deadline_ms:g} ms"
          + (f" (minus {a.adapter_overhead_ms:g} ms adapter overhead)" if a.adapter_overhead_ms else ""))
    try:
        for name in names:
            SCENARIOS[name](cam, report, a)
    except KeyboardInterrupt:
        print("\ninterrupted")
    finally:
        try:
            cam.transact(V.zoom_stop())          # leave the motor stopped
        except Exception:
            pass
        link.close()

    print("\n=== summary")
    print(f"  deadline: {cam.stats.summary()}")
    worst = sorted(cam.stats.violations(), key=lambda x: -x[1])[:5]
    for n, l in worst:
        print(f"    late: {n} {l:.2f} ms")
    fails = report.failures()
    print(f"  checks: {len(report.checks) - len(fails)} passed, {len(fails)} failed; {len(report.warnings)} warnings")
    for scen, name, _, detail in fails:
        print(f"    FAIL [{scen}] {name}" + (f" - {detail}" if detail else ""))
    if not a.adapter_overhead_ms and cam.stats.violations():
        print("  hint: late replies may be USB adapter latency; run --calibrate-loopback and pass --adapter-overhead-ms")
    return 1 if fails else 0


if __name__ == "__main__":
    raise SystemExit(main())
