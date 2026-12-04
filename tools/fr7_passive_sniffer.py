#!/usr/bin/env python3
"""Passive dual-RX sniffer for the FR7 OPTION-port VISCA link.

Two receive-only serial taps, one per direction:
  --cam PORT   adapter whose RXD is wired to the camera's TX line (OPTION pin 1, per the direction test)
  --ctl PORT   adapter whose RXD is wired to the controller's TX line (OPTION pin 2)
Both adapters' GND go to OPTION pin 4. The adapters' TXD pins are NOT connected,
and this script never writes to either port.

It prints a merged, decoded timeline with millisecond timestamps, pairs every
reply with its request (latency), tracks long commands across sockets, and on
exit (Ctrl-C or --duration) prints the polling cadence, reply-latency and
packet statistics the open items in PLAN.md need.

Examples
    python tools/fr7_passive_sniffer.py --cam /dev/tty.usbserial-A --ctl /dev/tty.usbserial-B
    python tools/fr7_passive_sniffer.py --cam ... --ctl ... --quiet-polls --duration 600
    python tools/fr7_passive_sniffer.py --replay docs/captures/sniff-20261204-101500.jsonl

Timestamp accuracy: each byte is stamped when the USB adapter delivers it to the
host, so USB latency adds jitter (up to 16 ms on default-configured FTDI adapters).
See tools/README.md for how to lower it; use a logic analyzer for exact µs timing.
"""

from __future__ import annotations

import argparse
import datetime as dt
import heapq
import itertools
import json
import queue
import statistics
import sys
import threading
import time
from collections import Counter, defaultdict
from dataclasses import dataclass, field
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from visca import codec as V  # noqa: E402

DEADLINE_MS = 10.0
PARTIAL_TIMEOUT_MS = 100.0     # bytes without an FF for this long -> flushed as a truncated frame
POLL_NAMES = ("INQ_STATUS", "INQ_ZOOM_POSITION")


@dataclass(order=True)
class Frame:
    t_ms: float                               # first byte, ms since capture start
    seq: int
    t_end_ms: float = field(compare=False)
    dir: str = field(compare=False)           # "cam" (camera -> controller) or "ctl"
    raw: bytes = field(compare=False)
    flag: str = field(compare=False, default="")   # "", "overflow", "truncated"


# ===========================================================================
# analysis (shared by live capture and --replay)
# ===========================================================================

class Analyzer:
    def __init__(self, quiet_polls: bool = False, deadline_ms: float = DEADLINE_MS):
        self.quiet = quiet_polls
        self.deadline_ms = deadline_ms
        self.pending: tuple[Frame, V.Command] | None = None     # request awaiting its reply
        self.awaiting_completion: int | None = None              # instant cmd: ACK seen, Completion next
        self.outstanding: dict[int, tuple[str, float]] = {}      # socket -> (cmd, t_ack)
        self.cmd_times: dict[str, list[float]] = defaultdict(list)
        self.latency: dict[str, list[float]] = defaultdict(list)
        self.long_durations: dict[str, list[float]] = defaultdict(list)
        self.reply_values: Counter = Counter()
        self.unanswered: list[str] = []
        self.odd: list[str] = []
        self.network_changes: list[float] = []
        self.frames = 0
        self.first_t: float | None = None
        self.last_t = 0.0
        self.last_poll_reply: dict[str, bytes] = {}
        self.suppressed = 0
        self._held_line: str | None = None

    # ------------------------------------------------------------------
    def feed(self, f: Frame) -> list[str]:
        """Process one frame; return the lines to print."""
        self.frames += 1
        self.first_t = f.t_ms if self.first_t is None else self.first_t
        self.last_t = max(self.last_t, f.t_end_ms)
        return self._cam(f) if f.dir == "cam" else self._ctl(f)

    def _line(self, f: Frame, desc: str, extra: str = "") -> str:
        arrow = "CAM>" if f.dir == "cam" else "CTL<"
        flag = f" [{f.flag.upper()}]" if f.flag else ""
        return f"[{f.t_ms:11.3f}] {arrow} {V.hexs(f.raw):<48} {desc}{flag}" + (f"  {extra}" if extra else "")

    def _cam(self, f: Frame) -> list[str]:
        out = []
        if self._held_line:                       # held poll never got a reply
            out.append(self._held_line)
            self._held_line = None
        if self.pending:
            prev_f, prev_cmd = self.pending
            if prev_cmd.name.startswith("FOREIGN_HEADER"):
                pass                                    # not addressed to the controller: silence is correct
            elif self.awaiting_completion is not None:
                self.unanswered.append(f"{prev_f.t_ms:.3f} ms {prev_cmd.name}: ACK but no Completion")
                out.append(f"{'':14}!!! {prev_cmd.name} was ACKed but never completed")
            else:
                self.unanswered.append(f"{prev_f.t_ms:.3f} ms {prev_cmd.name} {V.hexs(prev_f.raw)}")
                out.append(f"{'':14}!!! no reply to {prev_cmd.name} before the next camera packet")
        cmd = V.decode_command(f.raw)
        if f.flag:
            self.odd.append(f"{f.t_ms:.3f} ms CAM {f.flag} {V.hexs(f.raw)}")
        elif not cmd.valid:
            self.odd.append(f"{f.t_ms:.3f} ms CAM {cmd.describe()} {V.hexs(f.raw)}")
        self.cmd_times[cmd.name].append(f.t_ms)
        self.pending = (f, cmd)
        self.awaiting_completion = None
        line = self._line(f, cmd.describe())
        if self.quiet and cmd.name in POLL_NAMES:
            self._held_line = line                 # print only if the answer changed
        else:
            out.append(line)
        return out

    def _ctl(self, f: Frame) -> list[str]:
        rep = V.decode_reply(f.raw)
        out: list[str] = []
        if f.flag or rep.kind == "unknown":
            self.odd.append(f"{f.t_ms:.3f} ms CTL {f.flag or 'unknown'} {V.hexs(f.raw)}")

        if rep.kind == "network_change":
            self.network_changes.append(f.t_ms)
            return out + [self._line(f, rep.describe())]

        # asynchronous Completion of a held socket (DIRECT*, INITIALIZE, or overtaken DIRECT)
        if rep.kind == "completion" and rep.socket in self.outstanding and rep.socket != self.awaiting_completion:
            name, t_ack = self.outstanding.pop(rep.socket)
            self.long_durations[name].append(f.t_ms - t_ack)
            return out + [self._line(f, f"{rep.describe()} ({name} done)", f"after {(f.t_ms - t_ack) / 1000:.3f} s")]

        if not self.pending:
            self.odd.append(f"{f.t_ms:.3f} ms CTL unsolicited {V.hexs(f.raw)}")
            return out + [self._line(f, rep.describe(), "(unsolicited)")]

        req_f, cmd = self.pending
        lat = f.t_ms - req_f.t_end_ms
        extra = f"+{lat:.2f} ms" + ("  LATE" if lat > self.deadline_ms else "")

        if self.awaiting_completion is not None:
            # second half of an instant command: ACK already seen
            if rep.kind == "completion" and rep.socket == self.awaiting_completion:
                self.pending, self.awaiting_completion = None, None
                return out + [self._line(f, rep.describe(cmd), extra)]
            self.odd.append(f"{f.t_ms:.3f} ms expected Completion {self.awaiting_completion}, got {V.hexs(f.raw)}")

        self.latency[cmd.name].append(lat)
        if rep.kind == "ack":
            if cmd.kind == V.LONG:
                self.outstanding[rep.socket] = (cmd.name, f.t_ms)
                self.pending = None
            else:
                self.awaiting_completion = rep.socket
        elif rep.kind == "inquiry":
            self.reply_values[(cmd.name, V.hexs(f.raw))] += 1
            self.pending = None
            if self.quiet and cmd.name in POLL_NAMES:
                same = self.last_poll_reply.get(cmd.name) == f.raw
                self.last_poll_reply[cmd.name] = f.raw
                held, self._held_line = self._held_line, None
                if same and lat <= self.deadline_ms:
                    self.suppressed += 1
                    return out
                if held:
                    out.append(held)
        else:
            self.pending = None
            if cmd.name in ("IF_CLEAR", "IF_CLEAR_BCAST") and self.outstanding:
                extra += "  (cleared: " + ", ".join(n for n, _ in self.outstanding.values()) + ")"
                self.outstanding.clear()
            if rep.kind == "error" and rep.code == V.ERR_CANCELED and rep.socket in self.outstanding:
                name, t_ack = self.outstanding.pop(rep.socket)
                extra += f"  ({name} canceled after {(f.t_ms - t_ack) / 1000:.3f} s)"
        return out + [self._line(f, rep.describe(cmd), extra)]

    # ------------------------------------------------------------------
    def summary(self) -> str:
        L = []
        dur = (self.last_t - (self.first_t or 0)) / 1000
        L.append(f"\n=== capture summary: {self.frames} frames over {dur:.1f} s"
                 + (f" ({self.suppressed} unchanged poll pairs hidden)" if self.suppressed else ""))
        L.append("\ncamera -> controller packets (count, interval min / median / mean / max ms):")
        for name, ts in sorted(self.cmd_times.items(), key=lambda kv: -len(kv[1])):
            iv = [b - a for a, b in zip(ts, ts[1:])]
            if iv:
                L.append(f"  {name:<24} {len(ts):6}   {min(iv):8.1f} / {statistics.median(iv):8.1f} / "
                         f"{statistics.fmean(iv):8.1f} / {max(iv):8.1f}")
            else:
                L.append(f"  {name:<24} {len(ts):6}")
        polls = sorted([t for n in POLL_NAMES for t in self.cmd_times.get(n, [])])
        if len(polls) > 2:
            cycles = sorted(self.cmd_times.get("INQ_STATUS", []))
            if len(cycles) > 2:
                iv = [b - a for a, b in zip(cycles, cycles[1:])]
                L.append(f"\npolling cycle (STATUS to STATUS): median {statistics.median(iv):.1f} ms, "
                         f"p95 {sorted(iv)[int(len(iv) * 0.95)]:.1f} ms")
        all_lat = sorted(l for ls in self.latency.values() for l in ls)
        if all_lat:
            late = [l for l in all_lat if l > self.deadline_ms]
            L.append(f"\ncontroller reply latency (camera FF -> first reply byte, host timestamps):")
            L.append(f"  all: n={len(all_lat)}  min {all_lat[0]:.2f}  median {statistics.median(all_lat):.2f}  "
                     f"p99 {all_lat[min(len(all_lat) - 1, int(len(all_lat) * 0.99))]:.2f}  max {all_lat[-1]:.2f} ms;"
                     f"  {len(late)} over {self.deadline_ms:g} ms")
            for name, ls in sorted(self.latency.items(), key=lambda kv: -max(kv[1])):
                L.append(f"  {name:<24} n={len(ls):5}  median {statistics.median(ls):6.2f}  max {max(ls):6.2f} ms")
        if self.long_durations:
            L.append("\nlong commands (ACK -> Completion):")
            for name, ds in self.long_durations.items():
                L.append(f"  {name:<24} n={len(ds):4}  min {min(ds) / 1000:.3f}  max {max(ds) / 1000:.3f} s")
        if self.outstanding:
            L.append("  still running at end: " + ", ".join(f"socket {z}: {n}" for z, (n, _) in self.outstanding.items()))
        if self.reply_values:
            L.append("\ninquiry answers seen:")
            positions = {}
            for (name, hx), n in self.reply_values.items():
                if name == "INQ_ZOOM_POSITION":
                    try:
                        positions[V.from_nibbles(V.parse_hex(hx)[2:-1])] = n
                    except ValueError:
                        pass
            if positions:
                L.append(f"  {'INQ_ZOOM_POSITION':<20} {sum(positions.values())} answers, {len(positions)} distinct, "
                         f"range {min(positions):04X}h-{max(positions):04X}h")
            others = [kv for kv in self.reply_values.items() if kv[0][0] != "INQ_ZOOM_POSITION"]
            for (name, hx), n in sorted(others, key=lambda kv: (kv[0][0], -kv[1]))[:40]:
                cmd = V.Command(b"", name, V.INQUIRY)
                L.append(f"  {name:<20} {hx:<24} x{n:<6} {V.decode_reply(V.parse_hex(hx)).describe(cmd)}")
        if self.network_changes:
            L.append("\nNetwork Change at: " + ", ".join(f"{t:.1f} ms" for t in self.network_changes))
        if self.unanswered:
            L.append(f"\nrequests with no reply ({len(self.unanswered)}):")
            L += [f"  {u}" for u in self.unanswered[:20]]
        if self.odd:
            L.append(f"\nunusual / invalid frames ({len(self.odd)}):")
            L += [f"  {o}" for o in self.odd[:30]]
        L.append("\nNote: latency and intervals include USB-adapter timestamp jitter; see tools/README.md.")
        return "\n".join(L)


# ===========================================================================
# live capture
# ===========================================================================

class Tap(threading.Thread):
    """Receive-only reader for one direction. Never writes to the port."""

    def __init__(self, port: str, direction: str, baud: int, t0: float, out: queue.Queue, seq):
        super().__init__(daemon=True)
        import serial  # pyserial
        self.ser = serial.Serial()
        self.ser.port, self.ser.baudrate = port, baud
        self.ser.bytesize, self.ser.parity, self.ser.stopbits = 8, "N", 1
        self.ser.timeout = 0.002
        self.ser.xonxoff = self.ser.rtscts = self.ser.dsrdtr = False
        self.ser.dtr = False          # keep adapter control outputs quiet (they are not wired anyway)
        self.ser.rts = False
        self.ser.open()
        self.ser.reset_input_buffer()
        self.direction, self.t0, self.out, self.seq = direction, t0, out, seq
        self.stop_event = threading.Event()
        self.bytes = 0

    def ms(self) -> float:
        return (time.perf_counter() - self.t0) * 1000

    def run(self) -> None:
        framer = V.Framer()
        t_first = None
        while not self.stop_event.is_set():
            try:
                data = self.ser.read(self.ser.in_waiting or 1)
            except Exception as exc:
                print(f"{self.direction}: read error {exc}", file=sys.stderr)
                break
            now = self.ms()
            if data:
                self.bytes += len(data)
                for raw, overflow in framer.feed(data):
                    tf = t_first if t_first is not None else now
                    self.out.put(Frame(tf, next(self.seq), now, self.direction, raw, "overflow" if overflow else ""))
                    t_first = None
                if framer.pending() and t_first is None:
                    t_first = now
            elif t_first is not None and now - t_first > PARTIAL_TIMEOUT_MS and framer.pending():
                self.out.put(Frame(t_first, next(self.seq), now, self.direction, framer.pending(), "truncated"))
                framer.buf.clear()
                t_first = None
        self.ser.close()


def capture(a) -> int:
    t0 = time.perf_counter()
    start_wall = dt.datetime.now().astimezone()
    q: queue.Queue[Frame] = queue.Queue()
    seq = itertools.count()
    taps = []
    for port, d in ((a.cam, "cam"), (a.ctl, "ctl")):
        if port:
            taps.append(Tap(port, d, a.baud, t0, q, seq))
    out_path = Path(a.out) if a.out else Path(__file__).resolve().parent.parent / "docs" / "captures" / \
        f"sniff-{start_wall:%Y%m%d-%H%M%S}.jsonl"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    log = open(out_path, "w", encoding="utf-8")
    log.write(json.dumps({"type": "header", "start": start_wall.isoformat(timespec="milliseconds"),
                          "cam_port": a.cam, "ctl_port": a.ctl, "baud": a.baud}) + "\n")
    an = Analyzer(quiet_polls=a.quiet_polls)
    print(f"sniffing at {a.baud} 8N1  cam={a.cam or '-'}  ctl={a.ctl or '-'}  -> {out_path}")
    print(f"started {start_wall:%Y-%m-%d %H:%M:%S.%f}"[:-3] + "  (Ctrl-C to stop)\n")
    for t in taps:
        t.start()

    heap: list[Frame] = []
    t_stop = (time.perf_counter() + a.duration) if a.duration else None
    try:
        while True:
            try:
                heapq.heappush(heap, q.get(timeout=0.01))
                while True:
                    heapq.heappush(heap, q.get_nowait())
            except queue.Empty:
                pass
            now_ms = (time.perf_counter() - t0) * 1000
            while heap and heap[0].t_ms < now_ms - a.reorder_ms:      # emit in timestamp order
                _emit(heapq.heappop(heap), an, log)
            if t_stop and time.perf_counter() >= t_stop:
                break
    except KeyboardInterrupt:
        pass
    for t in taps:
        t.stop_event.set()
    for t in taps:
        t.join(timeout=0.5)
    while not q.empty():
        heapq.heappush(heap, q.get_nowait())
    while heap:
        _emit(heapq.heappop(heap), an, log)
    log.close()
    print(an.summary())
    print(f"\nbytes received: " + ", ".join(f"{t.direction}={t.bytes}" for t in taps))
    print(f"capture saved to {out_path}")
    return 0


def _emit(f: Frame, an: Analyzer, log) -> None:
    rec = {"t_ms": round(f.t_ms, 3), "t_end_ms": round(f.t_end_ms, 3), "dir": f.dir, "hex": V.hexs(f.raw)}
    if f.flag:
        rec["flag"] = f.flag
    log.write(json.dumps(rec) + "\n")
    log.flush()
    for line in an.feed(f):
        print(line, flush=True)


def replay(a) -> int:
    an = Analyzer(quiet_polls=a.quiet_polls)
    frames = []
    with open(a.replay, encoding="utf-8") as fh:
        for i, line in enumerate(fh):
            rec = json.loads(line)
            if rec.get("type") == "header":
                print(f"capture started {rec.get('start')}  cam={rec.get('cam_port')}  ctl={rec.get('ctl_port')}")
                continue
            if "dir" not in rec:
                continue
            frames.append(Frame(rec["t_ms"], i, rec.get("t_end_ms", rec["t_ms"]), rec["dir"],
                                V.parse_hex(rec["hex"]), rec.get("flag", "")))
    for f in sorted(frames):
        for out in an.feed(f):
            print(out)
    print(an.summary())
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cam", help="port whose RXD taps the camera TX line")
    ap.add_argument("--ctl", help="port whose RXD taps the controller TX line")
    ap.add_argument("--baud", type=int, default=V.BAUD)
    ap.add_argument("--out", help="JSONL output (default docs/captures/sniff-<time>.jsonl)")
    ap.add_argument("--duration", type=float, help="stop after this many seconds")
    ap.add_argument("--quiet-polls", action="store_true", help="hide STATUS/POSITION polls whose answer did not change")
    ap.add_argument("--reorder-ms", type=float, default=50.0, help="merge window for the two taps (default 50)")
    ap.add_argument("--replay", help="re-decode a saved JSONL capture instead of sniffing")
    a = ap.parse_args()
    if a.replay:
        return replay(a)
    if not (a.cam or a.ctl):
        ap.error("give --cam and/or --ctl (or --replay)")
    return capture(a)


if __name__ == "__main__":
    raise SystemExit(main())
