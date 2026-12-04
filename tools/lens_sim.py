#!/usr/bin/env python3
"""Reference lens-controller simulator (the "device" side of the FR7 link).

An executable model of the controller state machine from the
sony-fr7-lens-controller skill. Use it to develop and self-test
fr7_emulator.py on the desktop before any firmware or hardware exists.

    # terminal 1: start the simulator on a pseudo-terminal
    tools/.venv/bin/python tools/lens_sim.py --pty
    #   -> prints e.g. "serving on /dev/ttys012"
    # terminal 2: point the camera emulator at that path
    tools/.venv/bin/python tools/fr7_emulator.py --port /dev/ttys012 --scenario full

It can also serve a real serial port (--port) so a USB-RS232 adapter
loop (two adapters, null-modem) can be tested.

Fault injection: --reply-delay-ms, --fail-init, --no-network-change.
"""

from __future__ import annotations

import argparse
import os
import select
import sys
import threading
import time
import tty
from dataclasses import dataclass, field
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from visca import codec as V  # noqa: E402

# Motion type names used by the DG 4.7 matrix
M_IDLE, M_INIT, M_MOVE, M_MOVE_HRS, M_DIRECT, M_DIRECT_HRS, M_DIRECT_MT = (
    "idle", "init", "move", "move_hrs", "direct", "direct_hrs", "direct_mt")

# DG 4.7: rows = new command, columns = running. True = execute, False = 41.
_MATRIX = {
    #                 idle  init   move   mhrs   direct dhrs   dmt
    M_INIT:        (True, False, False, False, False, False, False),
    M_MOVE:        (True, False, True,  True,  False, False, False),
    M_MOVE_HRS:    (True, False, True,  True,  False, False, False),
    M_DIRECT:      (True, False, True,  True,  True,  True,  False),
    M_DIRECT_HRS:  (True, False, True,  True,  True,  True,  False),
    M_DIRECT_MT:   (True, False, True,  True,  False, False, False),
}
_COLS = (M_IDLE, M_INIT, M_MOVE, M_MOVE_HRS, M_DIRECT, M_DIRECT_HRS, M_DIRECT_MT)

CMD_TO_MOTION = {
    "OPTION_UNIT_INITIALIZE": M_INIT,
    "ZOOM_STANDARD": M_MOVE,
    "ZOOM_VARIABLE": M_MOVE,
    "ZOOM_HRS": M_MOVE_HRS,
    "DIRECT": M_DIRECT,
    "DIRECT_HRS": M_DIRECT_HRS,
    "DIRECT_MOVE_TIME": M_DIRECT_MT,
}

ERR_WIDE_NOT_FOUND = 0x0101


@dataclass
class Motion:
    kind: str
    socket: int = 0               # 0 for speed zoom (socket already completed)
    target: float = 0.0
    velocity: float = 0.0         # units/s, signed for speed zoom
    phases: list = field(default_factory=list)   # init: list of target positions


@dataclass
class SimConfig:
    full_range_s: float = 1.0     # 0000h -> 4000h at max speed
    init_speed_frac: float = 0.5  # init runs at this fraction of max speed
    reply_delay_ms: float = 0.0   # fault injection: delay every reply
    fail_init: bool = False       # fault injection: Wide stop never found
    network_change: bool = True
    supported_modes: tuple = (0, 1)
    adjust_range: tuple = (0x0000, 0x00FF)
    vendor_id: int = 0x0000
    model_id: int = 0x0001
    rom_version: int = 0x0001
    start_pos: float = 0x2345     # physical ring position at power-on (unknown to the controller)


class LensSim:
    """Pure protocol + motion model. handle() and tick() return reply packets."""

    def __init__(self, cfg: SimConfig | None = None):
        self.cfg = cfg or SimConfig()
        self.vmax = V.POS_TELE / self.cfg.full_range_s
        self.p = self.q = self.u = 0
        self.err = 0
        self.pos = float(self.cfg.start_pos)
        self.motion: Motion | None = None
        self.sockets: dict[int, str | None] = {1: None, 2: None}
        self.mode, self.reverse, self.led, self.adjust = 0, 3, 2, 0
        self.last_t = time.monotonic()

    # ---------------------------------------------------------------- status
    def running_kind(self) -> str:
        return self.motion.kind if self.motion else M_IDLE

    def reported_pos(self) -> int:
        if self.q in (0, 1):
            return 0
        return int(round(min(max(self.pos, 0), V.POS_TELE)))

    def status_bytes(self) -> bytes:
        return V.status_reply(self.p, self.q, 1 if self.motion else 0, self.u)

    # --------------------------------------------------------------- sockets
    def _alloc(self) -> int | None:
        for z in (1, 2):
            if self.sockets[z] is None:
                return z
        return None

    def _free(self, z: int) -> None:
        if z in self.sockets:
            self.sockets[z] = None

    def _abort_long(self, reason: str) -> None:
        """Stop DIRECT*/INIT motion (IF_Clear / Cancel). Speed zoom is left running."""
        if self.motion and self.motion.kind in (M_INIT, M_DIRECT, M_DIRECT_HRS, M_DIRECT_MT):
            if self.motion.kind == M_INIT:
                self.q = 1
                self.p = 1
                self.err = 0x0105
            self.motion = None

    # ---------------------------------------------------------------- handle
    def handle(self, raw: bytes, overflow: bool = False) -> list[bytes]:
        if overflow:
            return [V.error(0, V.ERR_LENGTH)]
        cmd = V.decode_command(raw)
        n = cmd.name

        if n.startswith("FOREIGN_HEADER"):
            return []                                   # not for us: ignore silently
        if n == "ADDRESS_SET":
            return [bytes([V.BROADCAST, 0x30, 0x02, V.TERMINATOR])]
        if n == "IF_CLEAR_BCAST":
            self._abort_long("if_clear")
            self.sockets = {1: None, 2: None}
            return [V.if_clear_broadcast()]
        if n == "IF_CLEAR":
            self._abort_long("if_clear")
            self.sockets = {1: None, 2: None}
            return [bytes([V.REPLY_HEADER, 0x50, V.TERMINATOR])]
        if n == "CANCEL":
            z = cmd.params["socket"]
            if z in self.sockets and self.sockets[z] is not None:
                if self.motion and self.motion.socket == z:
                    if self.motion.kind == M_INIT:
                        self.q, self.p, self.err = 1, 1, 0x0105
                    self.motion = None
                self._free(z)
                return [V.error(z, V.ERR_CANCELED)]
            return [V.error(z if 1 <= z <= 2 else 0, V.ERR_NO_SOCKET)]

        if not cmd.valid:
            return [V.error(0, V.ERR_SYNTAX)]

        if cmd.kind == V.INQUIRY:
            return [self._inquiry(n)]

        # ---- commands that take a socket ----
        z = self._alloc()
        if z is None:
            return [V.error(0, V.ERR_BUFFER_FULL)]

        if n.startswith("SET_"):
            err = self._setting(n, cmd.params["value"])
            if err:
                return [V.error(z, err)]
            return [V.ack(z), V.completion(z)]

        if n in ("ZOOM_STOP", "ZOOM_HRS_STOP"):
            if self.motion and self.motion.kind in (M_MOVE, M_MOVE_HRS):
                self.motion = None
            elif self.motion and self.motion.kind in (M_DIRECT, M_DIRECT_HRS, M_DIRECT_MT):
                # Not in DG 4.7; VISCA convention: stop and complete the held socket.
                old = self.motion.socket
                self.motion = None
                self._free(old)
                return [V.ack(z), V.completion(z), V.completion(old)]
            return [V.ack(z), V.completion(z)]

        new_kind = CMD_TO_MOTION[n]
        if new_kind != M_INIT and self.q != 3:
            return [V.error(z, V.ERR_NOT_EXECUTABLE)]
        running = self.running_kind()
        if not _MATRIX[new_kind][_COLS.index(running)]:
            return [V.error(z, V.ERR_NOT_EXECUTABLE)]

        replies: list[bytes] = []
        old_socket = self.motion.socket if (self.motion and self.motion.socket) else 0

        if new_kind == M_INIT:
            self.q, self.p, self.u, self.err = 2, 0, 0, 0
            phases = [0.0] if self.cfg.fail_init else [0.0, float(V.POS_TELE), 0.0]
            self.motion = Motion(M_INIT, z, phases=phases)
            self.sockets[z] = n
            return [V.ack(z)]

        if new_kind in (M_MOVE, M_MOVE_HRS):
            if new_kind == M_MOVE:
                speed = self.vmax * ((cmd.params.get("p", 3) + 1) / 8)
            else:
                speed = self.vmax * max(cmd.params["speed"], 1) / V.HRS_SPEED_MAX
            sign = 1 if cmd.params["dir"] else -1
            self.motion = Motion(new_kind, 0, velocity=sign * speed)
            return [V.ack(z), V.completion(z)]

        # DIRECT family
        target = float(cmd.params["pos"])
        if new_kind == M_DIRECT:
            speed = self.vmax
        elif new_kind == M_DIRECT_HRS:
            speed = self.vmax * max(cmd.params["speed"], 1) / V.HRS_SPEED_MAX
        else:
            t = cmd.params["time_10ms"] * 0.01
            dist = abs(target - self.pos)
            speed = self.vmax if t <= 0 else min(self.vmax, max(dist / t, 1.0))
        self.motion = Motion(new_kind, z, target=target, velocity=speed)
        self.sockets[z] = n
        replies.append(V.ack(z))
        if old_socket:                          # overtake: close old socket with Completion (DG 7.5.2.1)
            self._free(old_socket)
            replies.append(V.completion(old_socket))
        return replies

    def _inquiry(self, n: str) -> bytes:
        if n == "INQ_STATUS":
            return self.status_bytes()
        if n == "INQ_ZOOM_POSITION":
            return V.position_reply(self.reported_pos())
        if n == "INQ_ERROR_CODE":
            return V.inquiry_reply(V.nibbles(self.err, 4))
        if n == "INQ_OPERATION_MODE":
            return V.inquiry_reply(bytes([self.mode]))
        if n == "INQ_REVERSE":
            return V.inquiry_reply(bytes([self.reverse]))
        if n == "INQ_INDICATION":
            return V.inquiry_reply(bytes([self.led]))
        if n == "INQ_ADJUSTMENT":
            return V.inquiry_reply(V.nibbles(self.adjust, 4))
        if n == "VERSION_INQ":
            c = self.cfg
            return V.inquiry_reply(c.vendor_id.to_bytes(2, "big") + c.model_id.to_bytes(2, "big")
                                   + c.rom_version.to_bytes(2, "big") + bytes([0x02]))
        return V.error(0, V.ERR_SYNTAX)

    def _setting(self, n: str, value: int) -> int:
        if n == "SET_OPERATION_MODE":
            if value not in self.cfg.supported_modes:
                return V.ERR_SYNTAX
            self.mode = value
        elif n == "SET_REVERSE":
            if value not in (2, 3):
                return V.ERR_SYNTAX
            if value != self.reverse and self.q == 3:
                self.q = 0                      # direction change invalidates calibration
            self.reverse = value
        elif n == "SET_INDICATION":
            if value not in (2, 3):
                return V.ERR_SYNTAX
            self.led = value
        elif n == "SET_ADJUSTMENT":
            lo, hi = self.cfg.adjust_range
            if not lo <= value <= hi:
                return V.ERR_SYNTAX
            self.adjust = value
        return 0

    # ------------------------------------------------------------------ tick
    def tick(self, now: float | None = None) -> list[bytes]:
        now = time.monotonic() if now is None else now
        dt = max(0.0, now - self.last_t)
        self.last_t = now
        m = self.motion
        if not m or dt == 0:
            return []
        out: list[bytes] = []
        if m.kind in (M_MOVE, M_MOVE_HRS):
            self.pos += m.velocity * dt
            if self.pos <= 0 or self.pos >= V.POS_TELE:
                self.pos = min(max(self.pos, 0.0), float(V.POS_TELE))
                self.motion = None              # reached an end: s=0 (DG p.27 case 6)
        elif m.kind == M_INIT:
            target = m.phases[0]
            step = self.vmax * self.cfg.init_speed_frac * dt
            if abs(target - self.pos) <= step:
                self.pos = target
                m.phases.pop(0)
                if self.cfg.fail_init:
                    self.q, self.p, self.err = 1, 1, ERR_WIDE_NOT_FOUND
                    self.motion = None
                    self._free(m.socket)
                    out.append(V.completion(m.socket))
                elif not m.phases:
                    self.q, self.p, self.err = 3, 0, 0
                    self.motion = None
                    self._free(m.socket)
                    out.append(V.completion(m.socket))
            else:
                self.pos += step if target > self.pos else -step
        else:
            step = m.velocity * dt
            if abs(m.target - self.pos) <= step:
                self.pos = m.target
                self.motion = None
                self._free(m.socket)
                out.append(V.completion(m.socket))
            else:
                self.pos += step if m.target > self.pos else -step
        return out


# ---------------------------------------------------------------------------
# transport
# ---------------------------------------------------------------------------

class FdServer:
    """Runs a LensSim on a raw file descriptor (pty master or serial port fd)."""

    def __init__(self, fd: int, sim: LensSim, log=None):
        self.fd, self.sim, self.log = fd, sim, log
        self.framer = V.Framer()
        self.stop_event = threading.Event()

    def _send(self, pkts: list[bytes]) -> None:
        if not pkts:
            return
        if self.sim.cfg.reply_delay_ms:
            time.sleep(self.sim.cfg.reply_delay_ms / 1000)
        for pkt in pkts:
            os.write(self.fd, pkt)
            if self.log:
                self.log(f"L> {V.hexs(pkt)}")

    def serve(self, boot_delay_s: float = 0.2) -> None:
        t_boot = time.monotonic() + boot_delay_s
        sent_nc = not self.sim.cfg.network_change
        while not self.stop_event.is_set():
            r, _, _ = select.select([self.fd], [], [], 0.001)
            if r:
                try:
                    data = os.read(self.fd, 256)
                except OSError:
                    break
                if not data:
                    break
                for frame, overflow in self.framer.feed(data):
                    if self.log:
                        self.log(f"C> {V.hexs(frame)}")
                    self._send(self.sim.handle(frame, overflow))
            self._send(self.sim.tick())
            if not sent_nc and time.monotonic() >= t_boot:
                self._send([V.network_change()])
                sent_nc = True


def open_pty() -> tuple[int, str]:
    master, slave = os.openpty()
    tty.setraw(slave)
    path = os.ttyname(slave)
    # keep slave open so the pty stays alive until the client attaches
    return master, path


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--pty", action="store_true", help="create a pseudo-terminal and print its path")
    src.add_argument("--port", help="serve on a real serial port (e.g. a second USB-RS232 adapter)")
    ap.add_argument("--full-range-s", type=float, default=1.0, help="Wide->Tele time at max speed (default 1.0)")
    ap.add_argument("--reply-delay-ms", type=float, default=0.0, help="fault injection: delay every reply")
    ap.add_argument("--fail-init", action="store_true", help="fault injection: initialization fails")
    ap.add_argument("--no-network-change", action="store_true", help="do not send 90 38 FF at boot")
    ap.add_argument("-v", "--verbose", action="store_true", help="print every packet")
    args = ap.parse_args()

    cfg = SimConfig(full_range_s=args.full_range_s, reply_delay_ms=args.reply_delay_ms,
                    fail_init=args.fail_init, network_change=not args.no_network_change)
    sim = LensSim(cfg)
    log = (lambda s: print(f"{time.monotonic():.3f} {s}", flush=True)) if args.verbose else None

    if args.pty:
        fd, path = open_pty()
        print(f"serving on {path}", flush=True)
    else:
        import serial  # pyserial
        ser = serial.Serial(args.port, V.BAUD, timeout=0)
        fd = ser.fileno()
        print(f"serving on {args.port} at {V.BAUD} 8N1", flush=True)
    try:
        FdServer(fd, sim, log).serve()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
