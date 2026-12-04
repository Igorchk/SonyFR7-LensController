"""VISCA codec for the Sony ILME-FR7 3rd-party lens controller protocol.

Single source of truth for packet bytes, shared by the camera emulator, the
passive sniffer, the lens simulator and the tests.

Reference: Sony "Developer Guide for 3rd Party Lens Controller" V1.00 (DG),
summarised in the sony-fr7-lens-controller skill (visca-protocol-spec.md).
"""

from __future__ import annotations

from dataclasses import dataclass, field

BAUD = 38400
TERMINATOR = 0xFF
MAX_PACKET = 16

CAM_HEADER = 0x81      # camera -> lens controller (address 1)
REPLY_HEADER = 0x90    # lens controller -> camera
BROADCAST = 0x88

POS_WIDE = 0x0000
POS_TELE = 0x4000
HRS_SPEED_MAX = 0x7FFE

# Error codes carried in 90 6z ee FF
ERR_LENGTH = 0x01
ERR_SYNTAX = 0x02
ERR_BUFFER_FULL = 0x03
ERR_CANCELED = 0x04
ERR_NO_SOCKET = 0x05
ERR_NOT_EXECUTABLE = 0x41

ERROR_NAMES = {
    ERR_LENGTH: "message length error",
    ERR_SYNTAX: "syntax error",
    ERR_BUFFER_FULL: "command buffer full",
    ERR_CANCELED: "command canceled",
    ERR_NO_SOCKET: "no socket",
    ERR_NOT_EXECUTABLE: "command not executable",
}

Q_NAMES = {0: "uninitialized", 1: "init failed/canceled", 2: "initializing", 3: "initialized"}
U_NAMES = {0: "none", 1: "system error", 2: "rotation error"}


# --------------------------------------------------------------------------
# helpers
# --------------------------------------------------------------------------

def nibbles(value: int, count: int) -> bytes:
    """Encode value as `count` nibble bytes (0n), most significant first."""
    if value < 0 or value >= 16 ** count:
        raise ValueError(f"value {value:#x} does not fit in {count} nibbles")
    return bytes((value >> (4 * (count - 1 - i))) & 0x0F for i in range(count))


def from_nibbles(data: bytes) -> int:
    """Decode nibble bytes (0n 0n ...) MS first. Raises ValueError on a byte > 0x0F."""
    value = 0
    for b in data:
        if b > 0x0F:
            raise ValueError(f"byte {b:#04x} is not a nibble")
        value = (value << 4) | b
    return value


def hexs(data: bytes) -> str:
    return " ".join(f"{b:02X}" for b in data)


def parse_hex(text: str) -> bytes:
    return bytes(int(tok, 16) for tok in text.replace(",", " ").split())


# --------------------------------------------------------------------------
# camera -> controller packet builders
# --------------------------------------------------------------------------

def address_set() -> bytes:
    return bytes([BROADCAST, 0x30, 0x01, TERMINATOR])


def if_clear() -> bytes:
    return bytes([CAM_HEADER, 0x01, 0x00, 0x01, TERMINATOR])


def if_clear_broadcast() -> bytes:
    return bytes([BROADCAST, 0x01, 0x00, 0x01, TERMINATOR])


def cancel(socket: int) -> bytes:
    if not 0 <= socket <= 0x0F:
        raise ValueError("socket must be a nibble")
    return bytes([CAM_HEADER, 0x20 | socket, TERMINATOR])


def version_inq() -> bytes:
    return bytes([CAM_HEADER, 0x09, 0x00, 0x02, TERMINATOR])


def option_unit_initialize() -> bytes:
    return bytes([CAM_HEADER, 0x01, 0x04, 0x19, 0x01, TERMINATOR])


def zoom_stop() -> bytes:
    return bytes([CAM_HEADER, 0x01, 0x04, 0x07, 0x00, TERMINATOR])


def zoom_standard(tele: bool) -> bytes:
    return bytes([CAM_HEADER, 0x01, 0x04, 0x07, 0x02 if tele else 0x03, TERMINATOR])


def zoom_variable(tele: bool, p: int) -> bytes:
    if not 0 <= p <= 7:
        raise ValueError("variable speed p must be 0..7")
    return bytes([CAM_HEADER, 0x01, 0x04, 0x07, (0x20 if tele else 0x30) | p, TERMINATOR])


def zoom_hrs(tele: bool, speed: int) -> bytes:
    if not 0 <= speed <= HRS_SPEED_MAX:
        raise ValueError("HRS speed must be 0000..7FFE")
    return bytes([CAM_HEADER, 0x01, 0x7E, 0x04, 0x17, 0x02 if tele else 0x03]) + nibbles(speed, 4) + bytes([TERMINATOR])


def zoom_hrs_stop() -> bytes:
    return bytes([CAM_HEADER, 0x01, 0x7E, 0x04, 0x17, 0x00, 0x00, 0x00, 0x00, 0x00, TERMINATOR])


def direct(pos: int) -> bytes:
    _check_pos(pos)
    return bytes([CAM_HEADER, 0x01, 0x04, 0x47]) + nibbles(pos, 4) + bytes([TERMINATOR])


def direct_hrs(speed: int, pos: int) -> bytes:
    _check_pos(pos)
    if not 0 <= speed <= HRS_SPEED_MAX:
        raise ValueError("HRS speed must be 0000..7FFE")
    return bytes([CAM_HEADER, 0x01, 0x7E, 0x04, 0x48]) + nibbles(speed, 4) + nibbles(pos, 4) + bytes([TERMINATOR])


def direct_move_time(time_10ms: int, pos: int) -> bytes:
    _check_pos(pos)
    return bytes([CAM_HEADER, 0x01, 0x7E, 0x04, 0x49]) + nibbles(time_10ms, 6) + nibbles(pos, 4) + bytes([TERMINATOR])


def set_operation_mode(mode: int) -> bytes:
    return bytes([CAM_HEADER, 0x01, 0x7E, 0x04, 0x59, mode, TERMINATOR])


def set_reverse(value: int) -> bytes:
    return bytes([CAM_HEADER, 0x01, 0x7E, 0x04, 0x5A, value, TERMINATOR])


def set_indication(value: int) -> bytes:
    return bytes([CAM_HEADER, 0x01, 0x7E, 0x04, 0x51, value, TERMINATOR])


def set_adjustment(value: int) -> bytes:
    return bytes([CAM_HEADER, 0x01, 0x7E, 0x04, 0x4D]) + nibbles(value, 4) + bytes([TERMINATOR])


def inq_zoom_position() -> bytes:
    return bytes([CAM_HEADER, 0x09, 0x04, 0x47, TERMINATOR])


def inq_status() -> bytes:
    return bytes([CAM_HEADER, 0x09, 0x7E, 0x04, 0x4A, TERMINATOR])


def inq_error_code() -> bytes:
    return bytes([CAM_HEADER, 0x09, 0x7E, 0x04, 0x4C, TERMINATOR])


def inq_operation_mode() -> bytes:
    return bytes([CAM_HEADER, 0x09, 0x7E, 0x04, 0x59, TERMINATOR])


def inq_reverse() -> bytes:
    return bytes([CAM_HEADER, 0x09, 0x7E, 0x04, 0x5A, TERMINATOR])


def inq_indication() -> bytes:
    return bytes([CAM_HEADER, 0x09, 0x7E, 0x04, 0x51, TERMINATOR])


def inq_adjustment() -> bytes:
    return bytes([CAM_HEADER, 0x09, 0x7E, 0x04, 0x4D, TERMINATOR])


def _check_pos(pos: int) -> None:
    if not POS_WIDE <= pos <= POS_TELE:
        raise ValueError("position must be 0000..4000")


# --------------------------------------------------------------------------
# controller -> camera reply builders (used by the simulator)
# --------------------------------------------------------------------------

def ack(socket: int) -> bytes:
    return bytes([REPLY_HEADER, 0x40 | socket, TERMINATOR])


def completion(socket: int) -> bytes:
    return bytes([REPLY_HEADER, 0x50 | socket, TERMINATOR])


def error(socket: int, code: int) -> bytes:
    return bytes([REPLY_HEADER, 0x60 | socket, code, TERMINATOR])


def inquiry_reply(data: bytes) -> bytes:
    return bytes([REPLY_HEADER, 0x50]) + bytes(data) + bytes([TERMINATOR])


def network_change() -> bytes:
    return bytes([REPLY_HEADER, 0x38, TERMINATOR])


def status_reply(p: int, q: int, s: int, u: int) -> bytes:
    return inquiry_reply(bytes([(p << 4) | q, s, u]))


def position_reply(pos: int) -> bytes:
    return inquiry_reply(nibbles(pos, 4))


# --------------------------------------------------------------------------
# classification / decoding
# --------------------------------------------------------------------------

# Command kinds, used for exclusivity and socket handling.
INSTANT = "instant"      # ACK + Completion immediately (speed zoom, stop, settings)
LONG = "long"            # ACK now, Completion on arrival (DIRECT*, INITIALIZE)
INQUIRY = "inquiry"      # 90 50 data FF, no ACK
INTERFACE = "interface"  # Address Set, IF_Clear, Cancel


@dataclass
class Command:
    """A decoded camera -> controller packet."""
    raw: bytes
    name: str
    kind: str
    params: dict = field(default_factory=dict)
    valid: bool = True           # False -> controller must answer syntax error
    error: str = ""

    def describe(self) -> str:
        if not self.valid:
            return f"{self.name} [INVALID: {self.error}]"
        if self.params:
            args = ", ".join(f"{k}={_fmt_param(k, v)}" for k, v in self.params.items())
            return f"{self.name}({args})"
        return self.name


def _fmt_param(key: str, value) -> str:
    if isinstance(value, bool):
        return "tele" if value else "wide"
    if key in ("pos", "speed", "value"):
        return f"{value:04X}h"
    if key == "time_10ms":
        return f"{value} ({value * 10} ms)"
    return str(value)


def decode_command(raw: bytes) -> Command:
    """Decode a complete camera->controller frame (including FF)."""
    body = bytes(raw[:-1]) if raw and raw[-1] == TERMINATOR else bytes(raw)
    if len(raw) > MAX_PACKET:
        return Command(raw, "OVERLONG", INTERFACE, valid=False, error="longer than 16 bytes")
    if len(body) < 2:
        return Command(raw, "RUNT", INTERFACE, valid=False, error="too short")
    hdr = body[0]

    if hdr == BROADCAST:
        if body[1:] == bytes([0x30, 0x01]):
            return Command(raw, "ADDRESS_SET", INTERFACE)
        if body[1:] == bytes([0x01, 0x00, 0x01]):
            return Command(raw, "IF_CLEAR_BCAST", INTERFACE)
        return Command(raw, "BROADCAST_UNKNOWN", INTERFACE, valid=False, error="unknown broadcast")

    if hdr != CAM_HEADER:
        return Command(raw, f"FOREIGN_HEADER_{hdr:02X}", INTERFACE, valid=False, error="not addressed to us")

    if len(body) == 2 and (body[1] & 0xF0) == 0x20:
        return Command(raw, "CANCEL", INTERFACE, {"socket": body[1] & 0x0F})

    cat = body[1:]
    try:
        return _decode_body(raw, cat)
    except ValueError as exc:  # bad nibble
        return Command(raw, "SYNTAX", INTERFACE, valid=False, error=str(exc))


def _decode_body(raw: bytes, cat: bytes) -> Command:
    def bad(name, kind, why):
        return Command(raw, name, kind, valid=False, error=why)

    # --- interface ---
    if cat == bytes([0x01, 0x00, 0x01]):
        return Command(raw, "IF_CLEAR", INTERFACE)
    if cat == bytes([0x09, 0x00, 0x02]):
        return Command(raw, "VERSION_INQ", INQUIRY)

    # --- zoom (04 xx) ---
    if cat[:2] == bytes([0x01, 0x04]):
        op = cat[2:]
        if op == bytes([0x19, 0x01]):
            return Command(raw, "OPTION_UNIT_INITIALIZE", LONG)
        if len(op) == 2 and op[0] == 0x07:
            p = op[1]
            if p == 0x00:
                return Command(raw, "ZOOM_STOP", INSTANT)
            if p in (0x02, 0x03):
                return Command(raw, "ZOOM_STANDARD", INSTANT, {"dir": p == 0x02})
            if (p & 0xF0) in (0x20, 0x30):
                speed = p & 0x0F
                if speed > 7:
                    return bad("ZOOM_VARIABLE", INSTANT, f"speed {speed} > 7")
                return Command(raw, "ZOOM_VARIABLE", INSTANT, {"dir": (p & 0xF0) == 0x20, "p": speed})
            return bad("ZOOM_07", INSTANT, f"unknown zoom byte {p:02X}")
        if len(op) == 5 and op[0] == 0x47:
            pos = from_nibbles(op[1:5])
            if pos > POS_TELE:
                return bad("DIRECT", LONG, f"pos {pos:04X}h > 4000h")
            return Command(raw, "DIRECT", LONG, {"pos": pos})
        return bad("ZOOM_UNKNOWN", INSTANT, "unknown 01 04 command")

    if cat[:3] == bytes([0x01, 0x7E, 0x04]):
        op = cat[3:]
        code = op[0] if op else None
        args = op[1:]
        if code == 0x17 and len(args) == 5:
            d = args[0]
            speed = from_nibbles(args[1:5])
            if d == 0x00 and speed == 0:
                return Command(raw, "ZOOM_HRS_STOP", INSTANT)
            if d not in (0x02, 0x03):
                return bad("ZOOM_HRS", INSTANT, f"bad direction {d:02X}")
            if speed > HRS_SPEED_MAX:
                return bad("ZOOM_HRS", INSTANT, f"speed {speed:04X}h > 7FFEh")
            return Command(raw, "ZOOM_HRS", INSTANT, {"dir": d == 0x02, "speed": speed})
        if code == 0x48 and len(args) == 8:
            speed, pos = from_nibbles(args[:4]), from_nibbles(args[4:])
            if speed > HRS_SPEED_MAX:
                return bad("DIRECT_HRS", LONG, f"speed {speed:04X}h > 7FFEh")
            if pos > POS_TELE:
                return bad("DIRECT_HRS", LONG, f"pos {pos:04X}h > 4000h")
            return Command(raw, "DIRECT_HRS", LONG, {"speed": speed, "pos": pos})
        if code == 0x49 and len(args) == 10:
            t, pos = from_nibbles(args[:6]), from_nibbles(args[6:])
            if pos > POS_TELE:
                return bad("DIRECT_MOVE_TIME", LONG, f"pos {pos:04X}h > 4000h")
            return Command(raw, "DIRECT_MOVE_TIME", LONG, {"time_10ms": t, "pos": pos})
        if code in (0x59, 0x5A, 0x51) and len(args) == 1:
            name = {0x59: "SET_OPERATION_MODE", 0x5A: "SET_REVERSE", 0x51: "SET_INDICATION"}[code]
            v = from_nibbles(args)
            return Command(raw, name, INSTANT, {"value": v})
        if code == 0x4D and len(args) == 4:
            return Command(raw, "SET_ADJUSTMENT", INSTANT, {"value": from_nibbles(args)})
        return bad("CMD_7E04_UNKNOWN", INSTANT, "unknown 01 7E 04 command")

    # --- inquiries ---
    if cat == bytes([0x09, 0x04, 0x47]):
        return Command(raw, "INQ_ZOOM_POSITION", INQUIRY)
    if cat[:3] == bytes([0x09, 0x7E, 0x04]) and len(cat) == 4:
        names = {0x4A: "INQ_STATUS", 0x4C: "INQ_ERROR_CODE", 0x59: "INQ_OPERATION_MODE",
                 0x5A: "INQ_REVERSE", 0x51: "INQ_INDICATION", 0x4D: "INQ_ADJUSTMENT"}
        if cat[3] in names:
            return Command(raw, names[cat[3]], INQUIRY)
    if cat[:1] == bytes([0x09]):
        return bad("INQ_UNKNOWN", INQUIRY, "unknown inquiry")
    return bad("UNKNOWN", INSTANT, "unknown command")


@dataclass
class Reply:
    """A decoded controller -> camera packet."""
    raw: bytes
    kind: str              # ack | completion | inquiry | error | network_change | address_set | if_clear_bcast | unknown
    socket: int = 0
    code: int = 0          # error code for kind == error
    data: bytes = b""      # payload for kind == inquiry

    def describe(self, request: Command | None = None) -> str:
        if self.kind == "ack":
            return f"ACK socket {self.socket}"
        if self.kind == "completion":
            return f"COMPLETION socket {self.socket}"
        if self.kind == "error":
            return f"ERROR socket {self.socket}: {ERROR_NAMES.get(self.code, f'code {self.code:02X}')}"
        if self.kind == "network_change":
            return "NETWORK CHANGE"
        if self.kind == "address_set":
            return f"ADDRESS SET reply (next address {self.data[0] if self.data else '?'})"
        if self.kind == "if_clear_bcast":
            return "IF_CLEAR broadcast (passed through)"
        if self.kind == "inquiry":
            return "REPLY " + describe_inquiry_data(self.data, request)
        return f"UNKNOWN {hexs(self.raw)}"


def decode_reply(raw: bytes) -> Reply:
    if len(raw) < 3 or raw[-1] != TERMINATOR:
        return Reply(raw, "unknown")
    hdr, b1 = raw[0], raw[1]
    if hdr == BROADCAST and raw[1:3] == bytes([0x30, 0x02]):
        return Reply(raw, "address_set", data=bytes([raw[2]]))
    if hdr == BROADCAST and bytes(raw) == if_clear_broadcast():
        return Reply(raw, "if_clear_bcast")
    if hdr != REPLY_HEADER:
        return Reply(raw, "unknown")
    if len(raw) == 3 and b1 == 0x38:
        return Reply(raw, "network_change")
    kind_nib, sock = b1 & 0xF0, b1 & 0x0F
    if kind_nib == 0x40 and len(raw) == 3:
        return Reply(raw, "ack", sock)
    if kind_nib == 0x50 and len(raw) == 3:
        return Reply(raw, "completion", sock)
    if kind_nib == 0x50 and len(raw) > 3 and sock == 0:
        return Reply(raw, "inquiry", 0, data=bytes(raw[2:-1]))
    if kind_nib == 0x60 and len(raw) == 4:
        return Reply(raw, "error", sock, code=raw[2])
    return Reply(raw, "unknown")


def decode_status(data: bytes) -> dict:
    """OPTION UNIT STATUS payload pq rs tu -> dict."""
    if len(data) != 3:
        raise ValueError(f"status payload must be 3 bytes, got {len(data)}")
    return {"p": data[0] >> 4, "q": data[0] & 0x0F, "r": data[1] >> 4, "s": data[1] & 0x0F,
            "t": data[2] >> 4, "u": data[2] & 0x0F}


def describe_status(st: dict) -> str:
    text = f"p={st['p']} q={st['q']}({Q_NAMES.get(st['q'], '?')}) s={st['s']}({'moving' if st['s'] else 'stopped'}) u={st['u']}({U_NAMES.get(st['u'], '?')})"
    if st["q"] == 3 and st["p"] == 0:
        text += "  => 'Lens controller ready'"
    return text


def describe_inquiry_data(data: bytes, request: Command | None) -> str:
    name = request.name if request else ""
    try:
        if name == "INQ_STATUS" or (not name and len(data) == 3):
            return "STATUS " + describe_status(decode_status(data))
        if name in ("INQ_ZOOM_POSITION", "INQ_ERROR_CODE", "INQ_ADJUSTMENT") or (not name and len(data) == 4):
            label = {"INQ_ERROR_CODE": "ERROR_CODE", "INQ_ADJUSTMENT": "ADJUSTMENT"}.get(name, "ZOOM_POSITION")
            return f"{label} {from_nibbles(data):04X}h"
        if name in ("INQ_OPERATION_MODE", "INQ_REVERSE", "INQ_INDICATION"):
            v = from_nibbles(data)
            extra = {2: " (On)", 3: " (Off)"}.get(v, "") if name != "INQ_OPERATION_MODE" else ""
            return f"{name[4:]} {v}{extra}"
        if name == "VERSION_INQ" and len(data) == 7:
            return (f"VERSION vendor={data[0]:02X}{data[1]:02X} model={data[2]:02X}{data[3]:02X} "
                    f"rom={data[4]:02X}{data[5]:02X} sockets={data[6]}")
    except ValueError as exc:
        return f"MALFORMED ({exc}) {hexs(data)}"
    return hexs(data)


# --------------------------------------------------------------------------
# framing
# --------------------------------------------------------------------------

class Framer:
    """Accumulates bytes into FF-terminated frames.

    feed() returns a list of (frame_bytes, overflow) tuples. A frame longer
    than MAX_PACKET is returned with overflow=True once its FF arrives.
    """

    def __init__(self, max_len: int = MAX_PACKET):
        self.buf = bytearray()
        self.max_len = max_len
        self.overflow = False

    def feed(self, data: bytes) -> list[tuple[bytes, bool]]:
        out = []
        for b in data:
            if len(self.buf) >= self.max_len and b != TERMINATOR:
                self.overflow = True
                self.buf.append(b)
                continue
            self.buf.append(b)
            if b == TERMINATOR:
                out.append((bytes(self.buf), self.overflow or len(self.buf) > self.max_len))
                self.buf.clear()
                self.overflow = False
        return out

    def pending(self) -> bytes:
        return bytes(self.buf)
