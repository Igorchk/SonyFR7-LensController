import pytest

from visca import codec as V


def test_nibbles_roundtrip():
    assert V.nibbles(0x4000, 4) == bytes([0x04, 0x00, 0x00, 0x00])
    assert V.from_nibbles(V.nibbles(0x0C38, 4)) == 0x0C38
    with pytest.raises(ValueError):
        V.nibbles(0x10000, 4)
    with pytest.raises(ValueError):
        V.from_nibbles(bytes([0x01, 0x10]))


@pytest.mark.parametrize("pkt, hexstr", [
    (V.direct(0x2000), "81 01 04 47 02 00 00 00 FF"),
    (V.direct_hrs(0x4000, 0x1000), "81 01 7E 04 48 04 00 00 00 01 00 00 00 FF"),
    (V.direct_move_time(0x140, 0x3000), "81 01 7E 04 49 00 00 00 01 04 00 03 00 00 00 FF"),
    (V.zoom_hrs(True, 0x1FFF), "81 01 7E 04 17 02 01 0F 0F 0F FF"),
    (V.zoom_variable(False, 7), "81 01 04 07 37 FF"),
    (V.option_unit_initialize(), "81 01 04 19 01 FF"),
    (V.cancel(1), "81 21 FF"),
    (V.inq_status(), "81 09 7E 04 4A FF"),
])
def test_builders_match_spec(pkt, hexstr):
    assert V.hexs(pkt) == hexstr


def test_longest_packet_is_16_bytes():
    assert len(V.direct_move_time(0xFFFFFF, 0x4000)) == V.MAX_PACKET


@pytest.mark.parametrize("pkt, name, kind", [
    (V.direct(0x1234), "DIRECT", V.LONG),
    (V.direct_hrs(1, 2), "DIRECT_HRS", V.LONG),
    (V.direct_move_time(3, 4), "DIRECT_MOVE_TIME", V.LONG),
    (V.option_unit_initialize(), "OPTION_UNIT_INITIALIZE", V.LONG),
    (V.zoom_stop(), "ZOOM_STOP", V.INSTANT),
    (V.zoom_standard(True), "ZOOM_STANDARD", V.INSTANT),
    (V.zoom_variable(True, 0), "ZOOM_VARIABLE", V.INSTANT),
    (V.zoom_hrs(False, 5), "ZOOM_HRS", V.INSTANT),
    (V.zoom_hrs_stop(), "ZOOM_HRS_STOP", V.INSTANT),
    (V.set_adjustment(0xABCD), "SET_ADJUSTMENT", V.INSTANT),
    (V.inq_zoom_position(), "INQ_ZOOM_POSITION", V.INQUIRY),
    (V.version_inq(), "VERSION_INQ", V.INQUIRY),
    (V.address_set(), "ADDRESS_SET", V.INTERFACE),
    (V.if_clear(), "IF_CLEAR", V.INTERFACE),
])
def test_decode_command(pkt, name, kind):
    cmd = V.decode_command(pkt)
    assert (cmd.name, cmd.kind, cmd.valid) == (name, kind, True)


@pytest.mark.parametrize("raw", [
    "81 01 04 47 04 00 00 01 FF",            # 4001h
    "81 01 04 47 01 10 00 00 FF",            # non-nibble
    "81 01 04 07 28 FF",                     # variable p=8
    "81 01 7E 04 17 02 07 0F 0F 0F FF",      # HRS 7FFF
    "81 01 04 99 FF",                        # unknown
])
def test_invalid_commands(raw):
    assert not V.decode_command(V.parse_hex(raw)).valid


def test_decode_replies():
    assert V.decode_reply(V.ack(2)).kind == "ack"
    assert V.decode_reply(V.completion(1)).socket == 1
    e = V.decode_reply(V.error(1, V.ERR_NOT_EXECUTABLE))
    assert (e.kind, e.socket, e.code) == ("error", 1, 0x41)
    assert V.decode_reply(V.network_change()).kind == "network_change"
    st = V.decode_status(V.decode_reply(V.status_reply(0, 3, 1, 0)).data)
    assert (st["p"], st["q"], st["s"], st["u"]) == (0, 3, 1, 0)


def test_framer_overflow_and_split():
    f = V.Framer()
    assert f.feed(bytes([0x81, 0x09])) == []
    assert f.feed(bytes([0x04, 0x47, 0xFF, 0x81])) == [(bytes([0x81, 0x09, 0x04, 0x47, 0xFF]), False)]
    frames = f.feed(bytes([0x01] * 20 + [0xFF]))
    assert len(frames) == 1 and frames[0][1] is True
