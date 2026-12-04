import json
import os
import threading
import time

import fr7_emulator
import fr7_passive_sniffer as S
import lens_sim
from conftest import run_cli
from visca import codec as V


def frames(*items):
    """items: (t_ms, dir, bytes) -> Frames with a 0.5 ms on-wire end time for camera packets."""
    return [S.Frame(t, i, t + (len(raw) * 0.26 if d == "cam" else 0.1), d, raw) for i, (t, d, raw) in enumerate(items)]


def feed_all(an, fs):
    out = []
    for f in fs:
        out += an.feed(f)
    return out


def test_pairs_inquiry_and_measures_latency():
    an = S.Analyzer()
    feed_all(an, frames((0.0, "cam", V.inq_status()), (3.0, "ctl", V.status_reply(0, 3, 0, 0))))
    lat = an.latency["INQ_STATUS"][0]
    assert 1.0 < lat < 2.0          # 3.0 - (0 + 6 bytes * 0.26)


def test_long_command_completion_and_overtake():
    an = S.Analyzer()
    lines = feed_all(an, frames(
        (0, "cam", V.direct(0x4000)), (2, "ctl", V.ack(1)),
        (100, "cam", V.direct(0x1000)), (102, "ctl", V.ack(2)), (103, "ctl", V.completion(1)),
        (900, "ctl", V.completion(2)),
    ))
    assert an.long_durations["DIRECT"] and len(an.long_durations["DIRECT"]) == 2
    assert not an.outstanding and not an.unanswered
    assert any("DIRECT done" in l for l in lines)


def test_instant_command_and_missing_reply():
    an = S.Analyzer()
    feed_all(an, frames(
        (0, "cam", V.zoom_variable(True, 3)), (1, "ctl", V.ack(1)), (1.2, "ctl", V.completion(1)),
        (50, "cam", V.inq_status()),                       # never answered
        (150, "cam", V.inq_status()), (151, "ctl", V.status_reply(0, 3, 1, 0)),
    ))
    assert len(an.unanswered) == 1 and "INQ_STATUS" in an.unanswered[0]
    assert "summary" in an.summary()


def test_quiet_polls_hide_unchanged_answers():
    an = S.Analyzer(quiet_polls=True)
    items = []
    for i in range(10):
        items += [(i * 100.0, "cam", V.inq_status()), (i * 100.0 + 2, "ctl", V.status_reply(0, 3, 0, 0))]
    lines = feed_all(an, frames(*items))
    assert an.suppressed == 9 and len(lines) == 2


def test_replay_of_emulator_log(sim_factory, monkeypatch, capsys, tmp_path):
    path, _ = sim_factory(full_range_s=0.5)
    log = tmp_path / "emu.jsonl"
    code, _ = run_cli(fr7_emulator, ["--port", path, "--scenario", "startup", "init", "direct", "cancel",
                                     "--poll-ms", "30", "--no-color", "--log", str(log)], monkeypatch, capsys)
    assert code == 0
    code, out = run_cli(S, ["--replay", str(log)], monkeypatch, capsys)
    assert code == 0
    assert "INQ_STATUS" in out and "OPTION_UNIT_INITIALIZE" in out
    assert "requests with no reply" not in out


def test_live_taps_on_ptys(monkeypatch, capsys, tmp_path):
    cam_fd, cam_path = lens_sim.open_pty()
    ctl_fd, ctl_path = lens_sim.open_pty()
    out = tmp_path / "live.jsonl"

    def feeder():
        time.sleep(0.3)
        for _ in range(5):
            os.write(cam_fd, V.inq_status())
            time.sleep(0.004)
            os.write(ctl_fd, V.status_reply(0, 3, 0, 0))
            time.sleep(0.1)

    th = threading.Thread(target=feeder, daemon=True)
    th.start()
    code, text = run_cli(S, ["--cam", cam_path, "--ctl", ctl_path, "--duration", "1.2", "--out", str(out)],
                         monkeypatch, capsys)
    th.join()
    os.close(cam_fd)
    os.close(ctl_fd)
    assert code == 0
    recs = [json.loads(l) for l in out.read_text().splitlines()]
    assert recs[0]["type"] == "header"
    dirs = [r["dir"] for r in recs[1:]]
    assert dirs.count("cam") == 5 and dirs.count("ctl") == 5
    assert "polling cycle (STATUS to STATUS)" in text
