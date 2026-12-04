"""Run the camera emulator against the reference simulator over a pty."""

import fr7_emulator
from conftest import run_cli

FAST = ["--poll-ms", "30", "--move-ms", "150", "--move-time-10ms", "120",
        "--cancel-after-ms", "100", "--duration-s", "1", "--no-color"]


def test_full_scenario_passes(sim_factory, monkeypatch, capsys):
    path, _ = sim_factory(full_range_s=0.5)
    code, out = run_cli(fr7_emulator, ["--port", path, "--scenario", "full", *FAST], monkeypatch, capsys)
    assert code == 0, out[-3000:]
    assert "0 failed" in out
    assert "0 over 10 ms" in out


def test_standby_keeps_init(sim_factory, monkeypatch, capsys):
    path, _ = sim_factory(full_range_s=0.5)
    code, out = run_cli(fr7_emulator, ["--port", path, "--scenario", "startup", "init", "standby", *FAST],
                        monkeypatch, capsys)
    assert code == 0, out[-3000:]


def test_late_replies_are_flagged(sim_factory, monkeypatch, capsys):
    path, _ = sim_factory(reply_delay_ms=15)
    code, out = run_cli(fr7_emulator, ["--port", path, "--scenario", "startup", "interface", *FAST],
                        monkeypatch, capsys)
    assert code == 1
    assert "reply within 10 ms" in out


def test_failed_init_is_flagged(sim_factory, monkeypatch, capsys):
    path, sim = sim_factory(fail_init=True, full_range_s=0.5)
    code, out = run_cli(fr7_emulator, ["--port", path, "--scenario", "init", *FAST], monkeypatch, capsys)
    assert code == 1
    assert "FAIL] initialized OK" in out
    assert sim.q == 1 and sim.err == 0x0101


def test_motion_refused_before_init(sim_factory, monkeypatch, capsys):
    path, _ = sim_factory()
    code, out = run_cli(fr7_emulator, ["--port", path, "--scenario", "direct", *FAST], monkeypatch, capsys)
    assert code == 1
    assert "precondition: controller initialized" in out
