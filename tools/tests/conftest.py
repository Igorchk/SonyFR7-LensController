import os
import sys
import threading
from pathlib import Path

import pytest

TOOLS = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(TOOLS))

import lens_sim  # noqa: E402


@pytest.fixture
def sim_factory():
    """Start a LensSim on a pty; returns (path, sim). Servers are stopped at teardown."""
    servers = []

    def start(**cfg):
        fd, path = lens_sim.open_pty()
        sim = lens_sim.LensSim(lens_sim.SimConfig(**cfg))
        srv = lens_sim.FdServer(fd, sim)
        th = threading.Thread(target=srv.serve, kwargs={"boot_delay_s": 0.05}, daemon=True)
        th.start()
        servers.append((srv, th, fd))
        return path, sim

    yield start
    for srv, th, fd in servers:
        srv.stop_event.set()
        th.join(timeout=1)
        os.close(fd)


def run_cli(module, argv, monkeypatch, capsys):
    monkeypatch.setattr(sys, "argv", [module.__file__, *argv])
    code = module.main()
    return code, capsys.readouterr().out
