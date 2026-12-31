"""Real firmware code (MicroPython modules stubbed) behind a pty, driven by the host link."""
import json
import os
import pty
import runpy
import select
import sys
import threading
import tty
import types
from pathlib import Path
from unittest import mock

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "host"))
pytest.importorskip("serial")
import soniccam_link  # noqa: E402

FW = str(ROOT / "fw/rp2040/main.py")


def stubs():
    rp2 = types.SimpleNamespace(asm_pio=lambda **k: lambda f: f, PIO=mock.MagicMock())
    return {"rp2": rp2, "machine": mock.MagicMock()}


@pytest.fixture
def fw(tmp_path):
    import time
    with mock.patch.dict(sys.modules, stubs()), \
            mock.patch.multiple(time, create=True, ticks_ms=lambda: 0, sleep_ms=lambda n: None):
        g = runpy.run_path(FW, run_name="main")  # returns: import must not enter the CLI
    g = g["handle_cmd"].__globals__
    g["CAL_PATH"] = str(tmp_path / "calibration.json")
    return g


def test_boot_runs_cli_and_ctrl_c_escapes(capsys):
    import time
    poller = mock.MagicMock()
    poller.poll.side_effect = KeyboardInterrupt
    with mock.patch.dict(sys.modules, stubs()), mock.patch.object(select, "poll", lambda: poller), \
            mock.patch.multiple(time, create=True, ticks_ms=lambda: 0, sleep_ms=lambda n: None):
        with pytest.raises(KeyboardInterrupt):
            runpy.run_path(FW, run_name="__main__")
    assert "soniccam_ready" in capsys.readouterr().out


def device(fd, fw, at_repl):
    buf = b""
    while True:
        try:
            data = os.read(fd, 4096)
        except OSError:
            return
        buf += data
        if at_repl:
            if b"\x04" in buf:
                at_repl, buf = False, b""
                os.write(fd, b'MPY: soft reboot\r\n{"event": "soniccam_ready"}\r\n')
            continue
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            res = fw["handle_cmd"](line.decode())
            if res is not None:
                os.write(fd, json.dumps(res).encode() + b"\r\n")


@pytest.mark.parametrize("at_repl", [False, True])
def test_link(fw, at_repl):
    master, slave = pty.openpty()
    tty.setraw(slave)
    threading.Thread(target=device, args=(master, fw, at_repl), daemon=True).start()
    with soniccam_link.RP2040Link(os.ttyname(slave), probe_timeout=0.3) as rp:
        assert rp.get_cal() is None
        cal = {"version": 1, "gain": [[1.0, 0.0]] * 640, "note": "a b"}
        assert rp.set_cal(cal)["ok"]
        assert rp.get_cal() == cal
        assert rp.cmd("cal_set [1]")["error"] == "cal_bad_json"
        assert rp.set_cal({"x": "y" * 20000})["error"] == "cal_too_large"
        assert rp.get_cal() == cal  # rejected writes keep the old file
        assert rp.clear_cal()["ok"] and rp.get_cal() is None
        with pytest.raises(ValueError):
            rp.cmd("status\n\x04")


def test_exec_translation():
    fake = mock.Mock()
    with mock.patch.dict(soniccam_link._links, {"p": fake}):
        for expr, line in [("main.get_status()", "status"), ("main.load_fpga()", "fpga_load"),
                           ("main.handle_cmd('stream_start 0 2')", "stream_start 0 2")]:
            soniccam_link.rp2040_exec(expr, "p")
            fake.cmd.assert_called_with(line)
        with pytest.raises(ValueError):
            soniccam_link.rp2040_exec("os.remove('x')", "p")
