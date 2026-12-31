#!/usr/bin/env python3
"""Persistent serial JSON link to the RP2040 CLI (fw/rp2040/main.py).

Holds the port open, so mpremote cannot use it until close().
"""
import json
import re
import sys
import threading
import time

import serial
from serial.tools import list_ports


def find_port():
    """First Raspberry Pi (RP2040) serial port, or None."""
    return next((p.device for p in list_ports.comports() if p.vid == 0x2E8A), None)


class RP2040Link:
    def __init__(self, port=None, timeout=20.0, probe_timeout=4.0):
        port = port or find_port()
        if not port:
            raise RuntimeError("RP2040 not found (no USB serial device with VID 2e8a)")
        self.timeout = timeout
        self.lock = threading.Lock()
        self.ser = serial.Serial(port, 115200, timeout=0.1, write_timeout=5, exclusive=True)
        try:
            self._connect(probe_timeout)
        except Exception:
            self.ser.close()
            raise

    def _read_json(self, want, timeout):
        """Next JSON object line accepted by want(); echo, tracebacks and banners are skipped."""
        end, buf = time.monotonic() + timeout, b""
        while time.monotonic() < end:
            buf += self.ser.readline()
            if not buf.endswith(b"\n"):
                continue
            line, buf = buf.strip(), b""
            try:
                obj = json.loads(line)
            except ValueError:
                continue
            if isinstance(obj, dict) and want(obj):
                return obj
        raise TimeoutError(f"no reply from RP2040 within {timeout}s")

    def _connect(self, probe_timeout):
        self.ser.reset_input_buffer()
        self.ser.write(b"ping\n")
        try:
            self._read_json(lambda o: "pong" in o, probe_timeout)
            return
        except TimeoutError:
            pass
        # CLI not running (REPL, or left there by mpremote): interrupt, friendly REPL, soft reboot.
        # This re-runs main.py, which reloads the FPGA.
        self.ser.write(b"\r\x03\x03\x02\x04")
        try:
            self._read_json(lambda o: o.get("event") == "soniccam_ready", 15)
        except TimeoutError:
            raise RuntimeError("RP2040 CLI did not start: copy the current fw/rp2040/main.py to the board")

    def cmd(self, line, timeout=None):
        """Send one CLI line, return the reply dict."""
        if any(c < " " for c in line) or not line.strip():
            raise ValueError("command must be one non-empty line without control characters")
        with self.lock:
            self.ser.reset_input_buffer()
            self.ser.write(line.encode() + b"\n")
            return self._read_json(lambda o: "event" not in o, timeout or self.timeout)

    def set_cal(self, cal):
        return self.cmd("cal_set " + json.dumps(cal, separators=(",", ":")))

    def get_cal(self):
        """Stored calibration dict, or None."""
        return self.cmd("cal_get").get("cal")

    def clear_cal(self):
        return self.cmd("cal_clear")

    def close(self):
        self.ser.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


_links = {}
_links_lock = threading.Lock()


def rp2040_exec(py_expr, port=None):
    """Drop-in for soniccam_bringup.rp2040_exec, over one persistent link per port."""
    if py_expr == "main.get_status()":
        line = "status"
    elif py_expr == "main.load_fpga()":
        line = "fpga_load"
    else:
        m = re.fullmatch(r"main\.handle_cmd\('([^']*)'\)", py_expr)
        if not m:
            raise ValueError(f"unsupported expression: {py_expr}")
        line = m.group(1)
    with _links_lock:
        link = _links.get(port) or _links.setdefault(port, RP2040Link(port))
    try:
        return link.cmd(line)
    except (serial.SerialException, TimeoutError):
        with _links_lock:
            _links.pop(port, None)  # unplugged or wedged: reconnect on the next call
        link.close()
        raise


if __name__ == "__main__":
    if sys.argv[1:] == ["--find"]:
        print(find_port() or "")
    else:
        with RP2040Link() as rp:
            print(json.dumps(rp.cmd(" ".join(sys.argv[1:]) or "status"), indent=2))
