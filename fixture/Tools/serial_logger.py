#!/usr/bin/env python3
"""
serial_logger.py - read the fixture's sensor stream and save it to CSV.

Reads the ST-LINK virtual COM port (LPUART1, 115200), shows a live summary in
the terminal and writes one CSV per sensor:

    fixture/logs/<date>_<time>/ENC_K.csv     knee encoder
    fixture/logs/<date>_<time>/ENC_M.csv     motor encoder
    fixture/logs/<date>_<time>/IMU.csv       IMU
    fixture/logs/<date>_<time>/tests.csv     on-board [TEST] results
    fixture/logs/<date>_<time>/raw.log       every line, as received
    fixture/logs/<date>_<time>/events.csv    '#' lines (INIT, ZERO, MOTOR_FAULT, ...)

The firmware prints the column names once at start-up ('# ENC_K,t_ms,...').
By default this script resets the board right after opening the port so it
catches them, and ignores every line until '# FIXTURE START' (lines from the
previous run stay in raw.log only). Stop with Ctrl+C (or --seconds N).

Usage:
    python fixture/Tools/serial_logger.py                 reset board, log until Ctrl+C
    python fixture/Tools/serial_logger.py --seconds 30    log for 30 s
    python fixture/Tools/serial_logger.py --no-reset      don't reset (logs from the first line)
    python fixture/Tools/serial_logger.py --raw           print every line, not the summary
    python fixture/Tools/serial_logger.py --port COM5     choose the port yourself
    python fixture/Tools/serial_logger.py --name IMU-L1_baseline1   label the log folder

Needs: pip install pyserial
"""
import argparse
import csv
import datetime as dt
import shutil
import subprocess
import sys
import time
from pathlib import Path

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    sys.exit("pyserial is missing. Run:  python -m pip install pyserial")

BAUD = 115200
ST_VID = 0x0483                      # STMicroelectronics (ST-LINK)

# Used until the board sends its own '# NAME,col,...' header lines (and with --no-reset).
DEFAULT_COLUMNS = {
    "ENC_K": "t_ms,pos_count,angle_mdeg,err,warn,crc_fail,spi_fail,flag_fail".split(","),
    "ENC_M": "time_ms,pos_counts,turns,joint_deg,joint_speed_degs,joint_accel_degs2,rpm,index_errors".split(","),
    "IMU":   "t_ms,ax_mg,ay_mg,az_mg,gx_mdps,gy_mdps,gz_mdps,temp_mC,bus_errors".split(","),
}

SCRIPT_DIR = Path(__file__).resolve().parent
LOG_ROOT = SCRIPT_DIR.parent / "logs"           # fixture/logs


# ---------------------------------------------------------------------------- port

def find_port():
    ports = list(serial.tools.list_ports.comports())
    st = [p for p in ports if p.vid == ST_VID]
    if len(st) == 1:
        return st[0].device
    if not st:
        names = ", ".join(p.device for p in ports) or "none"
        sys.exit(f"No ST-LINK serial port found (ports seen: {names}). "
                 "Is the board plugged in? Or pass --port COMx.")
    sys.exit("More than one ST-LINK port: " + ", ".join(p.device for p in st)
             + ". Pass --port COMx.")


def reset_board():
    cli = shutil.which("STM32_Programmer_CLI")
    if cli is None:
        print("# (STM32_Programmer_CLI not on PATH: press the black RESET button now)")
        return
    r = subprocess.run([cli, "-c", "port=SWD", "-rst"], capture_output=True, text=True)
    if r.returncode != 0:
        print("# (reset failed, press the black RESET button)\n" + r.stdout[-400:])


# ---------------------------------------------------------------------------- logging

class Logger:
    def __init__(self, folder: Path, wait_for_start: bool = True):
        self.folder = folder
        folder.mkdir(parents=True, exist_ok=True)
        self.raw = open(folder / "raw.log", "w", encoding="utf-8", newline="")
        self.events_f = open(folder / "events.csv", "w", encoding="utf-8", newline="")
        self.events = csv.writer(self.events_f)
        self.events.writerow(["pc_time_s", "line"])
        self.tests_f = open(folder / "tests.csv", "w", encoding="utf-8", newline="")
        self.tests = csv.writer(self.tests_f)
        self.tests.writerow(["pc_time_s", "req", "name", "measured", "min", "max", "unit", "result"])
        self.columns = {k: list(v) for k, v in DEFAULT_COLUMNS.items()}
        self.files = {}            # name -> (file, writer)
        self.count = {}            # name -> rows
        self.latest = {}           # name -> dict of last row
        self.bad_lines = 0
        self.started = not wait_for_start   # ignore everything until '# FIXTURE START'
        self.skipped = 0
        self.t0 = time.monotonic()

    def _writer(self, name):
        if name not in self.files:
            f = open(self.folder / f"{name}.csv", "w", encoding="utf-8", newline="")
            w = csv.writer(f)
            w.writerow(self.columns.get(name, []))
            self.files[name] = (f, w)
            self.count[name] = 0
        return self.files[name][1]

    def handle(self, line: str):
        t = time.monotonic() - self.t0
        self.raw.write(f"{t:.3f}\t{line}\n")

        # Lines from before the reset belong to the previous run: keep them in raw.log only.
        if not self.started:
            if "FIXTURE START" in line:
                self.started = True
            else:
                self.skipped += 1
                return "skipped", line

        # On-board test results: "[TEST] REQ NAME measured min max unit RESULT"
        if line.startswith("[TEST]"):
            p = line.split()
            if len(p) == 8:
                self.tests.writerow([f"{t:.3f}"] + p[1:])
                return "test", line

        if line.startswith("#"):
            body = line[1:].strip()
            head = body.split(",")
            # Column-name line, e.g. "# ENC_K,t_ms,pos_count,..."
            if len(head) > 2 and head[0] in DEFAULT_COLUMNS and head[0] not in self.files:
                self.columns[head[0]] = head[1:]
            else:
                self.events.writerow([f"{t:.3f}", body])
            return "event", body

        parts = line.split(",")
        name = parts[0]
        if name in self.columns and len(parts) - 1 == len(self.columns[name]):
            self._writer(name).writerow(parts[1:])
            self.count[name] += 1
            self.latest[name] = dict(zip(self.columns[name], parts[1:]))
            return "data", name

        if line.strip():
            self.bad_lines += 1           # test detail lines, cut-off lines, noise
        return "other", line

    def close(self):
        for f, _ in self.files.values():
            f.close()
        self.tests_f.close()
        self.events_f.close()
        self.raw.close()


# ---------------------------------------------------------------------------- display

def num(d, key, scale=1.0, fmt="{:.2f}"):
    try:
        return fmt.format(float(d[key]) * scale)
    except (KeyError, ValueError):
        return "-"


def summary(log: Logger) -> str:
    out = []
    k = log.latest.get("ENC_K")
    if k:
        out.append(f"KNEE {num(k,'angle_mdeg',0.001)} deg pos {k.get('pos_count','-')} "
                   f"fail {k.get('crc_fail','-')}/{k.get('spi_fail','-')}/{k.get('flag_fail','-')}")
    m = log.latest.get("ENC_M")
    if m:
        out.append(f"MOTOR {num(m,'joint_deg')} deg {num(m,'rpm')} rpm idx_err {m.get('index_errors','-')}")
    i = log.latest.get("IMU")
    if i:
        out.append(f"IMU a {i.get('ax_mg','-')},{i.get('ay_mg','-')},{i.get('az_mg','-')} mg "
                   f"g {num(i,'gx_mdps',0.001,'{:.1f}')},{num(i,'gy_mdps',0.001,'{:.1f}')},"
                   f"{num(i,'gz_mdps',0.001,'{:.1f}')} dps "
                   f"T {num(i,'temp_mC',0.001,'{:.1f}')} C")
    rows = " ".join(f"{n}:{c}" for n, c in sorted(log.count.items()))
    return " | ".join(out) + f" | rows {rows}" if out else "waiting for data..."


# ---------------------------------------------------------------------------- main

def main():
    ap = argparse.ArgumentParser(description="Log the fixture sensor stream to CSV.")
    ap.add_argument("--port", help="COM port (default: find the ST-LINK)")
    ap.add_argument("--seconds", type=float, default=0, help="stop after N seconds (0 = Ctrl+C)")
    ap.add_argument("--no-reset", action="store_true", help="don't reset the board at start")
    ap.add_argument("--raw", action="store_true", help="print every line instead of the summary")
    ap.add_argument("--name", default="", help="text added to the folder name, e.g. IMU-L1_baseline1")
    args = ap.parse_args()

    port = args.port or find_port()
    stamp = dt.datetime.now().strftime("%Y-%m-%d_%H%M%S")
    folder = LOG_ROOT / (stamp + (f"_{args.name}" if args.name else ""))

    try:
        ser = serial.Serial(port, BAUD, timeout=0.1)
    except serial.SerialException as e:
        sys.exit(f"Can't open {port}: {e}\nClose PuTTY / any other serial terminal using it.")

    log = Logger(folder, wait_for_start=not args.no_reset)
    print(f"# Port {port} @ {BAUD}. Saving to {folder}")
    print("# Ctrl+C to stop.")

    ser.reset_input_buffer()
    if not args.no_reset:
        reset_board()

    buf = b""
    last_show = 0.0
    start = time.monotonic()
    try:
        while True:
            if args.seconds and time.monotonic() - start >= args.seconds:
                break
            buf += ser.read(ser.in_waiting or 1)
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode("utf-8", errors="replace").strip("\r\n ")
                kind, info = log.handle(line)
                if args.raw:
                    print(line)
                elif kind in ("event", "other", "test"):
                    if line:
                        print("\r" + " " * 150 + "\r" + line)   # clear summary, print line
            now = time.monotonic()
            if not args.raw and now - last_show > 0.25:
                print("\r" + summary(log)[:150].ljust(150), end="", flush=True)
                last_show = now
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
        log.close()

    secs = time.monotonic() - start
    print("\n\n# Stopped after {:.1f} s".format(secs))
    for name, c in sorted(log.count.items()):
        print(f"#   {name:6s} {c:7d} rows  ({c / secs:5.1f} per s)  -> {folder / (name + '.csv')}")
    if not log.count:
        print("#   no sensor lines received. Check the board printed '# FIXTURE START' "
              "(try --raw), the baud rate and that nothing else has the port open.")
    if log.bad_lines:
        print(f"#   {log.bad_lines} other lines (test details, cut-off lines) are in raw.log")
    if log.skipped:
        print(f"#   {log.skipped} lines from before the reset ignored (kept in raw.log)")


if __name__ == "__main__":
    main()