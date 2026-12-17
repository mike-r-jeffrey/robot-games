#!/usr/bin/env python3
"""
robot_logger.py - run on the Mac while it is joined to the GL-SFT1200-129 network.

- Lists robots as they come online (they announce READY every 2 s).
- Type commands and press Enter:
    start      new run: opens new CSV files, then starts ALL robots together
    calibrate  calibration run: robots at their start positions, facing each
               other. ~64 s of still beacon tests, then each robot in turn
               drives into the combat zone and back. Saved as cal_*.csv
    stop       stop all robots now
    reset      restart all robots (they come back to READY, white LED)
    ping       ask every robot for its state and code version
    status     show robots seen so far
    update     send new code to all waiting/halted robots over Wi-Fi (see below)
    quit       close files and exit
- Saves each run in a "runs" folder next to this script:
    run_YYYYMMDD_HHMMSS_data.csv    one row per robot per 50 ms cycle
    run_YYYYMMDD_HHMMSS_events.csv  READY, START, END, HALT, etc.

Usage (on the office Mac, use the built-in Python: the firewall blocks others):
        /usr/bin/python3 robot_logger.py
        /usr/bin/python3 robot_logger.py --broadcast 192.168.8.255   (default for GL.iNet)

If no robots appear, the macOS firewall is probably blocking incoming messages
to the Python you used.

Updating the robots' code over Wi-Fi ("update"):
  1. In the Arduino IDE: Sketch > Export Compiled Binary. This writes
     ROBOTS/build/<board>/ROBOTS.ino.bin next to the sketch.
     (Or compile with arduino-cli using --export-binaries.)
  2. In the logger, type "update". It finds the newest ROBOTS.ino.bin, asks you
     to confirm, serves it on port 8000, and tells the robots to download it.
     Each robot turns cyan, installs it, restarts and announces READY with the
     new version.
  Robots must be waiting (white) or halted (blue), not running.
  Each robot keeps its own stored ID, so one file updates both.
"""

import argparse
import csv
import datetime
import glob
import http.server
import os
import socket
import threading
import time

LOG_PORT = 4210      # robots -> Mac
COMMAND_PORT = 4211  # Mac -> robots
FIRMWARE_PORT = 8000 # robots download new code from the Mac on this port
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))

DATA_HEADER = [
    "mac_time_s", "robot_ip", "robot_id", "robot_t_ms",
    "dn1", "dn2", "dn3", "dn4", "dn5", "on_target",
    "ir_forward", "ir_back_left", "ir_back_right",
    "signal", "action", "demand_left_cps", "demand_right_cps",
    "x_mm", "phase",
]
DATA_FIELDS = 18  # fields in a robot's D line (D + 17 values)
EVENT_HEADER = ["mac_time_s", "robot_ip", "robot_id", "robot_t_ms", "event"]


class Logger:
    def __init__(self, broadcast_ip, out_dir):
        self.broadcast_ip = broadcast_ip
        self.out_dir = out_dir
        self.lock = threading.Lock()
        self.robots = {}          # robot_id -> (ip, last_seen, last_event)
        self.run_start = None
        self.data_file = self.event_file = None
        self.data_writer = self.event_writer = None
        self.rows = 0

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        self.sock.bind(("", LOG_PORT))
        self.sock.settimeout(0.5)
        self.running = True

    # ---------------- files ----------------
    def new_run(self, prefix="run"):
        with self.lock:
            self.close_files()
            os.makedirs(self.out_dir, exist_ok=True)
            stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
            base = os.path.join(self.out_dir, f"{prefix}_{stamp}")
            self.data_file = open(base + "_data.csv", "w", newline="")
            self.event_file = open(base + "_events.csv", "w", newline="")
            self.data_writer = csv.writer(self.data_file)
            self.event_writer = csv.writer(self.event_file)
            self.data_writer.writerow(DATA_HEADER)
            self.event_writer.writerow(EVENT_HEADER)
            self.run_start = time.monotonic()
            self.rows = 0
            print(f"Logging to {base}_data.csv and _events.csv")

    def close_files(self):
        for f in (self.data_file, self.event_file):
            if f:
                f.close()
        self.data_file = self.event_file = None
        self.data_writer = self.event_writer = None

    # ---------------- receiving ----------------
    def receive_loop(self):
        while self.running:
            try:
                packet, (ip, _port) = self.sock.recvfrom(512)
            except socket.timeout:
                continue
            except OSError:
                break
            text = packet.decode("ascii", errors="replace").strip()
            parts = text.split(",")
            now = time.monotonic()
            mac_t = round(now - self.run_start, 3) if self.run_start else ""

            with self.lock:
                if parts[0] == "D" and len(parts) == DATA_FIELDS:
                    if self.data_writer:
                        self.data_writer.writerow([mac_t, ip] + parts[1:])
                        self.rows += 1
                        if self.rows % 20 == 0:
                            self.data_file.flush()
                elif parts[0] == "D":
                    # Wrong number of fields: the robot runs a different code version
                    warned = getattr(self, "_format_warned", set())
                    if ip not in warned:
                        self._format_warned = warned | {ip}
                        print(f"  WARNING: robot at {ip} sends data in an old format "
                              f"({len(parts)} fields, expected {DATA_FIELDS}); it is NOT being saved. "
                              f"Update that robot's code.")
                elif parts[0] == "E" and len(parts) >= 4:
                    robot_id, robot_t = parts[1], parts[2]
                    event = ",".join(parts[3:])
                    self.robots[robot_id] = (ip, now, event)
                    if self.event_writer:
                        self.event_writer.writerow([mac_t, ip, robot_id, robot_t, event])
                        self.event_file.flush()
                    if not event.startswith("READY"):  # READY repeats every 2 s; don't spam
                        print(f"  robot {robot_id} ({ip}): {event}")
                    elif (robot_id, event) not in getattr(self, "_announced", set()):
                        self._announced = getattr(self, "_announced", set()) | {(robot_id, event)}
                        print(f"  robot {robot_id} ({ip}) is {event}")

    # ---------------- sending ----------------
    def send(self, command):
        # Broadcast a few times: Wi-Fi broadcast packets are occasionally lost,
        # and the robots ignore repeats.
        for _ in range(3):
            self.sock.sendto(command.encode("ascii"), (self.broadcast_ip, COMMAND_PORT))
            time.sleep(0.02)

    # ---------------- code updates ----------------
    def find_firmware(self):
        """Newest ROBOTS.ino.bin under ROBOTS/build (made by Export Compiled Binary)."""
        pattern = os.path.join(SCRIPT_DIR, "ROBOTS", "build", "**", "ROBOTS.ino.bin")
        files = glob.glob(pattern, recursive=True)
        return max(files, key=os.path.getmtime) if files else None

    def start_firmware_server(self, path):
        """Serve exactly one file, as /robot.bin, on FIRMWARE_PORT."""
        self.firmware_path = path
        if getattr(self, "firmware_server", None):
            return  # already running; it serves whatever self.firmware_path is now
        logger = self

        class Handler(http.server.BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path != "/robot.bin":
                    self.send_error(404)
                    return
                with open(logger.firmware_path, "rb") as f:
                    data = f.read()
                self.send_response(200)
                self.send_header("Content-Type", "application/octet-stream")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
                print(f"  robot at {self.client_address[0]} downloaded the new code ({len(data)} bytes)")

            def log_message(self, *args):
                pass  # keep the console quiet

        self.firmware_server = http.server.ThreadingHTTPServer(("", FIRMWARE_PORT), Handler)
        threading.Thread(target=self.firmware_server.serve_forever, daemon=True).start()

    def update(self):
        path = self.find_firmware()
        if not path:
            print("  No ROBOTS.ino.bin found. In the Arduino IDE use Sketch > Export Compiled Binary first.")
            return
        age_min = (time.time() - os.path.getmtime(path)) / 60
        print(f"  New code: {os.path.relpath(path, SCRIPT_DIR)}")
        print(f"  Made {age_min:.0f} minutes ago, {os.path.getsize(path)} bytes")
        answer = input("  Send this to ALL waiting/halted robots? (y/n) ").strip().lower()
        if answer != "y":
            print("  Update cancelled.")
            return
        try:
            self.start_firmware_server(path)
        except OSError as e:
            print(f"  Could not start the download server on port {FIRMWARE_PORT}: {e}")
            return
        self._announced = set()
        self.send("UPDATE")
        print("  Robots told to update. Each should report UPDATING, then come back READY "
              "with the new version within about a minute.")

    def status(self):
        with self.lock:
            if not self.robots:
                print("  No robots seen yet.")
            for rid, (ip, seen, event) in sorted(self.robots.items()):
                print(f"  robot {rid}: {ip}, last message '{event}' {time.monotonic() - seen:.1f} s ago")


def main():
    parser = argparse.ArgumentParser(description="Robot game logger")
    parser.add_argument("--broadcast", default="192.168.8.255",
                        help="broadcast address of the robot network (GL.iNet default 192.168.8.255)")
    parser.add_argument("--out", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "runs"),
                        help="folder for CSV files")
    args = parser.parse_args()

    logger = Logger(args.broadcast, args.out)
    threading.Thread(target=logger.receive_loop, daemon=True).start()
    print(f"Listening on UDP {LOG_PORT}. Commands: start, calibrate, stop, reset, ping, status, update, quit")

    try:
        while True:
            command = input("> ").strip().lower()
            if command == "start":
                logger.new_run()
                logger.send("START")
            elif command == "calibrate":
                logger.new_run("cal")
                logger.send("CALIBRATE")
            elif command == "stop":
                logger.send("STOP")
            elif command == "reset":
                logger._announced = set()
                logger.send("RESET")
            elif command == "update":
                logger.update()
            elif command == "ping":
                logger.send("PING")
            elif command == "status":
                logger.status()
            elif command in ("quit", "exit", "q"):
                break
            elif command:
                print("Commands: start, calibrate, stop, reset, ping, status, update, quit")
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        logger.running = False
        if getattr(logger, "firmware_server", None):
            logger.firmware_server.shutdown()
        with logger.lock:
            logger.close_files()
        print("Files closed.")


if __name__ == "__main__":
    main()
