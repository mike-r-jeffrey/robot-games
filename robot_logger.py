#!/usr/bin/env python3
"""
robot_logger.py - run on the Mac while it is joined to the GL-SFT1200-129 network.

- Lists robots as they come online (they announce READY every 2 s).
- Type commands and press Enter:
    start      new run: opens new CSV files, then starts ALL robots together.
               Settings can follow, e.g.  start v11=-150 r1.d=7
               (see "Game settings" below); plain "start" is the default game
    sweep FILE run one game per line of FILE, back to back (see "Sweeps" below)
    origin     robots are at their marked start positions: make this x = 0
    lowpower on | lowpower off
               low-power mode for waiting/finished robots (code 2026-12-15d on):
               deeper Wi-Fi sleep, READY every 15 s, dimmer LEDs. Robots remember
               it; ping shows it; each run's SETTINGS line records it
    calibrate  calibration run: robots at their start positions, facing each
               other. ~64 s of still beacon tests, then each robot in turn
               drives into the combat zone and back. Saved as cal_*.csv
    stop       stop all robots now (and the camera recording)
    snap       camera: save a still picture of the arena now
    reset      restart all robots (they come back to READY, white LED)
    ping       ask every robot for its state and code version
    status     show robots seen so far
    update     send new code to all waiting/halted robots over Wi-Fi (see below)
    quit       close files and exit
- If camera_recorder.py is running (started in a Terminal at the office Mac),
  each run is also filmed: <run>_video.mp4 and <run>_frames.csv in "runs".
- Saves each run in a "runs" folder next to this script:
    run_YYYYMMDD_HHMMSS_data.csv    one row per robot per 50 ms cycle
    run_YYYYMMDD_HHMMSS_events.csv  READY, START, END, HALT, etc.

Usage (on the office Mac, use the built-in Python: the firewall blocks others):
        /usr/bin/python3 robot_logger.py
        /usr/bin/python3 robot_logger.py --broadcast 192.168.8.255   (default for GL.iNet)

If no robots appear, the macOS firewall is probably blocking incoming messages
to the Python you used.

Game settings (sent with start, recorded in the events file):
  v00 v01 v10 v11  mode speeds in encoder counts/s seen from each robot:
                   first digit = this robot on target, second = other's beacon on.
                   Positive = follow line forward, 0 = stop, negative = reverse.
                   Defaults: v00=100 v01=100 v10=0 v11=-100 (the original game)
  d                decision period in control cycles (default 1)
  loop             control cycle period in ms (default 50)
  Prefix r1. or r2. for one robot only, e.g. r1.d=7 r2.v11=-150.
  Each robot reports the settings it actually used in a SETTINGS event.

Sweeps ("sweep FILE"):
  FILE is a text file (in this folder, or give a path) with one game per line,
  written as the settings you would type after "start". A line "default" is the
  default game; lines starting with # are ignored. For each line the logger
  resets the robots, waits for READY, starts the game, waits for both robots
  to finish and drive back to their start positions, then moves on.
  Ctrl-C stops the sweep (and the robots). Each game gets its own CSV files.

Updating the robots' code over Wi-Fi ("update"):
  1. In the Arduino IDE: Sketch > Export Compiled Binary. This writes
     ROBOTS/build/<board>/ROBOTS.ino.bin next to the sketch.
     Or, from Terminal (also over SSH):  bash build.sh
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
import re
import socket
import threading
import time

LOG_PORT = 4210      # robots -> Mac
COMMAND_PORT = 4211  # Mac -> robots
FIRMWARE_PORT = 8000 # robots download new code from the Mac on this port
CAMERA_ADDR = ("127.0.0.1", 4220)  # camera_recorder.py on this Mac
END_EVENTS = ("END", "CAL_END", "HALT")  # a robot has finished its run
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))

DATA_HEADER = [
    "mac_time_s", "robot_ip", "robot_id", "robot_t_ms", "cycle",
    "dn1", "dn2", "dn3", "dn4", "dn5", "on_target", "decision",
    "ir_forward", "ir_back_left", "ir_back_right",
    "signal", "action", "demand_left_cps", "demand_right_cps",
    "measured_left_cps", "measured_right_cps", "x_mm", "phase",
]
DATA_FIELDS = 22  # fields in a robot's D line (D + 21 values)
SETTING_RE = re.compile(r"^(r[12]\.)?(v[01][01]|d|loop)=-?\d+(\.\d+)?$")
RUN_TIMEOUT_S = 180   # sweep: longest wait for a game to finish
HOME_TIMEOUT_S = 30   # sweep: longest wait for robots to drive back to start
READY_TIMEOUT_S = 60  # sweep: longest wait for robots to restart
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
        # Separate socket for the camera recorder: if the recorder is not running,
        # macOS reports an error on the socket that sent to it, which must not
        # disturb the socket that receives the robots' data.
        self.cam_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.run_active = False   # True from start/calibrate until every robot has finished
        self.ready_time = {}      # robot_id -> when it last said READY
        self.home_time = {}       # robot_id -> when it last reported HOME
        self.halted = set()       # robots that reported HALT this run
        self.started = set()      # robots that reported START / CAL_START this run
        self.ended = set()        # robots that reported END / CAL_END / HALT this run
        self.running = True

    # ---------------- files ----------------
    def new_run(self, prefix="run", settings=""):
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
            # Wall-clock time of mac_time_s = 0, to line the data up with the camera's frame times
            self.event_writer.writerow([0.0, "mac", "", "", f"RUN_START unix_time_s={time.time():.3f}"])
            self.event_writer.writerow([0.0, "mac", "", "", f"REQUESTED {settings or 'default'}"])
            self.event_file.flush()
            self.run_active = True
            self.started, self.ended = set(), set()
            self.halted = set()
            print(f"Logging to {base}_data.csv and _events.csv")
        self.camera("REC " + os.path.basename(base))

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
                    if event in ("START", "CAL_START"):
                        self.started.add(robot_id)
                    # Record events only while a run is going (stops the 2-second READY
                    # messages piling up in the last run's file afterwards)
                    if event.startswith("READY") or event.startswith("PONG WAITING"):
                        self.ready_time[robot_id] = now
                    elif event.startswith("HOME"):
                        self.home_time[robot_id] = now
                    elif event.startswith("HALT"):
                        self.halted.add(robot_id)
                    if self.event_writer and (self.run_active or event.startswith(("HOME", "SETTING"))):
                        self.event_writer.writerow([mac_t, ip, robot_id, robot_t, event])
                        self.event_file.flush()
                    if not event.startswith("READY"):  # READY repeats every 2 s; don't spam
                        print(f"  robot {robot_id} ({ip}): {event}")
                    elif (robot_id, event) not in getattr(self, "_announced", set()):
                        self._announced = getattr(self, "_announced", set()) | {(robot_id, event)}
                        print(f"  robot {robot_id} ({ip}) is {event}")
                    if self.run_active and event.startswith(END_EVENTS):
                        self.ended.add(robot_id)
                        if self.started and self.started <= self.ended:
                            self.run_active = False
                            print("  All robots have finished.")
                            # Stop the camera a couple of seconds later, to catch the end
                            threading.Timer(2.0, self.camera, args=("STOP",)).start()

    # ---------------- sending ----------------
    def camera(self, command):
        """Tell camera_recorder.py (if it is running) to REC <name>, STOP or SNAP."""
        try:
            self.cam_sock.sendto(command.encode("ascii"), CAMERA_ADDR)
        except OSError:
            pass  # recorder not running: carry on without video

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

    # ---------------- runs with settings, and sweeps ----------------
    @staticmethod
    def check_settings(text):
        """Return (settings, None) if every token is valid, else (None, message)."""
        tokens = text.lower().split()
        if tokens == ["default"]:
            return "", None
        bad = [t for t in tokens if not SETTING_RE.match(t)]
        if bad:
            return None, ("not understood: " + " ".join(bad) +
                          "  (use v00 v01 v10 v11 d loop, optionally with r1. or r2., e.g. r1.d=7)")
        return " ".join(tokens), None

    def start_run(self, settings, prefix="run"):
        self.new_run(prefix, settings)
        self.send(("START " + settings).strip())

    def ready_robots(self, since):
        return {rid for rid, t in self.ready_time.items() if t >= since}

    def wait_for(self, condition, timeout, what):
        t0 = time.monotonic()
        while not condition():
            if time.monotonic() - t0 > timeout:
                raise RuntimeError(f"timed out waiting for {what}")
            time.sleep(0.2)

    def sweep(self, path):
        if not os.path.isabs(path) and not os.path.exists(path):
            path = os.path.join(SCRIPT_DIR, path)
        try:
            with open(path) as f:
                lines = [l.strip() for l in f]
        except OSError as e:
            print(f"  Cannot read {path}: {e}")
            return
        runs = []
        for n, line in enumerate(lines, 1):
            if not line or line.startswith("#"):
                continue
            if line.lower().startswith("start"):
                line = line[5:].strip() or "default"
            settings, err = self.check_settings(line)
            if err:
                print(f"  Line {n}: {err}")
                return
            runs.append(settings)
        if not runs:
            print("  No games in that file.")
            return
        # Ask every robot for its state; waiting robots answer PONG WAITING
        # (works whether READY comes every 2 s or, in low-power mode, every 15 s)
        t_ping = time.monotonic()
        self.send("PING")
        time.sleep(3)
        expected = self.ready_robots(t_ping)
        if not expected:
            print("  No robots answered as waiting (white LED). Reset them, wait for READY, and try again.")
            return
        print(f"  {len(runs)} games with robots {sorted(expected)}; roughly {len(runs) * 80 / 60:.0f} minutes.")
        if input("  Start the sweep? (y/n) ").strip().lower() != "y":
            print("  Sweep cancelled.")
            return
        done = 0
        try:
            for k, settings in enumerate(runs, 1):
                print(f"\n=== Sweep game {k}/{len(runs)}: {settings or 'default'}")
                if k > 1:
                    t_reset = time.monotonic()
                    self._announced = set()
                    self.send("RESET")
                    self.wait_for(lambda: self.ready_robots(t_reset) >= expected,
                                  READY_TIMEOUT_S, "robots to restart (READY)")
                    time.sleep(2)
                t_start = time.monotonic()
                self.start_run(settings)
                self.wait_for(lambda: not self.run_active, RUN_TIMEOUT_S, "the game to finish")
                if self.halted:
                    raise RuntimeError(f"robot(s) {sorted(self.halted)} halted; see the events file")
                self.wait_for(lambda: all(self.home_time.get(r, 0) >= t_start for r in expected),
                              HOME_TIMEOUT_S, "robots to return to their start positions")
                done = k
            print(f"\nSweep finished: {done} games.")
        except KeyboardInterrupt:
            print("\n  Sweep interrupted: stopping robots.")
            self.send("STOP")
            self.camera("STOP")
        except RuntimeError as e:
            print(f"\n  Sweep stopped after {done} complete games: {e}")
            self.send("STOP")
            self.camera("STOP")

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
    print(f"Listening on UDP {LOG_PORT}. Commands: start [settings], sweep FILE, origin, lowpower on|off, calibrate, stop, snap, reset, ping, status, update, quit")

    try:
        while True:
            command = input("> ").strip().lower()
            if command == "start" or command.startswith("start "):
                settings, err = logger.check_settings(command[5:].strip() or "default")
                if err:
                    print("  " + err)
                else:
                    logger.start_run(settings)
            elif command.startswith("sweep"):
                name = command[5:].strip()
                if not name:
                    print("  Give a file name, e.g.  sweep sweep_d1.txt")
                else:
                    logger.sweep(name)
            elif command in ("lowpower on", "lowpower off"):
                logger.send(command.upper())
                print("  Sent. Each robot should report LOWPOWER on/off (up to a few seconds in low-power mode).")
            elif command.startswith("lowpower"):
                print("  Use:  lowpower on   or   lowpower off")
            elif command == "origin":
                if input("  Are both robots exactly at their marked start positions? (y/n) ").strip().lower() == "y":
                    logger.send("ORIGIN")
                    print("  Start positions set (each robot should report ORIGIN).")
            elif command == "calibrate":
                logger.new_run("cal")
                logger.send("CALIBRATE")
            elif command == "stop":
                logger.send("STOP")
                logger.camera("STOP")
            elif command == "snap":
                logger.camera("SNAP")
                print("  Asked the camera for a picture (saved in runs/ if camera_recorder.py is running).")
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
                print("Commands: start [settings], sweep FILE, origin, lowpower on|off, calibrate, stop, snap, reset, ping, status, update, quit")
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        logger.running = False
        logger.camera("STOP")
        if getattr(logger, "firmware_server", None):
            logger.firmware_server.shutdown()
        with logger.lock:
            logger.close_files()
        print("Files closed.")


if __name__ == "__main__":
    main()
