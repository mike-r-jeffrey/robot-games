#!/usr/bin/env python3
"""
robot_logger.py - run on the Mac while it is joined to the GL-SFT1200-129 network.

- Lists robots as they come online (they announce READY every 2 s).
- Type commands and press Enter:
    start   new run: opens new CSV files, then starts ALL robots together
    stop    stop all robots now
    reset   restart all robots (they come back to READY, white LED)
    ping    ask every robot for its state
    status  show robots seen so far
    quit    close files and exit
- Saves each run in a "runs" folder next to this script:
    run_YYYYMMDD_HHMMSS_data.csv    one row per robot per 50 ms cycle
    run_YYYYMMDD_HHMMSS_events.csv  READY, START, END, HALT, etc.

Usage:  python3 robot_logger.py
        python3 robot_logger.py --broadcast 192.168.8.255   (default for GL.iNet)

The first time, macOS may ask whether Python may accept incoming network
connections: click Allow, or no data will arrive.
"""

import argparse
import csv
import datetime
import os
import socket
import threading
import time

LOG_PORT = 4210      # robots -> Mac
COMMAND_PORT = 4211  # Mac -> robots

DATA_HEADER = [
    "mac_time_s", "robot_ip", "robot_id", "robot_t_ms",
    "left_raw", "right_raw", "on_target",
    "ir_forward", "ir_back_left", "ir_back_right",
    "signal", "action", "demand_left_cps", "demand_right_cps",
]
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
    def new_run(self):
        with self.lock:
            self.close_files()
            os.makedirs(self.out_dir, exist_ok=True)
            stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
            base = os.path.join(self.out_dir, f"run_{stamp}")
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
                if parts[0] == "D" and len(parts) == 13:
                    if self.data_writer:
                        self.data_writer.writerow([mac_t, ip] + parts[1:])
                        self.rows += 1
                        if self.rows % 20 == 0:
                            self.data_file.flush()
                elif parts[0] == "E" and len(parts) >= 4:
                    robot_id, robot_t = parts[1], parts[2]
                    event = ",".join(parts[3:])
                    self.robots[robot_id] = (ip, now, event)
                    if self.event_writer:
                        self.event_writer.writerow([mac_t, ip, robot_id, robot_t, event])
                        self.event_file.flush()
                    if event != "READY":  # READY repeats every 2 s; don't spam
                        print(f"  robot {robot_id} ({ip}): {event}")
                    elif robot_id not in getattr(self, "_announced", set()):
                        self._announced = getattr(self, "_announced", set()) | {robot_id}
                        print(f"  robot {robot_id} ({ip}) is READY")

    # ---------------- sending ----------------
    def send(self, command):
        # Broadcast a few times: Wi-Fi broadcast packets are occasionally lost,
        # and the robots ignore repeats.
        for _ in range(3):
            self.sock.sendto(command.encode("ascii"), (self.broadcast_ip, COMMAND_PORT))
            time.sleep(0.02)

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
    print(f"Listening on UDP {LOG_PORT}. Commands: start, stop, reset, ping, status, quit")

    try:
        while True:
            command = input("> ").strip().lower()
            if command == "start":
                logger.new_run()
                logger.send("START")
            elif command == "stop":
                logger.send("STOP")
            elif command == "reset":
                logger._announced = set()
                logger.send("RESET")
            elif command == "ping":
                logger.send("PING")
            elif command == "status":
                logger.status()
            elif command in ("quit", "exit", "q"):
                break
            elif command:
                print("Commands: start, stop, reset, ping, status, quit")
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        logger.running = False
        with logger.lock:
            logger.close_files()
        print("Files closed.")


if __name__ == "__main__":
    main()
