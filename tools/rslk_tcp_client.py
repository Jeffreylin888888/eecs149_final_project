#!/usr/bin/env python3
"""Raspberry Pi TCP client and UART bridge for the TI-RSLK MAX.

Copy this single file to the Pi, then connect it to the laptop running hitl_sim.py:
  python3 rslk_tcp_client.py --host LAPTOP_IP --port /dev/ttyACM0

Test the complete TCP path on one computer without hardware or pyserial:
  python3 tools/rslk_tcp_client.py --demo

Two independent connections are made to the laptop: commands arrive on TCP port
5000 and newline-delimited UART telemetry is sent to TCP port 5001.
"""

import argparse
import math
import queue
import signal
import socket
import threading
import time


class DemoRSLK:
    """Small Lab16_Tach_UART stand-in used only by the client's --demo mode."""

    def __init__(self):
        self._lines = queue.Queue(maxsize=1000)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self._x = 0.0
        self._y = 0.0
        self._theta = 90.0
        self._left = 0.0
        self._right = 0.0
        self._command = "S"
        self._arm_state = "IDLE"
        self._arm_deadline = None
        self._arm_done = None
        self._cycle = False
        self._publish_divider = 0

    def start(self):
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _emit(self, line):
        data = (line.rstrip("\r\n") + "\n").encode("ascii")
        try:
            self._lines.put_nowait(data)
        except queue.Full:
            try:
                self._lines.get_nowait()
            except queue.Empty:
                pass
            self._lines.put_nowait(data)

    def write(self, data):
        with self._lock:
            for value in data:
                command = chr(value).upper()
                if command in "FBLRS":
                    self._command = command
                elif command == "Z":
                    self._x = self._y = self._left = self._right = 0.0
                    self._theta = 90.0
                    self._command = "S"
                    self._arm_state = "IDLE"
                    self._arm_deadline = None
                    self._cycle = False
                elif command in "PDCQMH":
                    self._command = "S"
                    self._arm_command(command)
        return len(data)

    def _arm_command(self, command):
        busy = self._arm_deadline is not None
        if command == "Q":
            self._emit(f"STATE: {self._arm_state}")
        elif command == "M":
            self._arm_state = "IDLE"
            self._arm_deadline = None
            self._cycle = False
            self._emit("MANUAL RECOVERY ENABLED")
        elif command == "H":
            self._arm_state = "IDLE"
            self._arm_deadline = None
            self._cycle = False
            self._emit("ARM HOME")
        elif busy:
            self._emit("ERR: ARM BUSY")
        elif command in ("P", "C"):
            if self._arm_state != "IDLE":
                self._emit("ERR: NOT READY TO PICK")
            else:
                self._cycle = command == "C"
                self._arm_deadline = time.monotonic() + 0.3
                self._arm_done = "PICK DONE"
                self._emit("PICK START")
        elif command == "D":
            if self._arm_state != "HOLDING":
                self._emit("ERR: NOT READY TO PLACE")
            else:
                self._arm_deadline = time.monotonic() + 0.3
                self._arm_done = "PLACE DONE"
                self._emit("PLACE START")

    def _advance_arm(self, now):
        if self._arm_deadline is None or now < self._arm_deadline:
            return
        done = self._arm_done
        self._arm_deadline = None
        self._arm_done = None
        if done == "PICK DONE":
            self._arm_state = "HOLDING"
            self._emit("PICK DONE")
            if self._cycle:
                self._arm_deadline = now + 0.3
                self._arm_done = "PLACE DONE"
                self._emit("PLACE START")
        else:
            self._arm_state = "IDLE"
            self._emit("PLACE DONE")
            if self._cycle:
                self._cycle = False
                self._emit("CYCLE DONE")

    def _run(self):
        while not self._stop.wait(0.02):
            with self._lock:
                now = time.monotonic()
                self._advance_arm(now)
                if self._arm_deadline is None:
                    radians = math.radians(self._theta)
                    if self._command == "F":
                        self._x += 0.32 * math.cos(radians)
                        self._y += 0.32 * math.sin(radians)
                        self._left += 5.2
                        self._right += 5.2
                    elif self._command == "B":
                        self._x -= 0.32 * math.cos(radians)
                        self._y -= 0.32 * math.sin(radians)
                        self._left -= 5.2
                        self._right -= 5.2
                    elif self._command == "L":
                        self._theta = (self._theta + 1.2 + 180.0) % 360.0 - 180.0
                        self._left -= 2.4
                        self._right += 2.4
                    elif self._command == "R":
                        self._theta = (self._theta - 1.2 + 180.0) % 360.0 - 180.0
                        self._left += 2.4
                        self._right -= 2.4
                self._publish_divider += 1
                if self._publish_divider >= 5:
                    self._publish_divider = 0
                    self._emit(
                        f"X={self._x:.1f} cm, Y={self._y:.1f} cm, "
                        f"Th={self._theta:.1f} deg, L={round(self._left)}, "
                        f"R={round(self._right)}"
                    )

    def readline(self):
        try:
            return self._lines.get(timeout=0.2)
        except queue.Empty:
            return b""

    def close(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)


class RSLKTCPClient:
    """Forward one command socket to UART and UART lines to a telemetry socket."""

    VALID_COMMANDS = frozenset(b"FBLRSZPDCQMH")

    def __init__(self, host, command_port, telemetry_port, robot, verbose=False):
        self.host = host
        self.command_port = command_port
        self.telemetry_port = telemetry_port
        self.robot = robot
        self.verbose = verbose
        self._stop = threading.Event()
        self._command_socket = None
        self._telemetry_socket = None
        self._threads = []
        self._write_lock = threading.Lock()

    @staticmethod
    def _close(sock):
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                sock.close()
            except OSError:
                pass

    @staticmethod
    def _report(message):
        print(message, flush=True)

    def _connect(self, port, label):
        sock = socket.create_connection((self.host, port), timeout=1.0)
        sock.settimeout(0.5)
        self._report(f"Connected to {self.host}:{port} ({label})")
        return sock

    def _write_robot(self, data):
        if self.verbose:
            self._report(f"UART TX (TCP/client -> TI-RSLK): {data!r}")
        with self._write_lock:
            self.robot.write(data)

    def _read_robot(self):
        # pyserial.read() returns whatever is available after the configured
        # timeout. Do not wait for '\n': some firmware terminates lines with '\r'.
        if hasattr(self.robot, "read"):
            chunk = self.robot.read(4096)
        else:
            chunk = self.robot.readline()
        if chunk and self.verbose:
            self._report(f"UART RX (TI-RSLK -> TCP/client): {chunk!r}")
        return chunk

    def _stop_robot(self):
        try:
            self._write_robot(b"S")
        except OSError as exc:
            self._report(f"Could not send UART stop: {exc}")

    def start(self):
        if hasattr(self.robot, "start"):
            self.robot.start()
        for target in (self._command_loop, self._telemetry_loop):
            thread = threading.Thread(target=target, daemon=True)
            thread.start()
            self._threads.append(thread)
        return self

    def _command_loop(self):
        while not self._stop.is_set():
            try:
                sock = self._connect(self.command_port, "commands")
            except OSError:
                self._stop.wait(0.5)
                continue
            self._command_socket = sock
            try:
                # Never resume a previous motion command after reconnecting.
                self._stop_robot()
                while not self._stop.is_set():
                    try:
                        data = sock.recv(1024)
                    except socket.timeout:
                        continue
                    if not data:
                        break
                    commands = bytes(value for value in data if value in self.VALID_COMMANDS)
                    if commands:
                        self._write_robot(commands)
            except OSError as exc:
                if not self._stop.is_set():
                    self._report(f"Command connection/UART stopped: {exc}")
            finally:
                self._close(sock)
                if self._command_socket is sock:
                    self._command_socket = None
                self._stop_robot()
            if not self._stop.is_set():
                self._report("Command connection lost; robot stopped; reconnecting...")
                self._stop.wait(0.5)

    def _telemetry_loop(self):
        while not self._stop.is_set():
            try:
                sock = self._connect(self.telemetry_port, "telemetry")
            except OSError:
                # Continue draining the UART so its input buffer cannot fill up.
                self._read_robot()
                self._stop.wait(0.5)
                continue
            self._telemetry_socket = sock
            try:
                while not self._stop.is_set():
                    chunk = self._read_robot()
                    if chunk:
                        sock.sendall(chunk)
            except OSError as exc:
                if not self._stop.is_set():
                    self._report(f"Telemetry connection/UART stopped: {exc}")
            finally:
                self._close(sock)
                if self._telemetry_socket is sock:
                    self._telemetry_socket = None
            if not self._stop.is_set():
                self._stop.wait(0.5)

    def wait(self):
        while not self._stop.wait(0.5):
            pass

    def request_stop(self):
        self._stop.set()

    def close(self):
        self._stop.set()
        self._close(self._command_socket)
        self._close(self._telemetry_socket)
        self._stop_robot()
        for thread in self._threads:
            thread.join(timeout=1.0)
        self.robot.close()


def open_robot(args):
    if args.demo:
        return DemoRSLK()
    try:
        import serial
    except ImportError as exc:
        raise RuntimeError("Hardware mode needs pyserial: sudo apt install python3-serial") from exc
    port = serial.Serial(args.port, args.baud, timeout=0.2, write_timeout=1.0)
    port.reset_input_buffer()
    return port


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1", help="Laptop TCP server address (default: 127.0.0.1)")
    parser.add_argument("--command-port", type=int, default=5000, help="Laptop command port (default: 5000)")
    parser.add_argument("--telemetry-port", type=int, default=5001, help="Laptop telemetry port (default: 5001)")
    parser.add_argument("--port", help="TI-RSLK UART device, for example /dev/ttyACM0")
    parser.add_argument("--baud", type=int, default=115200, help="UART baud rate (default: 115200)")
    parser.add_argument("--demo", action="store_true", help="Simulate the TI-RSLK; no UART or pyserial needed")
    parser.add_argument("--verbose", action="store_true", help="Print every forwarded command and telemetry line")
    args = parser.parse_args()
    if not args.demo and not args.port:
        parser.error("--port is required unless --demo is used")

    client = RSLKTCPClient(
        args.host, args.command_port, args.telemetry_port, open_robot(args), verbose=args.verbose
    )
    signal.signal(signal.SIGTERM, lambda *_: client.request_stop())
    client.start()
    mode = "simulated TI-RSLK" if args.demo else f"UART {args.port} at {args.baud} baud"
    print(f"Bridging {mode} to {args.host}; Ctrl-C stops the robot.", flush=True)
    if args.verbose:
        print("Verbose logging enabled: all UART TX/RX data will be printed.", flush=True)
    try:
        client.wait()
    except KeyboardInterrupt:
        pass
    finally:
        client.close()


if __name__ == "__main__":
    main()
