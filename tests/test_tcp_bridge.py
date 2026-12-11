import importlib.util
from pathlib import Path
import socket
import time
import unittest

import hitl_sim


CLIENT_PATH = Path(__file__).parents[1] / "tools" / "rslk_tcp_client.py"
SPEC = importlib.util.spec_from_file_location("rslk_tcp_client", CLIENT_PATH)
tcp_client = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(tcp_client)


class TCPBridgeTests(unittest.TestCase):
    def setUp(self):
        self.lines = []
        self.statuses = []
        self.server = hitl_sim.RobotTCPServer(
            "127.0.0.1", 0, 0, self.lines.append, self.statuses.append
        ).start()
        self.robot = tcp_client.DemoRSLK()
        self.client = tcp_client.RSLKTCPClient(
            "127.0.0.1", self.server.command_port, self.server.telemetry_port, self.robot
        ).start()

    def tearDown(self):
        self.client.close()
        self.server.close()

    def wait_for(self, predicate, message):
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(0.02)
        self.fail(message)

    def wait_for_command_connection(self):
        self.wait_for(
            lambda: self.server._command_client is not None,
            "Pi command client did not connect",
        )

    def test_commands_and_telemetry_use_independent_tcp_connections(self):
        self.wait_for_command_connection()
        self.assertNotEqual(self.server.command_port, self.server.telemetry_port)
        self.wait_for(lambda: any(line.startswith("X=") for line in self.lines), "No odometry")

        self.server.send_command("f")
        self.wait_for(
            lambda: any("Y=0.0 cm" not in line and line.startswith("X=") for line in self.lines),
            "Drive command did not reach the simulated UART robot",
        )

        self.server.send_command("P")
        self.wait_for(
            lambda: "PICK START" in self.lines and "PICK DONE" in self.lines,
            "Arm command/status did not cross the TCP bridge",
        )

    def test_command_disconnect_stops_robot(self):
        self.wait_for_command_connection()
        self.server.send_command("F")
        self.wait_for(lambda: self.robot._command == "F", "Robot did not move")
        with self.server._lock:
            command_socket = self.server._command_client
        self.server._close(command_socket)
        self.wait_for(lambda: self.robot._command == "S", "Disconnect did not stop robot")

    def test_disconnected_or_invalid_command_is_rejected(self):
        server = hitl_sim.RobotTCPServer(
            "127.0.0.1", 0, 0, lambda line: None, lambda status: None
        ).start()
        try:
            with self.assertRaises(RuntimeError):
                server.send_command("F")
        finally:
            server.close()
        self.wait_for_command_connection()
        with self.assertRaises(ValueError):
            self.server.send_command("?")


class TelemetryFramingTests(unittest.TestCase):
    def test_carriage_return_and_partial_chunks_are_forwarded(self):
        lines = []
        server = hitl_sim.RobotTCPServer(
            "127.0.0.1", 0, 0, lines.append, lambda status: None
        ).start()
        client = socket.create_connection(("127.0.0.1", server.telemetry_port), timeout=1.0)
        try:
            client.sendall(b"X=1.0 cm, Y=2.0 cm, Th=90")
            client.sendall(b".0 deg, L=3, R=4\rPICK DONE\r\n")
            deadline = time.monotonic() + 2.0
            while len(lines) < 2 and time.monotonic() < deadline:
                time.sleep(0.02)
            self.assertEqual(lines[0], "X=1.0 cm, Y=2.0 cm, Th=90.0 deg, L=3, R=4")
            self.assertEqual(lines[1], "PICK DONE")
        finally:
            client.close()
            server.close()


if __name__ == "__main__":
    unittest.main()
